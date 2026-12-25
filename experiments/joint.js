import * as T from 'three'
import {readFileSync} from 'node:fs'
import {makeModel} from '../src/solver.js'
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const b={}
for(const n of json.nodes)if(n.translation)b[n.name.replace('mixamorig:','')]=new T.Vector3(...n.translation).multiplyScalar(.01)
const model=makeModel(b)
import {generate, FPS, G, HEIGHT, reconstruct,lo,hi,pref,scale} from '../src/walk.js'
import {solve} from '../src/solver.js'
import assert from 'node:assert/strict'
// Fixed 2 s slice from V3, endpoints pinned. A single smooth CoM correction
// with zero boundary velocity. Exact linear constraints on the implied CoP.
const all=generate(model,-1).frames
const frames=all.slice(204,325),stride=10,N=12,n=1+6*(N-1)
const basis=i=>{const u=Math.min(1,Math.max(0,i/120));return 64*(u*(1-u))**3}
let min=-.1,max=.1
for(const [i,f] of frames.entries()){
 f.fixedWrist=f.pose.g.wrist
 const offset=f.p.z-f.r*f.feet[0].z-(1-f.r)*f.feet[1].z
 const k=basis(i)-HEIGHT/G*FPS**2*(basis(i-1)-2*basis(i)+basis(i+1))
 if(Math.abs(k)<1e-10)continue
 const a=(-.054-offset)/k,b=(.154-offset)/k
 min=Math.max(min,Math.min(a,b));max=Math.min(max,Math.max(a,b))
}
const base=Float64Array.from([0,...frames.filter((_,i)=>i&&i<120&&!(i%stride)).flatMap(f=>f.x)])
function pose(i,amp,x,it){
 const f=frames[i],c=f.c.clone()
 c.z+=amp*basis(i)
 return reconstruct(model,{...f,c},x,it)
}
function local(i,amp,x){
 const p=pose(i,amp,x,6)
 const d=p.g.wrist.distanceTo(p.t.origins[0]),L=model.lengths[0][0]+model.lengths[0][1]
 return [...x.map((v,j)=>(v-pref[j])/scale[j]),(d-L+.061)*10,
   Math.max(0,d-L+.012)*200,(p.q[1]-1.005)*12]
}
function system(y,joint,deriv){
 const A=deriv&&new Float64Array(n*n),rhs=deriv&&new Float64Array(n)
 let cost=0
 function add(v,cols){
  cost+=v*v
  if(!deriv)return
  for(const [j,a] of cols){
   rhs[j]-=a*v
   for(const [k,b] of cols)if(k<=j)A[j*n+k]+=a*b
  }
 }
 add(y[0]/.04,[[0,25]])
 for(let k=1;k<N;k++){
  const s=1+6*(k-1),x=Array.from(y.slice(s,s+6)),r=local(k*stride,y[0],x),J=[]
  if(deriv)for(let j=joint?-1:0;j<6;j++){
   const z=x.slice(),e=1e-5
   if(j>=0)z[j]+=e
   const q=local(k*stride,y[0]+(j<0?e:0),z)
   J.push([j<0?0:s+j,q.map((v,i)=>(v-r[i])/e)])
  }
  r.forEach((v,i)=>add(v,deriv&&J.map(([j,d])=>[j,d[i]])))
  for(let j=0;j<6;j++){
   const cols=[]
   let value=0
   for(let t=-1;t<=1;t++){
    const a=(t===0?-2:1)*.9/scale[j],idx=s+6*t+j
    if(k+t===0||k+t===N)value+=a*frames[(k+t)*stride].x[j]
    else{cols.push([idx,a]);value+=a*y[idx]}
   }
   add(value,cols)
  }
 }
 if(!deriv)return cost
 for(let i=0;i<n;i++)A[i*n+i]+=.6/(i?scale[(i-1)%6]:.04)**2
 // If the unconstrained step hits the pressure limit, fix its first
 // component and solve the remaining posture equations conditionally.
 const d=solve(A.slice(),rhs.slice(),n)
 const fixed=Math.min(max-y[0],Math.max(min-y[0],d[0]))
 if(d[0]!==fixed){
  for(let i=1;i<n;i++){
   rhs[i]-=A[i*n]*fixed
   A[i*n]=0
  }
  A[0]=1;rhs[0]=fixed
  d.set(solve(A,rhs,n))
 }
 return {cost,d}
}
function run(joint,rounds=3){
 let y=base
 for(let it=0;it<rounds;it++){
  const {cost,d}=system(y,joint,true)
  for(let rate=1;rate>=.125;rate*=.5){
   const z=y.map((v,i)=>Math.max(i?lo[(i-1)%6]:min,Math.min(i?hi[(i-1)%6]:max,v+rate*d[i])))
   if(system(z,joint,false)<cost){y=z;break}
  }
 }
 return y
}
function check(y){
 let lean=0,err=0,com=0,cop=0
 const results=frames.map((f,i)=>{
  const k=Math.floor(i/stride),u=i/stride-k
  function delta(a,j){return a<=0||a>=N?0:y[1+6*(a-1)+j]-base[1+6*(a-1)+j]}
  const x=f.x.map((v,j)=>v+(1-u)*delta(k,j)+u*delta(k+1,j))
  const p=pose(i,y[0],x,14)
  lean=Math.max(lean,x[0]*180/Math.PI)
  com=Math.max(com,Math.hypot(p.com.z-f.c.z-basis(i)*y[0],p.com.x-f.c.x))
  p.chains.forEach((c,j)=>{err=Math.max(err,c.end.clone().add(p.t.origins[j]).distanceTo(j?f.feet[j-1]:f.fixedWrist))})
  return p.com.z
 })
 results.forEach((v,i)=>{
  const f=frames[i],p=v-HEIGHT/G*FPS**2*((results[i-1]??all[203].pose.com.z)-2*v+(results[i+1]??all[325].pose.com.z))
  const z=p-f.r*f.feet[0].z-(1-f.r)*f.feet[1].z
  cop=Math.max(cop,z-.154,-.054-z)
 })
 assert(com<1e-5&&err<.001&&cop<1e-5)
 console.log({amp:y[0],cost:system(y,true,false),lean,err_mm:err*1000,com_mm:com*1000,copOutside_mm:cop*1000})
}
console.log({min,max});check(base);check(run(false));check(run(true,1));check(run(true))
for(let i=0;i<10;i++)run(true)
for(const rounds of [1,3]){
const times=Array.from({length:60},()=>{
 const t=performance.now();run(true,rounds);return performance.now()-t
}).sort((a,b)=>a-b)
console.log(rounds,'iterations median, p95 ms',times[29],times[56])
}
