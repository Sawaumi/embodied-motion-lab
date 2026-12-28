import {planLoads} from './finish.js'
import {Vector3} from 'three'
import {hull,rollFrames,prepareContact,allowedLoad,project,margin,splitPressure} from './contact.js'
import {ease,FPS,solveMass,rebuild,fitHeight} from './walk.js'
import {smoothHeight,dynamics} from './vertical.js'

const zero=()=>new Vector3()

// A is the symmetric tridiagonal inverted-pendulum system. Its inverse
// maps pressure to mass, and also maps mass gradients back to pressure.
function response(vectors){
 const work=vectors.map(p=>({p}))
 solveMass(work,FPS)
 return work.map(f=>f.c)
}

export function gradient(frames,ref){
 const dc=frames.map(()=>zero()),dp=frames.map(()=>zero())
 for(const [i,f] of frames.entries()){
  dc[i].subVectors(f.c,ref[i].c).multiplyScalar(1.5)
  dp[i].subVectors(f.p,ref[i].p).multiplyScalar(.12)
 }
 for(let i=1;i<frames.length;i++){
  const delta=frames[i].p.clone().sub(frames[i-1].p).multiplyScalar(2)
  dp[i].add(delta);dp[i-1].sub(delta)
  const v=frames[i].c.clone().sub(frames[i-1].c)
  const goal=ref[i].ball.clone().sub(ref[i-1].ball).setY(0)
  v.sub(goal).multiplyScalar(100)
  dc[i].add(v);dc[i-1].sub(v)
 }
 const adj=response(dc)
 return dp.map((v,i)=>v.add(adj[i]))
}

function optimize(frames,ref,iterations,offset){
 const n=frames.length-1
 const basis=response(frames.map((_,i)=>new Vector3(i===0?1:0,0,i===n?1:0)))
 const free=i=>i>0&&i<n-3
 const norms=[0,0,0]
 basis.forEach(({x,z},i)=>{
  if(!free(i))return
  norms[0]+=x*x;norms[1]+=x*z;norms[2]+=z*z
 })
 const [a,b,d]=norms,det=a*d-b*b
 const left=zero(),right=zero()
 // Keep pressure compatible with the intended transfer even with both feet down.
 const boxes=frames.map(f=>{
  const [r,l]=f.patches
  let poly=f.region
  if(r&&l){
   const mix=t=>l.flatMap(v=>r.map(w=>v.clone().lerp(w,t)))
   poly=hull([...mix(Math.max(0,f.r-.055)),...mix(Math.min(1,f.r+.055))])
  }
  const center=poly.reduce((a,v)=>a.add(v),zero()).divideScalar(poly.length)
  return poly.map(p=>p.clone().lerp(center,f.adaptive ? .08+.28*ease((f.t-.44)/.26) : .36).add(offset?.get(f)??zero()))
 })
 for(let k=0;k<iterations+(offset?12:100);k++){
  const grad=k<iterations?gradient(frames,ref):null
  left.setScalar(0);right.setScalar(0)
  frames.forEach((f,i)=>{
   if(!free(i))return
   if(grad)f.p.addScaledVector(grad[i],-.11)
   f.p=project(boxes[i],f.p)
   const delta=f.p.clone().sub(ref[i].p)
   left.addScaledVector(delta,basis[i].x);right.addScaledVector(delta,basis[i].z)
  })
  // Orthogonal projection preserving both endpoint positions exactly.
  // The unchanged endpoint pressures also preserve their zero velocities.
  frames.forEach((f,i)=>{
   if(!free(i))return
   const {x,z}=basis[i]
   f.p.addScaledVector(left,(b*z-d*x)/det).addScaledVector(right,(b*x-a*z)/det)
  })
  if(grad)solveMass(frames,FPS)
 }
 solveMass(frames,FPS)
}

export function planPressure(model,result,iterations=40){
 const rolled=rollFrames(result)
 const {frames}=rolled
 for(const f of frames){
  prepareContact(f)
  // Bias support towards the toes to let the hips follow the leading leg.
  if(result.plan.vault)f.p.z+=(result.plan.adaptive?.045+.03*ease((result.plan.mode*result.plan.period-.48)/.17):.045)*ease((f.t-.35)/.95)*ease((frames.at(-1).t-f.t-.65)/.75)
 }
 let trial,actual,offset
 for(let pass=0;pass<6;pass++){
  optimize(frames,result.frames,pass?0:iterations,offset)
  if(!pass&&result.plan.extended){
   // The rear ankle is free to rise now. Recompute leg reach using the
   // articulated foot instead of inheriting the flat-foot hip ceiling.
   const limits=frames.map(f=>f.limit)
   frames.forEach(f=>delete f.limit)
   if(result.plan.vault)frames.forEach(f=>f.limit=result.plan.adaptive?1.04:1.015)
   else fitHeight(model,frames,result.frames[0])
   frames.forEach((f,i)=>{
    const u=result.plan.vault?Math.max(0,Math.min(1,(i-1)/24,(frames.length-4-i)/36)):Math.min(1,i/24,(frames.length-1-i)/36)
    f.limit=limits[i]+(f.limit-limits[i])*u*u*(3-2*u)
   })
  }
  rebuild(model,frames)
  trial=smoothHeight(model,rolled)
  actual=dynamics(trial.frames)
  if(actual.every(s=>s.margin>=-1e-8)||actual.some(s=>!s.p))break
  // Reproject using measured variable-height pressure error. For adaptive gait
  // constrain the actual pressure, then verify it independently after IK.
  offset=new Map(frames.map((f,i)=>{
   const corrected=f.p.clone().sub(actual[i].p)
   return [f,result.plan.adaptive?corrected:project(f.region,f.p.clone().add(corrected)).sub(f.p)]
  }))
 }
 const ranges=[]
 for(const [i,f] of trial.frames.entries()){
  const s=actual[i]
  if(!(s.normal>0))return {error:'normal',i}
  const range=allowedLoad(f,s.p)
  if(!range)return {error:'contact',i,margin:margin(f.region,s.p)}
  ranges.push(range)
 }
 // A backward reachability pass ensures each transfer can finish on time.
 const rate=Math.max(8,1.9/(result.plan.transfer??.26))/FPS
 for(let i=ranges.length-2;i>=0;i--){
  ranges[i][0]=Math.max(ranges[i][0],ranges[i+1][0]-rate)
  ranges[i][1]=Math.min(ranges[i][1],ranges[i+1][1]+rate)
  if(ranges[i][0]>ranges[i][1])return {error:'rate',i}
 }
 const loads=trial.frames.map(f=>f.r)
 for(let pass=0;pass<60;pass++)for(let i=0;i<loads.length;i++){
  const [lo,hi]=ranges[i]
  const smooth=((loads[i-1]??loads[i])+(loads[i+1]??loads[i]))/2
  loads[i]=Math.max(lo,Math.min(hi,(frames[i].r+8*smooth)/9))
 }
 const feasible=planLoads(ranges,frames[0].r,rate,([a,b])=>Math.max(a,Math.min(b,loads.at(-1))),i=>loads[i])
 if(!feasible)return {error:'loads'}
 for(const [i,f] of trial.frames.entries()){
  f.r=feasible[i]
  f.actualPressure=actual[i].p
  f.reaction=splitPressure(f,actual[i].p)
  if(!f.reaction)return {error:'split',i}
  f.pose.angles=f.angles
 }
 return trial
}
