import {margin as supportMargin} from './contact.js'
import {ANKLE} from './walk.js'
import * as T from 'three'
import {FPS} from './walk.js'
const V=(...x)=>new T.Vector3(...x)
export const body=70
const sq=x=>x*x,dt=1/FPS,gravity=9.81
// Moments about a joint under vertical loads. Positive masses point down.
function moment(o,...loads){
 const v=V()
 for(const [m,p] of loads)v.addScaledVector(p.clone().sub(o),m*gravity)
 return Math.hypot(v.x,v.z)
}
export function rate(model,f,last,m){
 const {q,t,chains}=f.pose
 const hip=V(...q.slice(0,3)),shoulder=t.origins[0]
 const elbow=shoulder.clone().addScaledVector(chains[0].a,model.lengths[0][0])
 const wrist=elbow.clone().addScaledVector(chains[0].b,model.lengths[0][1])
 const payload=[m,f.ball],upper=[body*.03,shoulder.clone().lerp(elbow,.45)],lower=[body*.02,elbow.clone().lerp(wrist,.5)]
 const arm=sq(moment(shoulder,upper,lower,payload)/15)+sq(moment(elbow,lower,payload)/10)
 // Lump upper body excluding reaching arm. These are game cost scales.
 const trunk=sq(moment(hip,[body*.47,hip.clone().lerp(t.chest,.83)],upper,lower,payload)/70)
 const leg=[1,2].reduce((s,i)=>{
  const knee=t.origins[i].clone().addScaledVector(chains[i].a,model.lengths[i][0])
  const p=f.feet[i-1].clone().add(f.p.clone().sub(f.feet[1].clone().lerp(f.feet[0],f.r)))
  return s+sq(moment(knee,[(body+m)*(i===1?f.r:1-f.r),p])/90)
 },0)
 let move=0
 if(last){
  for(let i=0;i<3;i++)for(const k of ['a','b'])
   move+=sq(chains[i][k].angleTo(last.pose.chains[i][k])/dt/4)
  for(let i=0;i<3;i++)move+=sq((f.x[i]-last.x[i])/dt/2)
 }
 return [arm,trunk,leg,.12*move]
}

export function measure(model,{frames,plan},{reserve=.005,settled=false}={}){
 const sums=[0,0,0,0]
 let peak=0,margin=Infinity,err=0
 for(const [i,f] of frames.entries()){
  if(!(f.check.distanceTo(f.p)<1e-5))return null
  const base=f.feet[1].clone().lerp(f.feet[0],f.r)
  if(f.region)margin=Math.min(margin,supportMargin(f.region,f.actualPressure??f.check))
  else margin=Math.min(margin,.055-Math.abs(f.check.x-base.x),.114-Math.abs(f.check.z-base.z-.05))
  err=Math.max(err,...f.err)
  if(!i)continue
  const terms=rate(model,f,frames[i-1],0)
  peak=Math.max(peak,terms.reduce((a,b)=>a+b))
  terms.forEach((v,j)=>sums[j]+=v/FPS)
 }
 if(!(margin>=-1e-8&&err<.001))return null
 const last=frames.at(-1)
 // Holding the final pose requires static balance, not the last dynamic CoP.
 const {terminal,load,staticKnee}=settled
  ?holdAt(model,last,last.r):staticHold(model,last,loadRange(last,last.c,reserve))
 const total=sums.reduce((a,b)=>a+b)+.15*plan.steps.length
 return {sums,peak,margin,err,total,terminal,load,staticKnee}
}

// Both feet share a within-sole pressure offset. Intersect the admissible
// load intervals before comparing static effort. No impulsive force model.
function holdAt(model,f,r){
 const terms=rate(model,{...f,p:f.c,r},null,0)
 return {terminal:terms.reduce((a,b)=>a+b),load:r,staticKnee:terms[2]}
}
export function staticHold(model,f,range=loadRange(f,f.c)){
 if(!range)return {terminal:Infinity,load:null}
 const [lo,hi]=range
 let best={terminal:Infinity,load:null}
 for(let i=0;i<=40;i++){
  const r=lo+(hi-lo)*i/40
  const sample=holdAt(model,f,r)
  if(sample.terminal<best.terminal)best=sample
 }
 return best
}

export function loadRange(f,pressure,reserve=.005){
 if(!f.feet.every(p=>Math.abs(p.y-ANKLE)<1e-6))return null
 let lo=0,hi=1
 for(const [axis,center,half] of [['x',0,.055],['z',.05,.114]]){
  const d=f.feet[0][axis]-f.feet[1][axis]
  const v=pressure[axis]-f.feet[1][axis]-center
  if(Math.abs(d)<1e-10){
   if(Math.abs(v)>half-reserve)return null
   continue
  }
  const a=(v-half+reserve)/d,b=(v+half-reserve)/d
  lo=Math.max(lo,Math.min(a,b))
  hi=Math.min(hi,Math.max(a,b))
 }
 if(lo>hi)return null
 return [lo,hi]
}
