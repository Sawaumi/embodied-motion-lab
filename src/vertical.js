import {margin as supportMargin} from './contact.js'
import {FPS,G,reconstruct,rebuild,ease} from './walk.js'

// Variable-height point mass. Ignore angular momentum and external hand forces.
export function dynamics(frames){
 return frames.map((f,i)=>{
  const c=f.pose.com
  const before=(frames[i-1]??f).pose.com,after=(frames[i+1]??f).pose.com
  const a=before.clone().add(after).addScaledVector(c,-2).multiplyScalar(FPS*FPS)
  const normal=G+a.y
  if(!(normal>0))return {normal,margin:-Infinity}
  const p=c.clone().addScaledVector(a,-c.y/normal).setY(0)
  const base=f.feet[1].clone().lerp(f.feet[0],f.r)
  const margin=f.region?supportMargin(f.region,p):Math.min(.055-Math.abs(p.x-base.x),.114-Math.abs(p.z-base.z-.05))
  return {normal,p,margin,friction:Math.hypot(a.x,a.z)/normal}
 })
}

// Penalize acceleration of the reconstructed mass, respecting the upper
// envelope permitted by both legs. Projected accelerated gradient in 1D.
// Along a supporting leg, F parallel to (c - p). For a passive arc
// F dot dc = 0, so dh = -(c_xz - p_xz) dot dc_xz / h.
// Target the tangent, not a fixed hip height or a time-based sine wave.
function arcDeltas(frames){
 return frames.map((f,i)=>{
  if(!i)return 0
  const prev=frames[i-1]
  const leg=f.c.clone().sub(f.p).add(prev.c).sub(prev.p)
  return -leg.dot(f.c.clone().sub(prev.c))/(f.pose.com.y+prev.pose.com.y)
 })
}
function heights(frames,weight,tail,vault,adaptive){
 const raw=vault&&arcDeltas(frames)
 // Redirect vertical velocity gradually as load moves between feet.
 const arc=vault&&raw.map((_,i)=>{
  let sum=0
  for(let j=-7;j<=7;j++)sum+=(8-Math.abs(j))*(raw[i+j]??0)
  return sum/64
 })
 const tangent=arc?600:0
 const ref=frames.map(f=>f.pose.com.y),n=ref.length
 // Allow at most 1 mm of upward adjustment. The IK pass determines the actual reachable height.
 const bound=ref.map((h,i)=>h+(vault?0:.001)*ease((i-1)/15)*ease((n-2-i)/15))
 const extension=adaptive&&frames.map(f=>1+3*ease((Math.max(...f.feet.map(p=>p.y))-.088)/.06))
 let y=ref.slice(),z=y.slice()
 const step=1/((adaptive?4:1)+16*weight+4*tangent)
 for(let k=0;k<(vault?500:160);k++){
  // Encourage extension during single support. Keep the original reach
  // ceiling and let the pressure feasibility pass reject overextension.
  const d=z.map((v,i)=>(v-ref[i])*(adaptive?extension[i]:1))
  if(arc)for(let i=1;i<n;i++){
   const residual=tangent*(z[i]-z[i-1]-arc[i])
   d[i]+=residual;d[i-1]-=residual
  }
  for(let i=1;i<n-1;i++){
   const a=weight*(z[i-1]-2*z[i]+z[i+1])
   d[i-1]+=a;d[i]-=2*a;d[i+1]+=a
  }
  const next=z.map((v,i)=>i<2||i>=n-tail?ref[i]:Math.min(bound[i],v-step*d[i]))
  z=next.map((v,i)=>v+k/(k+3)*(v-y[i]))
  y=next
 }
 return y
}

export function smoothHeight(model,result,weight=256){
 const targets=heights(result.frames,weight,result.settled?4:2,result.plan.vault,result.plan.adaptive)
 const frames=result.frames.map((old,i)=>{
  const f={...old}
  let h=f.pose.com.y
  if(result.plan.vault&&targets[i]<h-1e-7){
   let lo=f.pose.q[1]-.18,hi=f.limit
   for(let k=0;k<18;k++){
    f.limit=(lo+hi)/2
    if(reconstruct(model,f,f.x,10).com.y>targets[i])hi=f.limit
    else lo=f.limit
   }
   return f
  }
  let slope=.85,prevError=Infinity
  for(let k=0;k<8;k++){
   const error=targets[i]-h
   if(Math.abs(error)<1e-7)break
   if(Math.abs(error)>=prevError)break
   const step=Math.max(-.02,Math.min(.02,error/slope))
   f.limit+=step
   const y=reconstruct(model,f,f.x,8).com.y
   if(Math.abs(targets[i]-y)>Math.abs(error)){
    f.limit-=step
    slope=1
    continue
   }
   slope=Math.max(.05,(y-h)/step)
   prevError=Math.abs(error)
   h=y
  }
  return f
 })
 rebuild(model,frames)
 return {...result,frames}
}

export function verticalStats(result){
 const samples=dynamics(result.frames)
 if(samples.some(s=>!(s.normal>0&&s.margin>=-1e-8)))return null
 const accel=samples.map(s=>s.normal-G)
 const peak=accel.reduce((best,a,i)=>Math.abs(a)>Math.abs(accel[best])?i:best,0)
 return {samples,accel,peak,rms:Math.hypot(...accel)/Math.sqrt(accel.length)}
}
