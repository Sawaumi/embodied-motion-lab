import {Vector3} from 'three'
import cloud from './sole.json'
import {ease,ANKLE} from './walk.js'

const V=(x,z)=>new Vector3(x,0,z)
const cross=(a,b,c)=>(b.x-a.x)*(c.z-a.z)-(b.z-a.z)*(c.x-a.x)

export function hull(points){
 const sorted=points.slice().sort((a,b)=>a.x-b.x||a.z-b.z)
 function chain(list){
  const out=[]
  for(const p of list){
   while(out.length>1&&cross(out.at(-2),out.at(-1),p)<=1e-13)out.pop()
   out.push(p)
  }
  out.pop()
  return out
 }
 return [...chain(sorted),...chain(sorted.reverse())]
}

export function margin(poly,p){
 let d=Infinity
 for(let i=0;i<poly.length;i++){
  const a=poly[i],b=poly[(i+1)%poly.length]
  d=Math.min(d,cross(a,b,p)/a.distanceTo(b))
 }
 return d
}
export function project(poly,p){
 let best=Infinity,x,z,inside=true
 for(let i=0;i<poly.length;i++){
  const a=poly[i],b=poly[(i+1)%poly.length]
  if(cross(a,b,p)<0)inside=false
  const u=b.x-a.x,v=b.z-a.z
  const t=Math.max(0,Math.min(1,((p.x-a.x)*u+(p.z-a.z)*v)/(u*u+v*v)))
  const dx=a.x+t*u-p.x,dz=a.z+t*v-p.z,d=dx*dx+dz*dz
  if(d<best){best=d;x=a.x+t*u;z=a.z+t*v}
 }
 return inside?p:V(x,z)
}

// Coordinates in the world-aligned ankle frame, sampled by check_rig.py.
// ToeBase pivot in the calibrated Xbot ankle frame. Skinning is linear
// between the rear foot and forefoot, using each original vertex's weight.
const soles=cloud.map(side=>side.map(([x,y,z,w])=>({x:x*1e-6,y:y*1e-6,z:z*1e-6,w:w*1e-6})))
export const footLength=Math.max(...soles[0].map(v=>v.z))-Math.min(...soles[0].map(v=>v.z))
export const toeBend=angle=>-Math.max(0,angle)*.94
// Off the ground, the toes can extend again. Only the supporting foot
// needs a pressure polygon and a rolling pivot.
export function footFrame(j,angle,bend){
 const shape=profile(j,angle)
 if(bend==null||bend===toeBend(angle))return shape
 const c=Math.cos(angle),s=Math.sin(angle),cb=Math.cos(angle+bend),sb=Math.sin(angle+bend)
 const pivot=-.087287*c-.107106*s
 let h=0
 for(const v of soles[j]){
  const toe=pivot+(v.y+.087287)*cb-(v.z-.107106)*sb
  h=Math.max(h,-((1-v.w)*(v.y*c-v.z*s)+v.w*toe))
 }
 return {h,dz:shape.dz}
}
const profiles=[new Map(),new Map()]
export function profile(j,angle){
 const cache=profiles[j]
 if(cache.has(angle))return cache.get(angle)
 const points=soles[j]
 function sample(a,vertices){
  const c=Math.cos(a),s=Math.sin(a),b=a+toeBend(a)
  const cb=Math.cos(b),sb=Math.sin(b)
  const py=-.087287*c-.107106*s,pz=.107106*c-.087287*s
  let h=0,travel=0
  for(const v of points){
   const dy=v.y+.087287,dz=v.z-.107106
   const ty=dy*cb-dz*sb
   const y=(1-v.w)*(v.y*c-v.z*s)+v.w*(py+ty)
   if(vertices)vertices.push(new Vector3(v.x,y,(1-v.w)*(v.z*c+v.y*s)+v.w*(pz+dy*sb+dz*cb)))
   if(-y>h){
    h=-y
    // Cancel the instantaneous horizontal velocity of the lowest vertex.
    travel=h+(a>0?.94*v.w*ty:0)
   }
  }
  return {h,travel}
 }
 const vertices=[],{h}=sample(angle,vertices)
 let dz=0
 const n=24
 for(let k=0;k<n;k++)dz+=sample(angle*(k+.5)/n).travel*angle/n
 const patch=hull(vertices.filter(v=>v.y+h<=.0018).map(v=>V(v.x,v.z)))
 if(patch.length<3)throw new Error('Degenerate sole contact')
 const data={h,dz,patch}
 if(cache.size>1024)cache.clear()
 cache.set(angle,data)
 return data
}

// Front-load toe clearance and distribute forward travel through swing.
// Zero endpoint velocities preserve contact at lift and landing.
export function swingProgress(u){
 return u*u*(3-2*u)+3.6*u*u*(1-u)*(1-u)*(1-1.89*u)
}
export function rollFrames(result){
 const {plan}=result
 const settle=Math.min(.11,plan.transfer??.11)
 const frames=result.frames.map(frame=>{
  const f={...frame,feet:frame.feet.map(p=>p.clone()),angles:[0,0],patches:[],p:frame.p.clone(),c:frame.c.clone()}
  for(let j=0;j<2;j++){
   let angle=0,air=false
   for(const s of plan.steps){
    const rise=plan.vault&&s!==plan.steps[0]?plan.transfer+(plan.adaptive?.035:.14):Math.min(.14,plan.transfer??.14)
    if(s.side!==j||f.t<s.lift-rise||f.t>s.land+settle)continue
    const length=s.to.z-s.from.z
    const size=Math.min(1,Math.abs(length)/.42)
    const stride=plan.adaptive?Math.min(1,Math.abs(length)/1.32):0
    const out=(length>0?.41+.18*stride:-.15)*size,into=(length>0?-.17-.06*stride:.21)*size
    if(f.t<=s.lift)angle=out*ease((f.t-s.lift+rise)/rise)
    else if(f.t>=s.land)angle=into*(1-ease((f.t-s.land)/settle))
    else{
     air=true
     const u=(f.t-s.lift)/(s.land-s.lift)
     if(plan.vault){
      // Keep the knee flexed through swing and reach with the heel late.
      f.feet[j].y+=.045*ease(u/.24)*(1-ease((u-.24)/.48))
      // Minimum integrated acceleration for fixed endpoints and zero
      // end velocities is a cubic. Spread travel over the whole swing.
      const progress=plan.adaptive?swingProgress(u):ease(u-.25*u*(1-u))
      f.feet[j].z=s.from.z+length*progress
     }
     angle=out+(into-out)*ease((u-.05)/.83)
    }
    break
   }
   const foot=f.feet[j],shape=profile(j,angle)
   foot.y+=shape.h-ANKLE
   foot.z+=shape.dz
   f.angles[j]=angle
   f.patches[j]=air?null:shape.patch.map(v=>V(v.x+foot.x,v.z+foot.z))
  }
  return f
 })
 return {plan,frames,settled:result.settled}
}

export function prepareContact(f){
 const [right,left]=f.patches
 if(!right&&!left)throw new Error('No supporting foot')
 f.region=right&&left?hull([...right,...left]):right||left
 f.center=f.region.reduce((a,p)=>a.add(p),V(0,0)).divideScalar(f.region.length)
 if(!right||!left)return
 // The normal fan of a weighted sum is the union of both edge sets.
 const maxDot=(poly,x,z)=>Math.max(...poly.map(p=>p.x*x+p.z*z))
 f.planes=[]
 for(const poly of [right,left])poly.forEach((a,i)=>{
  const b=poly[(i+1)%poly.length],d=a.distanceTo(b),x=(b.z-a.z)/d,z=(a.x-b.x)/d
  f.planes.push({x,z,right:maxDot(right,x,z),left:maxDot(left,x,z)})
 })
}

export function allowedLoad(f,p){
 if(margin(f.region,p)<-1e-8)return null
 if(!f.patches[0])return [0,0]
 if(!f.patches[1])return [1,1]
 let lo=0,hi=1
 for(const a of f.planes){
  const d=a.right-a.left,q=a.x*p.x+a.z*p.z-a.left
  if(d>1e-10)lo=Math.max(lo,q/d)
  else if(d< -1e-10)hi=Math.min(hi,q/d)
  else if(q>1e-9)return null
 }
 return lo<=hi?[lo,hi]:null
}

// Intersect the right polygon with the left polygon mapped through
// p = r R + (1-r) L. Solve for the more heavily loaded foot.
export function splitPressure(f,p){
 const a=f.r>=.5?0:1,b=1-a,r=a?1-f.r:f.r
 const out=[null,null]
 if(r>=1){
  if(!f.patches[a]||margin(f.patches[a],p)<-1e-7)return null
  out[a]=p
  return out
 }
 if(!f.patches[b])return null
 let points=f.patches[b]
 const other=f.patches[a]
 for(let i=0;i<other.length;i++){
  const u=other[i],v=other[(i+1)%other.length]
  const side=q=>cross(u,v,p)-(1-r)*cross(u,v,q)
  const clipped=[]
  for(let k=0;k<points.length;k++){
   const s=points[k],t=points[(k+1)%points.length],x=side(s),y=side(t)
   if(x>=-1e-12)clipped.push(s)
   if(x*y<0)clipped.push(s.clone().lerp(t,x/(x-y)))
  }
  points=clipped
  if(!points.length)return null
 }
 out[b]=points.reduce((sum,v)=>sum.add(v),V(0,0)).divideScalar(points.length)
 out[a]=p.clone().addScaledVector(out[b],r-1).divideScalar(r)
 return out
}
