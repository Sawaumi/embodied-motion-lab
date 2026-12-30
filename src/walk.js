import {Vector3 as Vec,Quaternion,Matrix4} from 'three'
import {trunk,inverse,forward,solve,target} from './solver.js'
const V=(...x)=>new Vec(...x), {sin,cos,sqrt,max,min,abs,hypot}=Math
const clip=(v,a=0,b=1)=>min(b,max(a,v)), ease=x=>{x=clip(x);return clip(x*x*x*(10+x*(-15+6*x)))}
// Xbot lowest skinned sole vertex relative to the level ankle, in metres.
export const ANKLE=.087645
export const FPS=60, G=9.81, HEIGHT=.98, duration=7.5
export function path(t,dir,mode='cruise'){
 if(typeof mode==='number'){
  const ramp=Math.max(.6,mode/1.35)
  const integral=x=>x<=0?0:x<ramp?x*x/(2*ramp):x-ramp/2
  const d=mode*(integral(t-.25)-integral(t-(7.05-ramp)))
  return V(-.22+dir*d*Math.min(.265,.076/mode),1.255+.045*sin(d*3),.56+d)
 }
 // Cruise between two short acceleration ramps.
 const ramp=x=>x<0?0:x<.6?x*x/1.2:x-.3
 if(mode==='hold')t=0
 if(mode==='stop')t=min(t,3.75)
 if(mode==='return')t=min(t,duration-t)
 const d=(mode==='brisk'?.8:.26)*(ramp(t-.25)-ramp(t-6.45))
 return V(-.22+dir*d*(mode==="brisk"?.095:.265),1.255+.045*sin(d*3),.56+d)
}
export function initial(){

 return [V(-.127,ANKLE,0),V(.127,ANKLE,0)]
}
function footAt(step,t){
 const u=clip((t-step.lift)/(step.land-step.lift))
 const p=step.from.clone().lerp(step.to,ease(u))
 p.y+=step.height*64*(u*(1-u))**3
 return p
}
function support(plan,t){
 const feet=plan.start.slice()
 let r=.5, offset=.038, phase='双脚支撑', current=null
 for(const s of plan.steps){
  if(t<s.begin)break
  current=s
  const swing=s.side===0?1:0, stance=1-swing
  const back=s.to.z<s.from.z
  const start=back?.114:-.013,end=back?-.013:.114
  if(t<s.lift){
   const u=(t-s.begin)/(s.lift-s.begin)
   const peak=r+(swing-r)*.32
   r=u<.28?r+(peak-r)*ease(u/.28):peak+(stance-peak)*ease((u-.28)/.72)
   offset+=(start-offset)*ease(u)
   phase=u<.28?'预压':'转移负载'
   break
  }
  feet[s.side]=footAt(s,t)
  if(t<s.land){
   r=stance;offset=start+(end-start)*ease((t-s.lift)/(s.land-s.lift))
   phase=s.side?'左脚摆动':'右脚摆动'
   break
  }
  const u=ease((t-s.land)/.32)
  r=stance+(swing-stance)*s.load*u
  offset=end+(.052-end)*u
  phase=u<1?'落地承重':'双脚支撑'
 }
 r=clip(r)
 const p=feet[1].clone().lerp(feet[0],r);p.y=0;p.z+=offset
 return {feet,p,r,phase,current}
}
// Solve c - (h/g)c'' = p on the complete preview, zero end velocities.
function preview(plan,end,hz){
 const n=Math.round(end*hz), frames=[]
 for(let i=0;i<=n;i++){
  const t=i/hz,f=(plan.support??support)(plan,t)
  f.t=t;f.ball=path(min(t,duration),plan.dir,plan.mode)
  frames.push(f)
 }
 solveMass(frames,hz)
 return frames
}
function solveMass(frames,hz){
 const n=frames.length-1,a=HEIGHT*hz*hz/G,upper=[]
 for(let i=0;i<=n;i++){
  const f=frames[i],prev=frames[i-1]
  const diag=1+(i===0||i===n?a:2*a)-a*(upper[i-1]||0)
  f.c=f.p.clone()
  if(prev)f.c.addScaledVector(prev.c,a)
  f.c.divideScalar(diag);upper.push(a/diag)
 }
 for(let i=n-1;i>=0;i--)frames[i].c.addScaledVector(frames[i+1].c,upper[i])
}
// A smooth pressure shift supplies the missing initial condition. Linearity
// gives the exact amplitude from a single unit response on the same grid.
function pinStart(frames,start){
 const weights=frames[0].fastStart?frames.map(({t})=>ease(t/.08)*(1-ease((t-.28)/.17))):frames.map(({t})=>ease(t/.16)*(1-ease((t-.32)/.48)))
 const response=weights.map(w=>({p:V(w,0,0)}))
 solveMass(response,FPS)
 const shift=start.c.clone().sub(frames[0].c).divideScalar(response[0].c.x)
 frames.forEach((f,i)=>{
  f.p.addScaledVector(shift,weights[i])
  f.c.addScaledVector(shift,response[i].c.x)
  const base=f.feet[1].clone().lerp(f.feet[0],f.r)
  if(abs(f.p.x-base.x)>.055||abs(f.p.z-base.z-.05)>.114)
   throw new RangeError('Initial pressure outside support at '+f.t)
 })
}
function cost(plan,now,end){
 // Reduced shoulder-to-ball estimate, with penalties for excessive stride and lateral sway.
 const frames=preview(plan,end,10)
 let cost=0
 for(const {t,c,p,ball} of frames){
  if(t<now-.3)continue
  const d=hypot(ball.x-c.x+.2,ball.z-c.z)
  cost+=.1*(28*(d-.595)**2+155*max(0,d-.748)**2+3*(c.x-ball.x-.2)**2+6*p.distanceToSquared(c))
 }
 return cost
}
export function choose(dir,mode='cruise'){
 const plan={start:initial(),steps:[],dir,mode}
 let now=.25,feet=plan.start.slice()
 while(now<duration-1.15){
  const end=min(duration,now+1.42),aim=path(end,dir,mode)
  // Waiting and stepping must pay the same terminal alignment cost.
  const alignment=(a,b)=>32*(.5*(a.x+b.x)-aim.x-.21)**2
  const spans=aim.z<path(now,dir,mode).z?[-.18,-.25,-.32,-.39]:[.18,.25,.32,.39]
  const scores=[cost(plan,now,end)+alignment(...feet)],best=[]
  for(let side=0;side<2;side++){
   const from=feet[side],other=feet[1-side]
   let win=Infinity
   for(const prep of [.4,.55])for(const swing of [.4,.5]){
    const lift=now+prep,land=lift+swing
    for(const span of spans)for(const width of [.16,.20,.24,.28,.32]){
     const to=V(other.x+(side?1:-1)*width,ANKLE,other.z+span)
     const stride=to.distanceTo(from)
     if(stride>.735||stride<.125)continue
     for(const load of [.59,.74]){
      const s={side,from,to,begin:now,lift,land,height:.05+.048*stride,load}
      plan.steps.push(s)
      const v=cost(plan,now,end)+.27+.50*stride**2+.13*(stride/swing)**2+
       7*(width-.223)**2+alignment(to,other)+
       (plan.steps.at(-2)?.side===side?.32:0)
      plan.steps.pop()
      if(v<win){win=v;best[side]=s}
     }
    }
   }
   scores.push(win)
  }
  const side=scores[1]<scores[2]?0:1
  if(scores[0]<=scores[side+1]){now+=.15;continue}
  const s=best[side];s.scores=scores
  plan.steps.push(s);feet[side]=s.to;now=s.land+.32
 }
 return plan
}

// A reduced posture node. Eliminate root translation by imposing the horizontal
// mass constraint and a smooth upper bound on hip height from both legs.
// Blend the two arm tasks in joint space, preserving link lengths.
function armFrame(c){
 const z=c.a.clone().cross(c.b).normalize()
 return new Quaternion().setFromRotationMatrix(new Matrix4().makeBasis(c.a,z.clone().cross(c.a),z))
}
function blendArm(rest,reach,t,L){
 if(t<=0)return rest
 if(t>=1)return reach
 const rot=armFrame(rest).slerp(armFrame(reach),t)
 const bend=rest.a.angleTo(rest.b)*(1-t)+reach.bend*t
 const a=V(1,0,0).applyQuaternion(rot),b=V(cos(bend),sin(bend),0).applyQuaternion(rot)
 return {a,b,bend,end:a.clone().multiplyScalar(L[0]).addScaledVector(b,L[1])}
}
function reconstruct(model,f,x,iterations){
 const {b,lengths}=model,[lean,twist,side,clav,lift,elbow]=x
 const yaw=f.hipYaw??clip((f.feet[0].z-f.feet[1].z)*.5,-.21,.21)
 const q=[f.c.x,1.007,f.c.z-.16*lean,.43*lean,yaw,.57*lean,twist,side,clav,lift,elbow,f.kneePole?.[0]??0,f.kneePole?.[1]??0]
 if(f.roll!=null)q.push(f.roll)
 const g=target(f.ball.clone().sub(V(f.c.x,0,f.c.z)),f.pad)
 g.wrist.x+=f.c.x;g.wrist.z+=f.c.z;g.ball=f.ball
 if(f.fixedWrist)g.wrist.copy(f.fixedWrist)
 if(f.wristPose){
  g.hand.copy(f.wristPose.hand)
  g.wrist.copy(f.wristPose.wrist)
 }
 if(f.right)g.hand.copy(f.right.hand.clone().slerp(g.hand,f.engage))
 const desired=f.transfer?g.hand.clone():null
 const t=trunk(q,b),base=V(...q.slice(0,3))
 const offsets=t.origins.map(v=>v.clone().sub(base))
 const chest=t.chest.clone().sub(base)
 const rot=t.rot
 const head=chest.clone().add(b.Neck.clone().applyQuaternion(rot)).add(b.Head.clone().applyQuaternion(rot))
 const [turn,raise]=f.leftClav??[0,-.12]
 t.leftClav=new Quaternion().setFromAxisAngle(V(0,1,0),turn)
  .multiply(new Quaternion().setFromAxisAngle(V(0,0,1),raise))
 const free=chest.clone().add(b.LeftShoulder.clone().applyQuaternion(rot))
  .add(b.LeftArm.clone().applyQuaternion(t.leftClav).applyQuaternion(rot))
 const armSwing=.13-.33*(f.feet[1].z-f.feet[0].z)
 const rest=f.freeChain?.end??V(.155,-.494,armSwing).clampLength(0,.552)
 const freeChain=f.freeChain??forward(0,inverse(0,rest,lengths[0],1.35),lengths[0])
 const torso=chest.multiplyScalar(.34).addScaledVector(head,.08)
  .addScaledVector(free,.05).addScaledVector(freeChain.a,.009).addScaledVector(rest,.01)
 let chains,com
 let height=f.limit??1.015
 const smoothMin=(a,b)=>(a+b-hypot(a-b,f.rounding??.017))*.5
 for(let k=0;k<iterations;k++){
  let y=height
  for(let i=1;i<=2;i++){
   // A free ankle may retract. Only a fixed contact limits body height.
   if(f.airborne?.[i-1])continue
   const o=offsets[i],p=f.feet[i-1],L=lengths[i]
   y=smoothMin(y,p.y-o.y+sqrt(max(.01,(L[0]+L[1]-.004)**2-(q[0]+o.x-p.x)**2-(q[2]+o.z-p.z)**2)))
  }
  q[1]=y
  base.set(...q.slice(0,3))
  // Pelvis .16, torso/head/free arm .47, reaching arm .05, each leg .16.
  com=base.clone().add(torso);chains=[]
  for(let i=0;i<3;i++){
   const o=offsets[i],origin=t.origins[i].copy(base).add(o),L=lengths[i]
   const d=(i?f.feet[i-1]:g.wrist).clone().sub(origin)
   if(i&&f.airborne?.[i-1]){
    const r=L[0]+L[1]-.004
    const band=.02,t=r-d.length()
    if(t<band)d.setLength(r-max(0,t+band)**2/(4*band))
   }
   let c=forward(i,inverse(i,d,L,q[10+i]),L)
   if(!i&&f.right){
    c=blendArm(f.right,c,f.engage,L)
    if(f.transfer){
     const {from,orientation,weight}=f.transfer
     const share=weight(c,desired,origin)
     c=blendArm(from,c,share,L)
     g.hand.slerpQuaternions(orientation,desired,share)
    }
   }
   chains.push(c)
   com.addScaledVector(o,i?.16:.05).addScaledVector(c.a,L[0]*(i?.105:.0335)).addScaledVector(c.b,L[1]*(i?.03:.01))
  }
  const rise=f.comHeight==null?0:f.comHeight-com.y
  if(k===iterations-1||abs(com.x-f.c.x)+abs(com.z-f.c.z)+abs(rise)<1e-13)break
  if(f.comHeight!=null)height=y+rise
  q[0]+=1.16*(f.c.x-com.x);q[2]+=1.16*(f.c.z-com.z)
 }
 return {q,t,g,chains,com,rest,freeChain,freeOrigin:free.add(base)}
}
const pref=[.13,.17,.01,.16,.06,0],scale=[.36,.42,.31,.32,.23,.63]
function residual(model,f,x){
 const {t,chains,g,q}=reconstruct(model,f,x,4)
 const d=t.origins[0].distanceTo(g.wrist),L=model.lengths[0][0]+model.lengths[0][1]
 if(f.effort){
  const [upper,lower]=model.lengths[0]
  const {a,b}=chains[0]
  // Gravity moments in Nm, using the same arm masses as the evaluator.
  const moments=[]
  for(const j of ['x','z']){
   const elbow=a[j]*upper,forearm=b[j]*lower
   moments.push(G*((2.1*.45+1.4)*elbow+.7*forearm)/15,G*.7*forearm/10)
  }
  return [...x.map((v,i)=>(v-pref[i])/scale[i]),...moments.map(m=>m*2.2),
   max(0,d-L+.026)*115,(q[1]-1.005)*12,max(0,chains[0].bend-2.35)*4]
 }
 return [...x.map((v,i)=>(v-pref[i])/scale[i]),(d-L+.061)*10,max(0,d-L+.028)*115,
  (q[1]-1.005)*12, (chains[0].a.x+.26)*.56,(chains[0].a.y+.38)*.49]
}
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0)
const lo=[-.1,-.49,-.45,-.08,-.08,-.95],hi=[.97,.77,.45,.51,.36,.95]
// Block Gauss-Seidel Gauss-Newton sweeps with first and second difference costs.
function optimize(model,frames){
 const stride=5,n=(frames.length-1)/stride+1, nodes=Array.from({length:n},()=>pref.slice())
 for(let pass=0;pass<12;pass++)for(let k=0;k<n;k++){
  const i=pass%2?n-1-k:k,x=nodes[i],f=frames[i*stride],r=residual(model,f,x)
  const A=new Float64Array(36),b=new Float64Array(6),J=[]
  const terms=[]
  for(const [coeff,w] of [[[1,-1],1.3],[[1,-2,1],1.8]]){
   for(let m=0;m<coeff.length;m++){
    if(i<m||i-m+coeff.length>n)continue
    terms.push([coeff[m],w,x.map((_,j)=>coeff.reduce((s,c,l)=>s+c*nodes[i-m+l][j],0))])
   }
  }
  for(let j=0;j<6;j++){
   const y=x.slice();y[j]+=.0001
   const col=residual(model,f,y).map((v,l)=>(v-r[l])*1e4)
   J.push(col);b[j]=-dot(col,r)
   for(let l=0;l<=j;l++)A[6*j+l]=dot(col,J[l])
   A[7*j]+=.4/scale[j]**2
   for(const [c,w,d] of terms){
    A[7*j]+=w*c*c/scale[j]**2
    b[j]-=w*c*d[j]/scale[j]**2
   }
  }
  solve(A,b,6)
  for(let j=0;j<6;j++)x[j]=clip(x[j]+clip(b[j],-.2,.2),lo[j],hi[j])
 }
 // Bound both Bezier handles at a knot with the same tangent. This keeps
 // the whole cubic inside the joint box without clipping individual frames.
 const tangents=nodes.map((x,i)=>x.map((a,j)=>{
  const radius=3*min(hi[j]-a,a-lo[j])
  return clip(.5*(nodes[min(n-1,i+1)][j]-nodes[max(0,i-1)][j]),-radius,radius)
 }))
 for(let i=0;i<frames.length;i++){
  const k=Math.floor(i/stride),u=i/stride-k
  const at=j=>nodes[clip(j,0,n-1)]
  frames[i].x=at(k).map((a,j)=>{
   const b=at(k+1)[j]
   return a+(b-a)*u*u*(3-2*u)+u*(1-u)*((1-u)*tangents[k][j]-u*tangents[min(k+1,n-1)][j])
  })
 }
}
const starts=new WeakMap()
export function restStart(model){
 if(!starts.has(model)){
  const hold={start:initial(),steps:[],dir:0,mode:'hold'}
  starts.set(model,evaluatePlan(model,hold).frames[0])
 }
 return starts.get(model)
}
export function generate(model,dir,mode){
 const plan=choose(dir,mode)
 return evaluatePlan(model,plan,null,restStart(model))
}
export function evaluatePlan(model,plan,adjustGoal,start,holdFrames=0){
 if(!Number.isInteger(holdFrames)||holdFrames<0||holdFrames%5)throw new RangeError('Hold must span whole posture nodes')
 const frames=preview(plan,duration+holdFrames/FPS,FPS)
 if(start)pinStart(frames,start)
 if(adjustGoal)frames.forEach(adjustGoal)
 optimize(model,frames)
 if(start)for(const f of frames){
  const w=ease((f.t-1/FPS)/.4)
  f.x=f.x.map((v,j)=>start.x[j]+w*(v-start.x[j]))
 }
 fitHeight(model,frames,start)
 rebuild(model,frames)
 return {plan,frames}
}
export function fitHeight(model,frames,start){
 // Anticipate leg extension. Build a smooth hip-height ceiling from upcoming
 // and past constraints, then solve horizontal mass and contacts again.
 const heights=frames.map(f=>reconstruct(model,f,f.x,7).q[1])
 const ceiling=heights.map((_,i)=>min(...heights.slice(max(0,i-20),i+21)
  .map((v,j)=>v+1.55*((max(0,i-20)+j-i)/FPS)**2)))
 frames.forEach((f,i)=>{
  let sum=0
  for(let j=-5;j<=5;j++)sum+=ceiling[clip(i+j,0,frames.length-1)]
  f.limit=sum/11-.004
  if(start)f.limit=start.limit+ease((f.t-1/FPS)/.4)*(f.limit-start.limit)
 })
}
export function rebuild(model,frames,first=0){
 for(const f of frames.slice(first)){
  f.pose=reconstruct(model,f,f.x,14)
  const {chains,t,g}=f.pose
  f.err=chains.map((c,i)=>c.end.clone().add(t.origins[i]).distanceTo(i?f.feet[i-1]:g.wrist))
 }
 for(const [i,f] of frames.entries()){
  if(i<first-1)continue
  const c=f.pose.com
  const a=frames[max(0,i-1)].pose.com.clone().add(frames[min(frames.length-1,i+1)].pose.com).addScaledVector(c,-2).multiplyScalar(FPS**2)
  f.check=c.clone().addScaledVector(a,-HEIGHT/G);f.check.y=0
 }
}

export {solveMass,footAt,ease,reconstruct,lo,hi,pref,scale}
