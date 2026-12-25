import {Vector3 as Vec} from 'three'
import {trunk,inverse,forward,solve,target} from './solver.js'
const V=(...x)=>new Vec(...x), {sin,cos,sqrt,max,min,abs,hypot}=Math
const clip=(v,a=0,b=1)=>min(b,max(a,v)), ease=x=>{x=clip(x);return clip(x*x*x*(10+x*(-15+6*x)))}
export const FPS=60, G=9.81, HEIGHT=.98, duration=7.5
export function path(t,dir){
 // Cruise between two short acceleration ramps.
 const ramp=x=>x<0?0:x<.6?x*x/1.2:x-.3
 const d=.26*(ramp(t-.25)-ramp(t-6.45))
 return V(-.22+dir*d*.265,1.255+.045*sin(d*3),.56+d)
}
function initial(){

 return [V(-.127,.092,0),V(.127,.092,0)]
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
  if(t<s.lift){
   const u=(t-s.begin)/(s.lift-s.begin)
   const peak=r+(swing-r)*.32
   r=u<.28?r+(peak-r)*ease(u/.28):peak+(stance-peak)*ease((u-.28)/.72)
   offset+=(-.013-offset)*ease(u)
   phase=u<.28?'预压':'转移负载'
   break
  }
  feet[s.side]=footAt(s,t)
  if(t<s.land){
   r=stance;offset=-.013+.127*ease((t-s.lift)/(s.land-s.lift))
   phase=s.side?'左脚摆动':'右脚摆动'
   break
  }
  const u=ease((t-s.land)/.32)
  r=stance+(swing-stance)*s.load*u
  offset=.114-.062*u
  phase=u<1?'落地承重':'双脚支撑'
 }
 r=clip(r)
 const p=feet[1].clone().lerp(feet[0],r);p.y=0;p.z+=offset
 return {feet,p,r,phase,current}
}
// Solve c - (h/g)c'' = p on the complete preview, zero end velocities.
function preview(plan,end,hz){
 const n=Math.round(end*hz), a=HEIGHT*hz*hz/G, frames=[], upper=[]
 for(let i=0;i<=n;i++){
  const t=i/hz,f=support(plan,t),prev=frames[i-1]
  const diag=1+(i===0||i===n?a:2*a)-a*(upper[i-1]||0)
  f.c=f.p.clone()
  if(prev)f.c.addScaledVector(prev.c,a)
  f.c.divideScalar(diag);upper.push(a/diag)
  f.t=t;f.ball=path(t,plan.dir)
  frames.push(f)
 }
 for(let i=n-1;i>=0;i--)frames[i].c.addScaledVector(frames[i+1].c,upper[i])
 return frames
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
export function choose(dir){
 const plan={start:initial(),steps:[],dir}
 let now=.25,feet=plan.start.slice()
 while(now<duration-1.15){
  const end=min(duration,now+1.42),scores=[cost(plan,now,end)],best=[]
  for(let side=0;side<2;side++){
   const from=feet[side],other=feet[1-side]
   let win=Infinity
   for(const prep of [.4,.55])for(const swing of [.4,.5]){
    const lift=now+prep,land=lift+swing
    const aim=path(land+.36,dir)
    for(const span of [.18,.25,.32,.39])for(const width of [.18,.24,.30]){
     const to=V(other.x+(side?1:-1)*width,.092,other.z+span)
     const stride=to.distanceTo(from)
     if(stride>.735||stride<.125)continue
     for(const load of [.59,.74]){
      const s={side,from,to,begin:now,lift,land,height:.05+.048*stride,load}
      plan.steps.push(s)
      const v=cost(plan,now,end)+.27+.50*stride**2+.13*(stride/swing)**2+
       7*(width-.223)**2+4*(.5*(to.x+other.x)-aim.x-.21)**2+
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
function reconstruct(model,f,x,iterations){
 const {b,lengths}=model,[lean,twist,side,clav,lift,elbow]=x
 const yaw=clip((f.feet[0].z-f.feet[1].z)*.5,-.21,.21)
 const q=[f.c.x,1.007,f.c.z-.16*lean,.43*lean,yaw,.57*lean,twist,side,clav,lift,elbow,0,0]
 const g=target(f.ball.clone().sub(V(f.c.x,0,f.c.z)))
 g.wrist.x+=f.c.x;g.wrist.z+=f.c.z;g.ball=f.ball
 if(f.fixedWrist)g.wrist.copy(f.fixedWrist)
 const t=trunk(q,b),base=V(...q.slice(0,3))
 const offsets=t.origins.map(v=>v.clone().sub(base))
 const chest=t.chest.clone().sub(base)
 const rot=t.hip.clone().multiply(t.turn).multiply(t.turn).multiply(t.turn)
 const head=chest.clone().add(b.Neck.clone().applyQuaternion(rot)).add(b.Head.clone().applyQuaternion(rot))
 const free=chest.clone().add(b.LeftShoulder.clone().applyQuaternion(rot)).add(b.LeftArm.clone().applyAxisAngle(V(0,0,1),-.12).applyQuaternion(rot))
 const armSwing=.13-.33*(f.feet[1].z-f.feet[0].z)
 const rest=V(.155,-.494,armSwing).clampLength(0,.552)
 const freeChain=forward(0,inverse(0,rest,lengths[0],1.35),lengths[0])
 const torso=chest.multiplyScalar(.34).addScaledVector(head,.08)
  .addScaledVector(free,.05).addScaledVector(freeChain.a,.009).addScaledVector(rest,.01)
 let chains,com
 const smoothMin=(a,b)=>(a+b-hypot(a-b,.017))*.5
 for(let k=0;k<iterations;k++){
  let y=f.limit??1.015
  for(let i=1;i<=2;i++){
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
   const c=forward(i,inverse(i,d,L,q[10+i]),L)
   chains.push(c)
   com.addScaledVector(o,i?.16:.05).addScaledVector(c.a,L[0]*(i?.105:.0335)).addScaledVector(c.b,L[1]*(i?.03:.01))
  }
  if(k===iterations-1||abs(com.x-f.c.x)+abs(com.z-f.c.z)<1e-13)break
  q[0]+=1.16*(f.c.x-com.x);q[2]+=1.16*(f.c.z-com.z)
 }
 return {q,t,g,chains,com,rest,freeChain}
}
const pref=[.13,.17,.01,.16,.06,0],scale=[.36,.42,.31,.32,.23,.63]
function residual(model,f,x){
 const {t,chains,g,q}=reconstruct(model,f,x,4)
 const d=t.origins[0].distanceTo(g.wrist),L=model.lengths[0][0]+model.lengths[0][1]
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
 for(let i=0;i<frames.length;i++){
  const k=Math.floor(i/stride),u=i/stride-k
  const at=j=>nodes[clip(j,0,n-1)]
  frames[i].x=at(k).map((a,j)=>{
   const b=at(k+1)[j]
   return a+(b-a)*u*u*(3-2*u)+.5*u*(1-u)*((1-u)*(b-at(k-1)[j])-u*(at(k+2)[j]-a))
  })
 }
}
export function generate(model,dir){
 return evaluatePlan(model,choose(dir))
}
export function evaluatePlan(model,plan,adjustGoal){
 const frames=preview(plan,duration,FPS)
 if(adjustGoal)frames.forEach(adjustGoal)
 optimize(model,frames)
 // Anticipate leg extension. Build a smooth hip-height ceiling from upcoming
 // and past constraints, then solve horizontal mass and contacts again.
 const heights=frames.map(f=>reconstruct(model,f,f.x,7).q[1])
 const ceiling=heights.map((_,i)=>min(...heights.slice(max(0,i-20),i+21)
  .map((v,j)=>v+1.55*((max(0,i-20)+j-i)/FPS)**2)))
 frames.forEach((f,i)=>{
  let sum=0
  for(let j=-5;j<=5;j++)sum+=ceiling[clip(i+j,0,frames.length-1)]
  f.limit=sum/11-.004
 })
 for(const f of frames){
  f.pose=reconstruct(model,f,f.x,14)
  const {chains,t,g}=f.pose
  f.err=chains.map((c,i)=>c.end.clone().add(t.origins[i]).distanceTo(i?f.feet[i-1]:g.wrist))
 }
 for(const [i,f] of frames.entries()){
  const c=f.pose.com
  const a=frames[max(0,i-1)].pose.com.clone().add(frames[min(frames.length-1,i+1)].pose.com).addScaledVector(c,-2).multiplyScalar(FPS**2)
  f.check=c.clone().addScaledVector(a,-HEIGHT/G);f.check.y=0
 }
 return {plan,frames}
}





export {reconstruct,lo,hi,pref,scale}
