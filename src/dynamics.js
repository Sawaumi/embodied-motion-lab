import {Vector3,Euler} from 'three'
import {trunk,target} from './solver.js'
import {reconstruct} from './walk.js'
const V=(...x)=>new Vector3(...x)
const up=V(0,1,0)
const clamp=(v,a,b)=>Math.max(a,Math.min(b,v))

// Positive definite normal equations, task rows with normalized residuals.
function solve(columns,r){
 const n=columns.length
 const dot=(a,b)=>a.reduce((s,x,j)=>s+x*b[j],0)
 const rows=columns.map((c,i)=>columns.map((d,j)=>dot(c,d)+(i===j?1e-5:0)).concat(-dot(c,r)))
 for(let k=0;k<n;k++){
  const a=rows[k],scale=a[k]
  for(let j=k;j<=n;j++)a[j]/=scale
  for(let i=0;i<n;i++)if(i!==k){
   const b=rows[i],z=b[k]
   for(let j=k;j<=n;j++)b[j]-=z*a[j]
  }
 }
 return rows.map(a=>a[n])
}

// Task-space solve on the trunk only. Contact is owned by Whole.
export class Dynamics{
 intent(body,local,dt){
  this.fatigue=1-body.reserve.left/body.reserve.capacity
  // Estimate reach from the last solved shoulder before committing a hand task.
  const shoulder=body.pose?.t.origins[0]??V(-.16,1.39,0)
  if(body.grasp){
   this.intentWeight=body.grasp.reach(body,local,shoulder,dt)
  }else{
   const reachError=shoulder.distanceTo(target(local).wrist)-body.model.lengths[0].reduce((a,b)=>a+b)
   const canReach=local.z>.07&&local.z<.68&&reachError<(body.engage>.3?.31:.21)
   const close=body.velocity.length()<.18&&body.speed<1.2
   const active=body.task==='carry'||(body.task==='touch'&&!body.touched&&close&&canReach)
   this.handWeight??=[body.engage,0]
   body.engage=clamp(this.spring('handWeight',active?1:0,16,1,dt),0,1)
   if(body.engage<1e-5&&!active)body.engage=0
   const front=clamp((local.z+.11)/.28,0,1)
   this.intentWeight=front*front*(3-2*front)
   const carry=V(-.19,1.21-.07*this.fatigue,.33)
   const reach=local.clone().sub(carry),excess=Math.max(0,reach.length()-.32)
   if(excess&&body.task==='carry')reach.setLength(.32+.16*Math.tanh(excess/.16))
   const wish=carry.addScaledVector(reach,this.intentWeight)
   if(body.task!=='carry')wish.sub(shoulder).clampLength(0,.93).add(shoulder)
   body.hand.lerp(wish,1-Math.exp(-dt*20))
  }
  const aim=local.clone().addScaledVector(body.velocity.clone().applyAxisAngle(up,-body.heading),.14)
  // A walking waypoint is a direction, not a nearby object to stare at.
  if(body.grasp?.held)aim.lerp(V(0,1.55,1),body.grasp.settle)
  const walk=body.task==='walk'
  if(walk){
   const direction=(body.desired??body.velocity).clone().applyAxisAngle(up,-body.heading)
   if(direction.length()>.18)aim.copy(direction)
   else if(body.desired||Math.hypot(local.x,local.z)<.22)aim.set(0,0,1)
  }
  const turn=body.planner.halt?.turn
  // A balance correction while standing can point backwards. During
  // walking the gaze tracks the route even when the yaw error is zero.
  const steering=walk&&!body.grasp?.held&&body.lookAhead!=null
  const yaw=steering?body.lookAhead:turn!=null?turn-body.heading:Math.atan2(aim.x,aim.z)
  if(steering)this.look??=[0,0]
  const pitch=walk?.045:Math.atan2(1.62-aim.y,Math.hypot(aim.x,aim.z))
  // Small corrections should cost more than eye movement. Give a real
  // change of bearing a faster response, including a braking pivot.
  const error=Math.abs(yaw-(this.look?.[0]??yaw))
  const response=7+12*clamp(error/.5,0,1)
  // Redirect the gaze even when the velocity command has fallen to
  // zero during braking. Unwind the head as the pelvis catches up.
  const preview=yaw-Math.sign(yaw)*clamp(.085*(body.yawRate??0)*Math.sign(yaw),0,Math.abs(yaw))
  const angle=steering?.56*Math.tanh(preview/1.58):clamp(yaw,-1.38,1.38)
  const gaze=this.spring('look',angle,steering?23:response,1,dt)
  this.gaze=[gaze,this.spring('nod',clamp(pitch,-.55,.72),9,1,dt)]
  return [0,0,0,.12,.07,0]
 }
 spring(key,goal,k,z,dt){
  const pair=this[key]??=[goal,0]
  const a=k*k*(goal-pair[0])-2*z*k*pair[1]
  pair[1]+=dt*a
  pair[0]+=dt*pair[1]
  return pair[0]
 }
 support(body,f,x,dt){
  const a=body.planner.acc.clone().applyAxisAngle(up,-body.heading)
  const s=body.active
  const braking=clamp(-a.z/3,0,1)
  const load=clamp(body.speed/1.7,0,1)
  const chord=Math.max(0,s?.span??0)
  // Preview the support arc by the response time of the leg spring.
  const stance=s?f.feet[1-s.side].z:0
  const advance=body.motion.dot(V(0,0,1).applyAxisAngle(up,body.heading))
  const radius=chord*.5
  const next=s?s.to.clone().sub(body.center).applyAxisAngle(up,-body.heading).z:0
  const shift=advance*.06
  const forward=Math.min(radius,Math.abs(stance-shift),Math.abs(next-shift))
  // The loaded leg can vault higher when the hip passes the ankle.
  // Keep the flexion reserve at transfer and during braking.
  const split=(f.feet[0].z-f.feet[1].z)/body.L
  const vault=Math.exp(-4*split*split)
  const rest=1.029+.006*vault-load*forward**2/(3*body.L)-.039*braking*(body.planner.halt?1:0)
  const y=this.spring('height',rest,25,.69,dt)
  f.limit=Math.min(f.limit,y)
  if(body.vertical){
   f.comHeight=body.vertical.y
   f.airborne=body.feet.map(p=>p.y>1e-7)
   f.limit=f.comHeight-(body.pose?body.pose.com.y-body.pose.q[1]:.038)
  }
  f.rounding=body.vertical?(s?.run?.0006:.0035):.026-.010*vault
  const resistance=body.braking??braking
  // A runner can change angular velocity on the ground. The steering
  // effort is carried into the next flight instead of returning to zero.
  if(body.shear&&s?.run){
   if(body.normal>.05)this.stanceEffort=body.shear.clone()
   a.copy(this.stanceEffort??body.shear).applyAxisAngle(up,-body.heading)
  }
  // Retain the direction of a sustained braking impulse in the world
  // frame. As the hips turn it becomes a sideways brace, even if the
  // force has already begun to ebb.
  const brakingTurn=body.facing!=null&&body.stop
  if(brakingTurn||this.brace){
   this.brace??=V()
   const wish=brakingTurn?body.shear:V()
   this.brace.lerp(wish,1-Math.exp(-dt*12))
   if(!brakingTurn&&this.brace.lengthSq()<1e-6)this.brace=null
  }
  const pitch=.045+.055*load+Math.atan2(a.z,9.81)-.05*resistance
  x[0]=this.spring('pitch',clamp(pitch,body.vertical?-.19:-.265,.32),12,.68,dt)
  x[2]=this.spring('bank',clamp(-Math.atan2(a.x,9.81),-.24,.24),9,.72,dt)
  if(this.brace){
   const impulse=this.brace.clone().applyAxisAngle(up,-body.heading)
   const share=clamp(this.brace.length()/1.8,0,1)
   x[0]+=share*(clamp(.02+Math.atan2(impulse.z,11),-.205,.19)-x[0])
   x[2]+=share*(clamp(-Math.atan2(impulse.x,10),-.28,.28)-x[2])
  }
  if(body.running){
   const recoil=clamp(.032*body.vertical.v,-.035,.035)
   x[0]+=body.running*((.025*body.speed-.04)*(1-resistance)+recoil)
  }
  body.planner.lean=x[0]
 }
 pose(body,f,ref,dt){
  const model=body.model
  f.engage=body.engage
  f.pad=body.grasp?.pad
  if(body.task!=='carry')f.right=body.right.step(body,dt,-1)
  // Hip yaw saturates well before full stride. Use the actual foot
  // separation for thoracic counter-rotation, independent of that limit.
  const separation=f.feet[0].z-f.feet[1].z
  let yaw=clamp(separation*.5,-.21,.21)
  let swing=.115*Math.tanh(.99*separation/body.L)
  if(body.vertical){
   const legs=body.pose?.chains
   const difference=legs?legs[1].a.z-legs[2].a.z:0
   const moment=this.spring('hipMomentum',difference,36,.84,dt)
   yaw+=body.running*(.11*moment-yaw)
   swing+=body.running*(.27*Math.tanh(1.6*moment)-swing)
   const steering=this.spring('steering',clamp(Math.abs(body.lookAhead??0),0,1),21,1,dt)
   yaw*=1-.83*steering
   swing*=1-.89*steering
   f.hipYaw=yaw
   // The IK tangent chart turns in the opposite sense to world yaw.
   // Let the knee follow the foot without locking it to a rigid plane.
   if(body.task==='walk'&&!body.grasp?.held)f.kneePole=body.yaw.map(angle=>{
    const error=angle-body.heading
    return -.76*Math.atan2(Math.sin(error),Math.cos(error))
   })
  }
  f.roll=this.spring('pelvis',-.068*(2*body.r-1),15,.74,dt)
  const lead=this.spring('shoulders',body.lookAhead?.38*this.gaze[0]:0,25,1,dt)
  const attention=.18*this.gaze[0]+lead+.08*f.engage
  ref[1]=-yaw-swing+attention
  ref[3]*=f.engage;ref[4]*=f.engage
  if(body.vertical){
   const clavicle=arm=>{
    const front=arm.a.z
    const lift=(1+arm.a.y)*.115+Math.abs(arm.a.x)*.055
    return [.14*front,lift]
   }
   const [turn,lift]=clavicle(f.freeChain)
   f.leftClav=[-turn,-.12+lift]
   const [reach,raise]=clavicle(f.right)
   ref[3]+=(1-f.engage)*reach
   ref[4]+=(1-f.engage)*raise
  }
  ref[2]-=f.roll*.6
  ref[0]+=.035*this.fatigue
  const low=clamp(1.18-f.ball.y,0,.42)*f.engage*(1-(body.grasp?.settle??0))
  ref[0]+=low*.91
  f.limit-=low*.36
  if(body.vertical)body.reachDrop=low*.36
  ref[4]+=clamp(f.ball.y-1.48,0,.42)*f.engage*.72
  f.wristPose=body.grasp?.wristPose(body,dt)
  const wrist=f.wristPose?.wrist??target(f.ball,f.pad).wrist,L=model.lengths[0].reduce((a,b)=>a+b)
  const prior=this.q??ref
  const scale=[.055,.22,.09,.21,.15]
  // Penalize disturbances in the resulting chest frame, after pelvis
  // rotation. Sustained lean, banking and reaching move the neutral pose.
  const comfort=this.spring('stability',body.comfort,12,1,dt)
  const neutral=this.spring('inclination',ref[0],body.planner.halt?24:6+12*(body.braking??0),1,dt)
  const intentional=body.planner.halt?ref[0]:neutral
  const counter=this.spring('counter',-swing,17,.9,dt)
  const bankGoal=this.spring('lateral',ref[2]+f.roll*.6,this.brace?18:6,1,dt)
  const chestAngles=rot=>{
   const a=new Euler().setFromQuaternion(rot,'YXZ')
   return [a.x,a.y,a.z]
  }
  const task=x=>{
   const [lean,twist,bank,clav,lift]=x
   const q=[0,f.limit,-.16*lean,.43*lean,yaw,.57*lean,twist,bank,clav,lift,0,0,0,f.roll]
   const t=trunk(q,model.b),shoulder=t.origins[0]
   const d=shoulder.distanceTo(wrist)
   const r=x.map((v,i)=>(v-ref[i])/scale[i])
   const angles=chestAngles(t.rot)
   const goal=[intentional,counter+attention,bankGoal]
   for(let i=0;i<3;i++){
    r.push(comfort*(angles[i]-goal[i])/[.032,.082,.053][i])
    if(this.chest)r.push(comfort*(angles[i]-this.chest[i])/(dt*[1.5,5,.95][i]))
   }
   r.push((d-.76*L)*4*f.engage,Math.max(0,d-L+.025)*42*this.intentWeight*f.engage,
    (clav-f.engage*(.12+.55*twist))*3,(lift-f.engage*(.07+.24*lean))*4)
   return r
  }
  let x=prior.slice(0,5)
  for(let k=0;k<2;k++){
   const r=task(x)
   const cols=x.map((v,i)=>{
    const trial=x.slice();trial[i]+=.001
    return task(trial).map((n,j)=>(n-r[j])*1000)
   })
   const dx=solve(cols,r)
   x=x.map((v,i)=>v+dx[i])
  }
  // The first three axes already have a rate cost in task space.
  this.q=x.map((v,i)=>prior[i]+clamp((v-prior[i])*(i<3?1:1-Math.exp(-dt*32)),-dt*8,dt*8))
  body.grasp?.transfer(body,f,dt)
  const p=reconstruct(model,f,[...this.q,0],9)
  this.chest=chestAngles(p.t.rot)
  const roll=this.spring('headRoll',this.chest[2]/(1+8*comfort**2),8,1,dt)
  const nod=this.spring('headPitch',(this.chest[0]-neutral)/(1+5*comfort**2),10,1,dt)
  p.gaze=[this.gaze[0],this.gaze[1]+nod,roll]
  return p
 }
}
