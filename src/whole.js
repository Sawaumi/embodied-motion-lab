import {Vector3} from 'three'
import {GraspGoal} from './grasp.js'
import {Pursuit} from './controller.js'
import {FreeArm} from './free-arm.js'
import {profile,project} from './contact.js'
import {reachLimit} from './momentum.js'
import {Dynamics} from './dynamics.js'
import {swingWork} from './momentum.js'
const axis=a=>new Vector3(Math.sin(a),0,Math.cos(a))
const clamp=(x,l,h)=>Math.max(l,Math.min(h,x))
const wrap=x=>Math.atan2(Math.sin(x),Math.cos(x))

// Mechanical power budget for horizontal propulsion + an amortized swing
// and shoulder cost. Negative work never refills the tank directly.
export class Reserve{
 constructor({steady=325,burst=690,capacity=750}={}){
  this.steady=steady;this.burst=burst;this.capacity=capacity
  this.left=capacity;this.watts=0
 }
 available(dt){
  return this.steady+Math.min(this.burst-this.steady,this.left/dt,
   (this.burst-this.steady)*Math.min(1,this.left/(this.capacity*.22)))
 }
 spend(w,dt){
  this.watts=w
  this.left=clamp(this.left+dt*(this.steady-w)*(w<this.steady?.26:1),0,this.capacity)
 }
}

export class Whole extends Pursuit{
 constructor(model,options={}){
  // Upper-body stabilization and sagittal collision cost use separate weights.
  const {comfort=1,impactWeight=0,...plannerOptions}=options
  super(model,{...plannerOptions,comfort:impactWeight})
  this.motion=new Vector3()
  this.approachDecel=1.65
  this.arm=new FreeArm()
  this.right=new FreeArm()
  this.comfort=clamp(comfort,0,2)
  this.task=options.task??'touch'
  this.engage=this.task==='carry'?1:0
  if(this.task==='grasp')this.grasp=new GraspGoal(this,options)
  this.touched=null
  this.reserve=new Reserve(options)
  this.dynamics=new Dynamics()
  this.planner.integrate=(_,desired,dt,s,t)=>this.integrate(desired,dt,s,t)
 }
 heelStrike(s){return -clamp(s.span*.38,0,.26)}
 // Continuous walking has a speed objective and no position debt.
 walkAt(speed){
  this.paceCommand=clamp(speed,.25,2)
  this.stopTrial=null
  this.planner.halt=null
 }
 beginStop(){
  this.paceCommand=null
  super.beginStop()
  const h=this.planner.halt
  if(h)h.end=h.origin.clone().addScaledVector(h.dir,Math.max(h.distance,.44*h.initial.length())-.038)
  if(this.task==='walk'){
   // Stop at the predicted braking destination, not the navigation reference.
   this.ball.copy(h?h.end.clone().addScaledVector(h.dir,.038):this.center).setY(1.26)
   this.last.copy(this.ball)
   return
  }
  if(!h)return
  const beyond=this.ball.clone().sub(h.end).setY(0)
  if(beyond.dot(h.dir)<-.055){
   h.turn=this.heading+wrap(Math.atan2(beyond.x,beyond.z)+.40-this.heading)
   // Keep the eventual carry point reachable even after a long overrun.
   h.end.addScaledVector(beyond.clone().normalize(),clamp(beyond.length()-.5,-.09,.22))
  }
 }
 pivotStep(state,h,look){
  const delta=wrap(h.turn-state.heading)
  if(Math.abs(delta)<.01){
   if(!look)this.stopTrial.turned=true
   return null
  }
  const side=state.next,other=1-side,from=state.feet[side]
  const first=!state.finishing
  const facing=first?state.heading+.52*delta:h.turn
  const final=j=>h.end.clone().addScaledVector(axis(h.turn+Math.PI/2),j?.105:-.105)
  const pivot=first?clamp(delta*.35,-.85,.85):wrap(h.turn-state.yaw[other])
  const anchor=state.feet[other].clone().addScaledVector(axis(state.yaw[other]),.14)
  const next={feet:state.feet.slice(),yaw:state.yaw.slice(),heading:facing,next:other,finishing:first}
  next.yaw[other]+=pivot
  next.feet[other]=anchor.clone().addScaledVector(axis(next.yaw[other]),-.14)
  next.yaw[side]=first?facing+.20*delta:h.turn
  const to=final(side).addScaledVector(axis(h.turn),.14).addScaledVector(axis(next.yaw[side]),-.14)
  next.feet[side]=to
  const length=from.distanceTo(to),total=Math.max(.39,.13+length/4.5),transfer=.105
  return {state,next,side,from,to,span:0,length,total,transfer,swing:total-transfer,
   turn:true,brake:true,pivot,anchor,work:swingWork(length,0,total-transfer,this.planner.config)}
 }
 pivotFoot(s,u,feet,yaw,angles){
  const j=1-s.side,v=clamp((u-.08)/.8,0,1)
  yaw[j]+=s.pivot*v*v*(3-2*v)
  feet[j].copy(s.anchor).addScaledVector(axis(yaw[j]),-.14)
  angles[j]+=.24*16*u*u*(1-u)*(1-u)
 }
 propose(state,continuing,look=0){
  const h=this.planner.halt
  if(h?.turn!=null)return this.pivotStep(state,h,look)
  if(this.paceCommand!=null){
   const side=state.next
   const base=state.feet[0].clone().lerp(state.feet[1],.5)
   const s=this.planner.choose(this,{state,continuing,look,side,other:1-side,
    facing:state.heading,bearing:0,base,brake:false,closing:false,capture:0,command:this.paceCommand})
   return this.budgetStep(s,state,continuing,look)
  }
  // Let a moving waypoint leave the standing tolerance before launch.
  // The carry planner would otherwise try to back away from a near hand.
  if(!h&&this.task==='walk'&&!continuing&&this.motion.length()<.12&&
     this.ball.clone().sub(this.center).setY(0).length()<.12)return null
  const touch=this.task==='touch'
  const heightGap=Math.abs(this.ball.y-1.41)
  const reachZ=Math.sqrt(Math.max(.04,.54**2-(heightGap*.83)**2))
  const still=this.velocity.length()<.12&&this.motion.length()<.38
  if(!h&&touch&&still&&!look){
   const d=this.ball.clone().sub(this.center)
   const f=axis(state.heading),l=axis(state.heading+Math.PI/2)
   const z=d.dot(f),x=d.dot(l)+.18
   if(this.touched||z>.17&&Math.abs(x)<.21&&Math.hypot(z,x)<reachZ+.055)return null
  }
  const refine=touch&&heightGap>.28&&still&&!this.touched
  if(!h&&(this.grasp||(this.task==='walk'||refine)&&this.velocity.length()<.12)){
   const base=state.feet[0].clone().lerp(state.feet[1],.5)
   const goal=this.grasp?this.grasp.destination(this,look):this.ball.clone().setY(0)
   if(refine)goal.addScaledVector(axis(state.heading),-Math.min(.38,reachZ-.035)).addScaledVector(axis(state.heading+Math.PI/2),.18)
   const d=goal.clone().sub(base),dist=d.length()
   const turnToGoal=this.grasp?wrap(Math.atan2(this.grasp.direction.x,this.grasp.direction.z)-state.heading):0
   const align=this.grasp&&(dist<.56||dist<.72&&d.dot(this.grasp.direction)<0)
   const arrived=this.grasp
    ? dist<.09&&Math.abs(turnToGoal)<.29
    : dist<(refine?.055:.115)&&this.motion.length()<.4
   if(arrived)return null
   if(!align&&!refine&&dist>.38){
    const bearing=wrap(Math.atan2(d.x,d.z)-state.heading)
    const facing=state.heading+clamp(bearing,-.66,.66)
    const side=continuing||Math.abs(bearing)<.2?state.next:bearing>0?1:0
    const remaining=goal.clone().sub(state.feet[1-side]).dot(axis(facing))-.038
    // Bound approach speed by the remaining braking distance.
    const command=Math.min(this.grasp?.pace??1.75,Math.sqrt(2*this.approachDecel*Math.max(.08,remaining-.15)))
    const s=this.planner.choose(this,{state,continuing,look,side,other:1-side,
     facing,bearing,base,brake:false,closing:false,capture:0,command})
    if(s){
     const span=s.turn?0:clamp(remaining,0,s.span)
     s.to.addScaledVector(axis(facing),span-s.span)
     s.span=span;s.length=s.to.distanceTo(s.from);s.work=null
     s.destination=true
     return this.budgetStep(s,state,continuing,look)
    }
   }
   if(dist<.72){
    const heading=state.heading+clamp(turnToGoal,-.68,.68)
    const side=align&&!continuing&&Math.abs(turnToGoal)>.2?(turnToGoal>0?1:0):state.next
    const other=1-side,from=state.feet[side]
    const target=goal.addScaledVector(axis(heading),-.038)
    if(align)target.sub(base).clampLength(0,Math.abs(turnToGoal)>.68 ? .10 : .45).add(base)
    const offset=axis(heading+Math.PI/2).multiplyScalar(side?.105:-.105)
    const to=target.add(offset)
    const length=from.distanceTo(to)
    if(length<.055&&Math.abs(turnToGoal)<.29)return null
    const total=Math.max(.39,.17+length/3.3),transfer=.11
    const next={...state,heading,feet:state.feet.slice(),yaw:state.yaw.slice(),next:other}
    next.feet[side]=to;next.yaw[side]=heading
    return {state,next,side,from,to,span:0,length,total,transfer,swing:total-transfer,
     arrival:true,work:swingWork(length,0,total-transfer,this.planner.config)}
   }
  }
  const trial=this.stopTrial
  if(trial?.turned&&this.motion.length()<.38)return null
  const rel=this.ball.clone().sub(state.feet[0].clone().lerp(state.feet[1],.5))
  const z=rel.dot(axis(state.heading)),x=rel.dot(axis(state.heading+Math.PI/2))
  if(!h&&this.task!=='walk'&&this.velocity.length()<.12&&this.motion.length()<.38&&z>.29&&z<.61&&Math.abs(x+.18)<.16)return null
  if(h){
   const side=state.next,other=1-side,from=state.feet[side],plant=state.feet[other]
   const span=clamp(h.end.clone().sub(plant).dot(h.dir),0,reachLimit(this.planner.config))
   if(span<.045&&Math.abs(from.clone().sub(plant).dot(h.dir))<.21)return null
   const to=plant.clone().addScaledVector(h.dir,span).addScaledVector(axis(state.heading+Math.PI/2),side?.21:-.21)
   const length=to.distanceTo(from),total=Math.max(.32,length/4.1),transfer=.09
   const next={...state,next:other,feet:state.feet.slice(),yaw:state.yaw.slice()}
   next.feet[side]=to;next.yaw[side]=state.heading
   return {state,next,side,from,to,span,length,total,transfer,swing:total-transfer,brake:true,
    work:swingWork(length,span,total-transfer,this.planner.config)}
  }
  return this.budgetStep(super.propose(state,continuing,look),state,continuing,look)
 }
 budgetStep(s,state,continuing,look){
  if(s&&!s.pivot&&!s.turn&&!s.brake&&s.span>.1){
   // Reserve part of the available power for forward motion before
   // committing the foot. Preview steps draw on the same finite reserve.
   const pool=this.reserve,c=this.planner.config
   if(!look&&continuing&&s.span>.3&&this.paceCommand==null){
    const dir=axis(state.heading)
    const lag=s.state.feet[1-s.side].clone().sub(this.center).dot(dir)
    const speed=this.motion.dot(dir)
    const advance=speed*s.total+Math.min(.12,.5*s.total*s.total*1.6)
    const span=lag>.43?clamp(advance-lag+.29,.22,s.span):s.span
    s.to.addScaledVector(dir,span-s.span)
    s.span=span;s.length=s.to.distanceTo(s.from);s.work=null
   }
   const budget=.78*pool.available(s.total+look)
   let work=s.work??swingWork(s.length,s.span,s.swing,c)
   for(let k=0;k<36&&(work.drive+c.braking*work.brake)/s.total>budget;k++){
    s.total+=1/120;s.swing=s.total-s.transfer
    work=swingWork(s.length,s.span,s.swing,c)
   }
   s.work=work
  }
  return s
 }
 pressure(step,t,startLoad){
  const {side,transfer,swing,state}=step
  const u=clamp(t/transfer,0,1),share=u*u*(3-2*u)
  const r=startLoad+(side-startLoad)*share
  const roll=clamp((t-transfer)/swing,0,1)
  const stride=clamp(step.span/.68,0,1)
  const p=state.feet[1].clone().lerp(state.feet[0],r)
  // During transfer the unloading foot is on its toes, the arriving
  // foot receives load on its heel. Roll the latter towards its toes.
  const toe=.15,heel=.005
  const z=(1-share)*toe+share*(heel+(toe-heel)*roll)
  return {r,p:p.addScaledVector(axis(state.heading),.038+stride*(z-.038))}
 }
 adjust(s,t,dt){
  const u=(t-s.transfer)/s.swing
  s.rateLimit=.72*clamp((.62-u)/.2,0,1)
  if(!s.rateLimit||s.arrival||s.pivot||s.closing||s.turn)return
  const f=axis(s.next.heading),l=axis(s.next.heading+Math.PI/2)
  const plant=s.state.feet[1-s.side],sign=s.side?1:-1
  s.nominal??=s.to.clone()
  const target=s.nominal.clone(),remaining=s.total-t
  const capture=this.center.clone().addScaledVector(this.motion,remaining+.22).sub(plant)
  const side=clamp(sign*capture.dot(l)+.10,.155,.31)
  target.addScaledVector(l,sign*side-target.clone().sub(plant).dot(l))
  const h=this.planner.halt
  const base=s.nominal.clone().sub(plant).dot(f)
  // Estimate where the hip can be at contact, including braking.
  // The destination itself is not a foot target during cruise.
  const predicted=this.center.clone().sub(plant).dot(f)+this.motion.dot(f)*remaining+
   .5*clamp(this.planner.acc.dot(f),-this.approachDecel,2.5)*remaining**2
  const requested=s.destination||this.paceCommand!=null?base:h?h.end.clone().sub(plant).dot(f):
   this.ball.clone().addScaledVector(this.velocity,remaining+.5*s.total).sub(plant).dot(f)-.46
  const advance=(this.task==='walk'||this.grasp)&&!h&&this.paceCommand==null?
   Math.min(requested,predicted+(s.destination?.39:.43)*this.L):requested
  target.addScaledVector(f,clamp(advance-base,-.115,Math.min(.115,reachLimit(this.planner.config)-base)))
  const change=target.sub(s.to).clampLength(0,s.rateLimit*dt)
  s.to.add(change);s.span+=change.dot(f);s.length=s.to.distanceTo(s.from)
  s.work=swingWork(s.length,Math.max(0,s.span),s.swing,this.planner.config)
 }
 integrate(desired,dt,s,t){
  const p=this.planner,c=p.config,m=c.mass,v=this.motion,before=v.clone(),f=axis(this.heading)
  const h=p.halt,limit=Math.min(c.force/m,9.81*c.mu),w=Math.sqrt(9.81/c.height)
  const {feet,yaw,angles}=this.contactFrame
  // Shift pressure towards excess capture momentum. Project each loaded
  // sole independently so a lifting foot cannot supply a fictitious moment.
  const error=v.clone().sub(desired)
  const shift=error.clone().multiplyScalar(1/w)
  const nominal=feet[1].clone().lerp(feet[0],this.r).setY(0)
  const offset=this.load.clone().sub(nominal).add(shift)
  const up=new Vector3(0,1,0)
  const points=feet.map((foot,i)=>{
   const shape=profile(i,angles[i])
   const local=offset.clone().applyAxisAngle(up,-yaw[i]);local.z-=shape.dz
   const edge=project(shape.patch,local).clone()
   const diff=local.sub(edge),d=diff.length()
   if(d)edge.addScaledVector(diff,.03*Math.tanh(d/.03)/d)
   edge.z+=shape.dz
   return edge.applyAxisAngle(up,yaw[i]).add(foot).setY(0)
  })
  this.load=points[1].clone().lerp(points[0],this.r)
  // Damped inverted pendulum with a moving capture reference. The second
  // term models active shear, not an extension of the pressure polygon.
  const a=this.center.clone().sub(this.load).multiplyScalar(.78*w*w).addScaledVector(error,-2*w)
  this.decision={margin:this.center.clone().addScaledVector(v,1/w).sub(this.load).dot(f)}
  a.clampLength(0,limit).sub(p.acc).clampLength(0,dt*65).add(p.acc).clampLength(0,limit)
  const swing=s?.work?(s.work.drive+c.braking*s.work.brake)/s.total:0
  const arm=Math.abs((this.arm.torque??0)*this.arm.w[0])+Math.abs((this.arm.sideTorque??0)*(this.arm.angular??0))
  const aux=swing+arm+(1-this.engage)*Math.abs((this.right.torque??0)*this.right.w[0]),available=this.reserve.available(dt)
  const k0=.5*m*v.lengthSq()
  v.addScaledVector(a,dt)
  const vmax=Math.sqrt(2*(k0+Math.max(0,available-aux)*dt)/m)
  v.clampLength(0,vmax)
  const work=.5*m*v.lengthSq()-k0
  p.balance.positive+=Math.max(0,work);p.balance.negative+=Math.max(0,-work)
  this.reserve.spend(aux+Math.max(0,work/dt),dt)
  a.copy(v).sub(before).multiplyScalar(1/dt)
  p.jerk=Math.max(p.jerk,p.acc.distanceTo(a)/dt);p.acc.copy(a)
  p.peakForce=Math.max(p.peakForce,a.length()*m)
  const ground=a.clone().multiplyScalar(m);ground.y=m*9.81
  this.dynamics.contacts=points.map((point,i)=>({point,force:ground.clone().multiplyScalar(i?1-this.r:this.r)}))
  this.dynamics.residual=this.load.clone().sub(this.center).setY(-c.height).cross(ground)
  if(h)h.time+=dt
  if(h&&v.length()<.15&&!s){
   this.stopTrial.brakeTime=h.time;this.stopTrial.brakeSteps=this.count-this.stopTrial.at
   p.halt=null
  }
 }
 update(dt){
  if(this.paceCommand!=null){
   this.velocity.copy(axis(this.heading)).multiplyScalar(this.paceCommand)
   this.ball.copy(this.center).addScaledVector(axis(this.heading),.46).setY(1.26)
   this.last.copy(this.ball)
  }
  // A click relocates the destination. It is not a moving object.
  if(this.task==='walk'&&this.ball.distanceTo(this.last)>.08){
   this.velocity.setScalar(0)
   this.last.copy(this.ball)
   this.stopTrial=null
  }
  this.grasp?.plan(this)
  if(this.touched&&this.touched.distanceTo(this.ball)>.09)this.touched=null
  super.update(dt)
  this.grasp?.resolve(this,dt)
  if(this.task==='touch'&&!this.touched&&this.engage>.95&&this.miss<.025)this.touched=this.ball.clone()
  if(this.active?.pivot)this.phase='转身找球'
 }
}
