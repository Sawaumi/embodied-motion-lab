import {Vector3} from 'three'
import {Body} from './whole.js'
import {GraspGoal} from './grasp.js'
import {choosePivot,swivelFoot} from './pivot.js'
import {GaitChoice,topSpeed,forceRate} from './gait.js'
import {sideBearing,turnError,turnStep,moveTurn,turnVelocity} from './turn.js'
import {swingWork} from './momentum.js'
import {profile} from './contact.js'
import {solePoint,balanceForce,capture,recoveryStep,canSettle} from './balance.js'
import {recoverLeg,releaseLeg} from './recovery.js'

const V=(...v)=>new Vector3(...v),up=V(0,1,0),g=9.81
const axis=a=>V(Math.sin(a),0,Math.cos(a))
const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a))
const clamp=(x,a,b)=>Math.min(b,Math.max(a,x))
const smooth=x=>{const u=clamp(x,0,1);return u*u*(3-2*u)}
const flat=v=>v.clone().setY(0)

// Replan at touchdown or on a new command. Track the changing support at 120 Hz.
export class Route extends Body{
 constructor(model,options={}){
  // The route experiment also allows short, high-power efforts.
  super(model,{burst:1250,capacity:4000,...options,task:'walk'})
  this.gaits=new GaitChoice(this.planner.config)
  this.urgency=options.urgency??42
  this.goal=this.center.clone()
  this.desired=V()
  this.objectOptions={objectMass:options.objectMass}
  this.setTask(options.task??'walk')
  this.feet=this.state.feet.map(p=>p.clone())
  this.yaw=[0,0];this.angles=[0,0];this.toes=[]
  this.running=0;this.flight=false;this.airTime=0
  this.extension=this.L+profile(0,0).h-model.b.RightUpLeg.y
  // Integrate only COM height. Pelvis clearance is a separate IK limit.
  this.vertical={y:this.extension+.038,v:0}
  this.normal=1
  this.shear=V()
  this.pressureOffset=V()
  this.next=0
  this.yawRate=0
  this.footVelocity=[V(),V()]
 }
 // A waypoint, object observation and a velocity command are separate.
 // Replacing a task does not replace the body or revoke a planted foot.
 setTask(kind){
  if(kind===this.task&&(kind==='walk'||this.grasp))return
  this.task=kind
  this.facing=this.turnSide=null
  this.stop=null
  this.reconsider=false
  this.paceCommand=this.paceLimit=null
  this.touched=null
  this.velocity.setScalar(0)
  this.last.copy(this.ball)
  this.goal.copy(this.center)
  if(kind==='walk'){
   if(this.grasp&&!this.grasp.held){
    // Hand control returns to the swing spring at its current position
    // and speed, even when an earlier walk has already used the spring.
    this.dynamics.handWeight=[this.engage,this.grasp.intentRate??0]
    this.grasp=null
   }
  }else{
   // A change of intent on the same arm preserves wrist orientation.
   if(this.grasp)this.grasp.release()
   else this.grasp=new GraspGoal(this,this.objectOptions)
  }
 }
 navigate(point,{pace}={}){
  this.setTask('walk')
  this.facing=this.turnSide=null
  this.paceLimit=pace
  this.reconsider=true
  this.paceCommand=null
  this.stop=this.brakeDistance=null
  this.goal.copy(point).setY(0)
 }
 approach(point,kind='grasp'){
  this.setTask(kind)
  if(this.grasp.held||this.touched)this.grasp.release()
  this.touched=null
  this.stop=this.brakeDistance=null
  this.paceCommand=null
  this.ball.copy(point)
 }
 walkAt(speed){
  this.setTask('walk')
  this.facing=this.turnSide=null
  this.stop=this.brakeDistance=null
  if(this.paceCommand==null){
   this.line=this.center.clone()
   this.reconsider=true
  }
  this.paceCommand=clamp(speed,.25,topSpeed)
 }
 beginStop({facing,side=false}={}){
  this.paceCommand=null
  this.setTask('walk')
  this.facing=side?sideBearing(this):facing
  this.turnSide=null
  this.reconsider=true
  this.brakeDistance=null
  this.stop={start:this.center.clone(),initial:this.speed,inPlace:this.facing!=null&&this.speed<.05}
  this.predictRest()
 }
 predictRest(){
  if(this.stop.inPlace){this.goal.copy(this.stop.start);return}
  // A stop specifies zero momentum. The landing planner gets a
  // continuously updated capture position, never a point to chase.
  const s=this.active,v=this.motion.length(),dir=this.motion.clone().normalize()
  const capacity=this.gaits.brakingCapacity()
  const ramp=Math.max(0,capacity+this.shear.dot(dir))/forceRate
  let lag=0
  if(s?.run){
   const remaining=s.total-this.elapsed
   lag=s.flight*(.5-Math.max(0,s.contact-this.elapsed)/s.contact)
   if(remaining<s.flight)lag=remaining-s.flight*.5
  }
  const tail=Math.min(v,capacity/9)
  const distance=this.gaits.stopDistance(v,true)+Math.max(0,.5*ramp+lag)*v+
   tail/9-tail**2/(2*Math.max(.01,capacity))
  this.goal.copy(this.center).addScaledVector(dir,distance)
 }
 // Trade effort per metre against a time price, including the remaining
 // cost of acceleration. Short destinations seldom repay a sprint.
 economical(distance){
  const budget=this.reserve.available(1)
  let best=Infinity,pace=0
  for(let i=0;i<=Math.round((topSpeed-.7)*10);i++){
   const v=.7+i*.1,q=this.gaits.decide(v,{reserve:this.reserve,remaining:distance})
   const launch=Math.max(0,v*v-this.speed*this.speed)/Math.max(.25,distance)
   const load=q.demandW/budget
   const cost=q.cost+this.urgency/v+1.35*launch+load**2+
    2.5*(1-this.reserve.left/this.reserve.capacity)*load
   // Cost of spending the remaining distance on braking and freeing
   // the hand. The same urgency may favour running in open space and
   // walking when a precise interception is due.
   const precision=this.task==='walk'||this.grasp?.held?0:
    62*((this.gaits.stopDistance(v)+.55*v)/(distance+this.L*.7))**2/
    (1+(distance/(6*this.L))**3)
   if(cost+precision<best){best=cost+precision;pace=v}
  }
  return pace
 }
 // The inverse braking envelope includes time to unwind the current impulse.
 demand(distance){
  if(this.stop)return 0
  if(this.paceCommand!=null)return Math.min(this.paceCommand,this.cruise??this.paceCommand)
  return Math.min(this.cruise??0,this.gaits.approachSpeed(distance),3*distance)
 }
 // A bent recovery leg raises the mass centre relative to the pelvis.
 // Short flight gives less time to recover, so land nearer the hip.
 lead(q,contact,speed){
  if(q.run){
   // The first brake contact can begin with the chest still pitched
   // forward. Increase the landing lever only as the hips come under it.
   const upright=1-smooth((this.dynamics.chest?.[0]??0)/.32)
   return this.L*.174+.32*(speed*contact-.66*this.L)+(.045+.07*upright)*(q.resistance??0)
  }
  return clamp(speed*contact*.47,0,.39)-.035
 }
 planStep(){
  const d=this.goal.clone().sub(this.center),distance=d.length()
  const continuous=this.paceCommand!=null
  const speed=this.motion.length(),prior=this.previous
  if(!continuous&&!prior&&!this.stop&&distance<.09&&speed>.04){
   this.balance=capture(this)
   const recovery=recoveryStep(this,this.balance)
   if(recovery){
    this.active=recovery
    this.elapsed=0
    return recovery
   }
  }
  const facing=this.task!=='walk'&&this.grasp?.direction
  const requested=turnError(this)
  const finish=facing?wrap(Math.atan2(facing.x,facing.z)-this.heading):this.facing!=null?requested:0
  const align=facing&&distance<.6
  const adjust=align&&speed<.72&&d.dot(axis(this.heading))<.80*distance
  const halt=this.stop||this.brakeDistance!=null
  const closing=halt&&!prior?.flight&&distance<.16&&speed<.85&&Math.abs(finish)<.53
  const near=closing||!continuous&&distance<.09&&speed<.32&&Math.abs(finish)<.25
  const free=this.task==='walk'&&!this.grasp?.held
  const turn=free?requested:continuous||this.stop?0:align?finish:distance<.32?0:wrap(Math.atan2(d.x,d.z)-this.heading)
  // Large changes of bearing need a braking step before turning. Keep
  // support aligned with momentum as long as lateral force is scarce.
  const alignment=Math.max(0,Math.cos(turn))
  const yawRoom=.67/(1+(speed/1.55)**2)/(1+(1-alignment)**3*(speed/1.55)**4)
  const heading=this.heading+clamp(turn,-yawRoom,yawRoom)
  const f=axis(heading),side=this.next,plant=1-side
  const from=flat(this.feet[side])
  const rest=this.goal.clone().addScaledVector(f,-.038).addScaledVector(axis(heading+Math.PI/2),side?.095:-.095)
  if(closing&&!this.stop?.inPlace){
   const lead=this.feet[plant].clone().sub(rest).dot(f)
   rest.addScaledVector(f,-.83*clamp(lead,-.15,.21))
  }
  if(near&&!prior?.flight){
   if(halt&&Math.abs(finish)<.075&&canSettle(this))return null
   if(!halt&&from.distanceTo(rest)<.115&&this.feet[plant].distanceTo(this.center)<.22)return null
  }
  const wish=this.stop?0:continuous?this.paceCommand:Math.min(this.paceLimit??Infinity,this.economical(distance))
  this.cruise=this.gaits.affordable(wish,this.reserve)
  if(free&&turn){
   const choice=turnStep(this,turn)
   if(choice){
    this.active=choice
    this.elapsed=0
    return choice
   }
  }
  if(!free&&turn&&!prior?.flight){
   const state={feet:this.feet.map(flat),yaw:this.yaw.slice(),heading:this.heading,next:side}
   const swivel=choosePivot(state,this,turn,this.goal,prior?side:turn>0?1:0)
   if(swivel){
    const j=swivel.side,c=this.planner.config
    const watts=(swivel.work.drive+c.braking*swivel.work.brake)/swivel.total
    this.active={...swivel,turn,run:false,contact:swivel.total,flight:0,watts,
     heading:this.heading,startLoad:this.r,angle:this.angles[j],yaw:this.yaw[j],plantAngle:this.angles[1-j]}
    this.elapsed=0
    return this.active
   }
  }
  const demand=this.demand(distance)*alignment**2
  const v=Math.max(0,this.motion.dot(f))
  const acc=clamp((demand-v)*4,-this.gaits.brakingCapacity(),Math.min(3.1,.75*this.reserve.available(.35)/(this.planner.config.mass*Math.max(v,1))))
  // In a run only the stance can brake the body. Forecast the speed
  // at mid-stance rather than after the next flight.
  const horizon=prior?.run&&acc<0 ? .5*prior.contact : .24
  const q=this.gaits.decide(clamp(v+horizon*acc,.35,topSpeed),{previous:prior,reserve:this.reserve,remaining:continuous?Infinity:distance,turn:heading-this.heading})
  // Reducing horizontal momentum also reduces the useful return from
  // a long flight. Spend that fraction on a shorter hop and a landing
  // farther ahead of the pelvis. Quantize only contact events to ticks.
  if(q.run){
   q.resistance=clamp(-acc/Math.max(.1,this.gaits.brakingCapacity()),0,1)
   const flight=Math.max(2,Math.round(120*q.flight*(1-.34*q.resistance)))/120
   q.period=q.contact+flight
   q.flight=flight
  }
  const launch=!prior
  const pivot=Math.abs(turn)>1
  const gather=clamp(.20+from.distanceTo(rest)/3.1,.27,.47)
  let total=near?(closing?Math.ceil(gather*120)/120:.36):Math.min(q.period,pivot?.425:launch&&demand>1?65/120:.82)
  // At a run-to-walk exchange the incoming foot was placed for a short
  // contact. Budget the following stance from its actual reach before
  // allowing the longer walking period.
  if(!q.run&&prior?.run){
   const room=this.feet[plant].clone().sub(this.center).dot(f)+.49
   const exit=Math.max(.1,v+.7*acc*total)
   const time=2*room/Math.max(.2,v+exit)
   total=Math.min(total,Math.max(.24,Math.floor(time*120)/120))
  }
  // Predict the reach of the loaded leg at release, allowing for
  // forefoot roll and the forward shift of the pelvis under braking.
  // Two legs of different lengths or two different landings need not
  // spend the same time on the floor even at equal forward speeds.
  if(q.run&&prior?.run){
   const lead=this.feet[plant].clone().sub(this.center).dot(f)
   const hipZ=.005-.16*(this.dynamics.chest[0]+.023*acc)
   const hipY=this.extension+this.model.b.RightUpLeg.y-.016-.005*v-.039*q.resistance
   const reachable=this.L-.009
   let ticks=Math.round(q.contact*120)
   while(ticks>1){
    const t=ticks/120
    const lag=v*t+.5*acc*t*t-lead
    const foot=profile(plant,clamp((lag/this.L-.15)*2.1,0,.86+.18*this.running))
    if(lag<=0||Math.hypot(hipZ+lag-foot.dz,hipY-foot.h)<reachable)break
    ticks--
   }
   total=ticks/120+q.flight
  }
  const flight=q.flight,contact=total-flight
  const lag=this.center.clone().sub(from).dot(f)
  const release=Math.max(.035,(.52-lag)/Math.max(.2,v))
  const transfer=prior?.flight?0:Math.min(total*.35,release,launch?Math.max(.14,q.overlap):q.overlap)
  const swing=total-transfer
  const footLead=this.lead(q,contact,v+acc*total)
  const width=q.run?.065:.095
  const to=this.center.clone().addScaledVector(this.motion,total)
   .addScaledVector(f,.5*acc*total**2+footLead)
   .addScaledVector(axis(heading+Math.PI/2),side?width:-width)
  if(!continuous&&Math.abs(turn)<.6&&distance>v*v/7-.04){
   const over=to.clone().sub(rest).dot(f)
   if(over>0)to.addScaledVector(f,-over)
   if(near||distance<.24)to.copy(rest)
  }
  if(adjust)to.copy(rest).sub(this.center).clampLength(0,.42).add(this.center)
  const lateral=axis(heading+Math.PI/2),sign=side?1:-1
  const clearance=to.clone().sub(this.feet[plant]).dot(lateral)*sign
  if(clearance<.12&&!near&&!q.run)to.addScaledVector(lateral,sign*(.12-clearance))
  const span=to.clone().sub(this.feet[plant]).dot(f)
  const work=swingWork(from.distanceTo(to),Math.max(0,span),swing+(prior?.flight??0),this.planner.config)
  const s={...q,total,contact,transfer,swing,from,to,side,span,heading:this.heading,
   next:{heading,feet:this.feet.map((p,j)=>j===side?to:flat(p))},work,launch,near,adjust,turn,angle:this.angles[side],
   yaw:this.yaw[side],plantAngle:this.angles[plant],startLoad:this.r}
  if(prior?.steering){
   // Carry the remaining angular momentum into the first ordinary
   // step. When only a few degrees remain, finish turning early
   // instead of stopping at touchdown and starting over.
   s.enterRate=this.yawRate
   const coast=(heading-this.heading)/s.enterRate
   s.turnTime=coast>0?Math.min(total,Math.max(.12,3*coast)):total
  }
  if(prior?.recovery){
   s.free=prior.recovery
   s.progress=prior.flight/s.free.duration
  }else if(s.run){
   s.free=releaseLeg(this,side,f,total)
   s.progress=0
  }
  this.active=s
  this.elapsed=0
  return s
 }
 // Constrain pressure to the measured sole. In flight neither foot may
 // supply shear, braking or an upward force.
 drive(s,t,dt){
  const p=this.planner,c=p.config,m=c.mass,v=this.motion
  const d=this.goal.clone().sub(this.center),distance=d.length()
  const f=axis(this.heading),l=axis(this.heading+Math.PI/2)
  const dest=this.paceCommand!=null?f.clone():d.clone().normalize()
  const steer=this.paceCommand!=null||distance<.28?1:Math.max(0,dest.dot(f))
  const course=distance<.34?dest:f.clone().lerp(dest,.35/(1+(v.length()/1.5)**4)).normalize()
  const aim=s?.steering?turnVelocity(this,this.center,this.heading,v,s.steering.limit):course.multiplyScalar(this.demand(distance)*steer**2)
  if(this.task!=='walk'&&distance<.6){
   // Inside the work space, permit a short sideways or backward step
   // while still facing the object. Do not turn away to chase the feet.
   const correct=smooth((.6-distance)/.21)*smooth((1.25-v.length())/.6)
   aim.lerp(d.clone().multiplyScalar(3).clampLength(0,.67),correct)
  }
  if(this.stop?.inPlace){
   // Load the current forefoot, then return toward the centre of the
   // two soles. The COM moves by applying shear just like a walking step.
   const origin=this.stop.start
   aim.copy(origin)
   if(s?.steering)aim.add(s.anchor.clone().sub(origin).multiplyScalar(.36).clampLength(0,.057))
   aim.sub(this.center).multiplyScalar(4.5)
  }
  if(s?.pivot&&!s.steering)aim.copy(s.to).sub(this.center).multiplyScalar(.85).clampLength(0,.24)
  if(s){
   const plant=this.feet[1-s.side]
   const room=plant.clone().sub(this.center).dot(f)+.54+.10*this.running
   const grounded=s.contact-t
   if(grounded>.06){
    // Do not accelerate beyond the remaining reach of the planted leg.
    const attainable=2*room/grounded-v.dot(f)
    aim.addScaledVector(f,Math.min(0,Math.max(0,attainable)-aim.dot(f)))
   }
  }
  if(!s&&!this.stop&&this.paceCommand==null)aim.copy(d).multiplyScalar(3).clampLength(0,.2)
  this.desired.copy(aim)
  const before=v.clone(),a=p.acc
  const support=this.normal
  // As a point goal takes over from speed tracking, approach critical
  // damping for the local 3 / s position feedback and settle in place.
  const settle=this.paceCommand==null?smooth(1-distance/.52):0
  const desired=aim.clone().sub(v).multiplyScalar(this.stop?9:5.6+6.4*settle)
  if(s&&!s.near&&!this.stop){
   const sway=(this.r-.5)*-2*(this.paceCommand!=null?1:smooth(distance/.65))
   const drift=this.paceCommand!=null?this.center.clone().sub(this.line).dot(l):0
   const sideForce=clamp(sway*(s.run?.39:.82)-drift*24,-1.6,1.6)
   desired.addScaledVector(l,sideForce)
  }
  const feedback=s?.run?0:smooth(1-Math.max(v.length(),aim.length())/1.1)
  if(feedback)desired.add(balanceForce(this,aim,feedback))
  else this.pressureOffset.setScalar(0)
  // Control the shear per unit of body weight. Muscle activation can
  // build during flight, but only a loaded foot can transmit the impulse.
  const decelerating=this.stop||desired.dot(v)<0
  const capacity=decelerating?this.gaits.brakingCapacity():3.15
  const wish=desired.clampLength(0,capacity)
  this.shear.add(wish.sub(this.shear).clampLength(0,dt*forceRate))
  const force=decelerating?this.gaits.brakingCapacity(support):Math.min(c.force/m,c.mu*g*support)
  a.copy(this.shear).multiplyScalar(support).clampLength(0,force)
  // The torso responds to the sustained braking impulse, not the
  // transient peak normal force under a single foot.
  const brakingAxis=this.stop&&this.facing!=null?v.clone().normalize():f
  const resistance=clamp(-this.shear.dot(brakingAxis)/Math.max(.01,this.gaits.brakingCapacity()),0,1)
  this.braking=this.dynamics.spring('resistance',resistance,23,1,dt)
  const arms=[this.arm,this.right].reduce((w,r)=>{
   const power=(r.torque??0)*r.w[0]+(r.sideTorque??0)*(r.angular??0)
   return w+Math.max(power,-c.braking*power)
  },0)
  // The reserve supplies average limb power over a contact. Otherwise
  // each reversal would incur a recharge penalty even at steady speed.
  this.armWatts=(this.armWatts??0)+(arms-(this.armWatts??0))*(1-Math.exp(-dt/.28))
  const aux=(s?.watts??0)+this.armWatts
  const available=this.reserve.available(dt)
  const power=Math.max(0,available-aux)
  v.addScaledVector(a,dt).clampLength(0,Math.sqrt(before.lengthSq()+2*power*dt/m))
  a.copy(v).sub(before).multiplyScalar(1/dt)
  const work=.5*m*(v.lengthSq()-before.lengthSq())
  this.reserve.spend(aux+Math.max(0,work/dt),dt)
  p.balance.positive+=Math.max(0,work);p.balance.negative+=Math.max(0,-work)
  this.center.addScaledVector(before,dt*.5).addScaledVector(v,dt*.5)
  this.speed=v.length()
 }
 // Preview the hip-to-ankle chord at touchdown in the landing frame.
 // A sidestep or a backstep can exhaust the same reach as a long stride.
 landingDrop(s,horizon){
  if(!s||!this.pose||horizon>=.30)return 0
  const j=s.side,hip=this.pose.t.origins[j+1]
  const next=profile(j,this.strike(s,this.speed))
  const ankle=s.to.clone().sub(this.center).addScaledVector(this.motion,-horizon)
   .applyAxisAngle(up,-s.next.heading)
  const horizontal=(ankle.x-hip.x)**2+(ankle.z+next.dz-hip.z)**2
  const length=this.L-.008
  const ceiling=next.h+Math.sqrt(Math.max(.01,length**2-horizontal))-(hip.y-this.pose.q[1])
  return smooth((.30-horizon)/.22)*Math.max(0,this.extension+.004-ceiling)
 }
 // Integrate a broad, symmetric impulse with zero force at both ends.
 // Between contacts use the ballistic solution, including on the way down.
 bounce(s,t,dt){
  const h=this.vertical
  this.flight=!!s&&t>s.contact+1e-7&&t<s.total-1e-7
  if(!s?.run){
   this.normal=1
   const split=this.feet[0].clone().sub(this.feet[1]).dot(axis(this.heading))
   // Begin yielding before the heel arrives. A free ankle can retract,
   // so its present reach alone must never pull the pelvis down.
   const horizon=s?Math.max(0,s.total-t):0
   const f=axis(this.heading)
   const lead=s?s.to.clone().sub(this.center).dot(f)-this.motion.dot(f)*horizon:0
   const reach=Math.max(0,lead+.16*(this.dynamics.chest?.[0]??0))
   const landing=smooth(1-horizon/.26)*reach**2/(2*this.L)
   const rotation=s?.steering?.change??0
   const yieldHeight=.021*Math.min(1,Math.abs(rotation))+.014*clamp(Math.abs(this.yawRate??0)/4,0,1)
   const preferred=Math.max(landing,.040*(split/this.L)**2)+.043*(this.braking??0)+yieldHeight+(this.reachDrop??0)
   const height=this.extension+.004-Math.max(preferred,this.landingDrop(s,horizon))
   const offset=this.pose?this.pose.com.y-this.pose.q[1]:.038
   const a=clamp(480*(height+offset-h.y)-36*h.v,-g,2*g)
   h.y+=dt*(h.v+dt*a*.5)
   h.v+=dt*a
   return
  }
  const duration=s.contact
  if(!s.impulse){
   const pitch=(this.dynamics.chest?.[0]??0)+.023*Math.max(0,this.shear.dot(axis(this.heading)))
   const crouch=.041*Math.max(this.braking??0,.58*s.resistance)
   const landing=this.extension+.009*this.L-crouch-.014*smooth((pitch-.25)/.13)
   // With a large upward velocity on entry a symmetric flight can put
   // the next foot beyond reach. Solve for a feasible takeoff speed as
   // well as the distribution of the impulse within the contact.
   let takeoff=g*s.flight/2
   for(let i=0;i<4;i++){
    const delta=takeoff-h.v+g*duration
    const residual=landing-h.y-(h.v+takeoff)*duration/2-(takeoff-g*s.flight/2)*s.flight
    const bound=.46*delta/duration
    const bias=clamp(residual*Math.PI/duration**2,-bound,bound)
    s.impulse={delta,bias}
    takeoff+=(residual-bias*duration**2/Math.PI)/(.5*duration+s.flight)
   }
  }
  const {delta,bias}=s.impulse
  const start=Math.PI*Math.min(1,(t-dt)/duration),end=Math.PI*Math.min(1,t/duration)
  // Integral of 9/8 * (1 - (2u - 1)^8). A broad contact distributes
  // load over stance, so the knee does not collapse before rebound.
  const impulse=t=>{const u=t/Math.PI;return (18*u-(2*u-1)**9-1)/16}
  const ground=Math.max(0,(delta*(impulse(end)-impulse(start))+
   bias*duration/Math.PI*(Math.cos(2*start)-Math.cos(2*end)))/dt)
  this.normal=ground/g
  const dv=(ground-g)*dt
  h.y+=(h.v+.5*dv)*dt
  h.v+=dv
  if(this.flight)this.airTime+=dt
 }
 moveFeet(s,t,dt){
  if(s.steering)return moveTurn(this,s,t)
  const j=s.side,k=1-j,heading=s.next.heading
  const f=axis(heading),l=axis(heading+Math.PI/2)
  const u=clamp((t-s.transfer)/s.swing,0,1)
  const w=smooth(u)
  const v=clamp(t/(s.turnTime??s.total),0,1)
  this.heading=s.heading+wrap(heading-s.heading)*smooth(v)+(s.enterRate??0)*t*(1-v)**2
  const handoff=s.transfer?smooth(t/s.transfer):1
  this.r=s.startLoad+(j-s.startLoad)*handoff
  const speed=Math.max(0,this.motion.dot(f)),L=this.L
  const remaining=s.total-t
  // Correct the landing early using measured momentum. The lock closes
  // as the airborne foot loses time to change direction.
  if(!s.near&&!s.pivot&&!s.adjust&&u<.92){
   const support=Math.max(0,s.contact-t)
   const acc=clamp(this.planner.acc.dot(f),-2.8,2.6)*Math.min(1,support/Math.max(.001,remaining))
   const ahead=this.lead(s,s.contact,speed+acc*remaining)
   const predicted=this.center.clone().addScaledVector(this.motion,remaining)
    .addScaledVector(f,.5*acc*remaining**2+ahead)
   if(this.paceCommand==null){
    const excess=predicted.clone().sub(this.goal).dot(f)+.038
    const available=this.goal.clone().sub(this.center).dot(f)
    if(excess>0&&available>speed*speed/7-.04&&Math.abs(s.turn)<.7)predicted.addScaledVector(f,-excess)
   }
   // When a stop interrupts a walk, catch the remaining momentum with
   // a modest forward lever. Leave the heel already descending alone.
   const arrest=this.stop&&s.brakingStep&&!s.run
   if(arrest){
    const ahead=clamp(this.stop.initial*.043,0,.095)
    const duration=Math.min(speed/this.gaits.brakingCapacity(),remaining)
    const reach=speed*duration-.5*this.gaits.brakingCapacity()*duration**2+.31*L
    const capture=this.goal.clone().sub(this.center).dot(f)+ahead
    predicted.copy(this.center).addScaledVector(f,Math.min(capture,reach))
    predicted.addScaledVector(l,this.goal.clone().sub(this.center).dot(l))
   }
   const offset=predicted.sub(s.to)
   const width=s.run?.065:.095
   const change=f.clone().multiplyScalar(offset.dot(f))
    .addScaledVector(l,offset.dot(l)+(j?width:-width))
   const sign=j?1:-1
   const space=s.to.clone().add(change).sub(this.feet[k]).dot(l)*sign
   if(space<.12&&!s.run)change.addScaledVector(l,(.12-space)*sign)
   const correctionRate=arrest?1.65+speed*.64:.95+speed*.36
   s.to.add(change.clampLength(0,correctionRate*dt*smooth((.92-u)/.30)))
  }
  const strike=this.strike(s,speed)
  this.toes=[]
  this.yaw[j]=s.yaw+wrap(heading-s.yaw)*w
  if(s.free){
   const phase=s.progress+(1-s.progress)*u
   recoverLeg(this,s.free,j,phase,this.lead(s,s.contact,speed),speed,s.to,strike)
  }else this.walkSwing(s,j,f,u,w,handoff,strike)
  const plant=this.feet[k],push=clamp(this.center.clone().sub(plant).dot(f)/L,0,.78)
  const roll=clamp((push-.15)*2.1,0,.86+.18*this.running)
  // Allow the knee to extend under load before rolling up onto the
  // forefoot. Preserve ankle angular momentum as the toe leaves the floor.
  const previous=this.angles[k]
  const progress=Math.min(1,t/s.contact)
  this.angles[k]=s.plantAngle*(1-smooth(t/.105))+roll*(s.run?progress**1.65:smooth(progress))
  if(s.pivot)swivelFoot(s,u,this.feet,this.yaw,this.angles)
  if(s.flight&&t>=s.contact-1e-7){
   if(!s.recovery)s.recovery=releaseLeg(this,k,f,s.flight+s.total,(this.angles[k]-previous)/dt)
   const phase=Math.max(0,t-s.contact)/s.recovery.duration
   if(phase>0)recoverLeg(this,s.recovery,k,phase,this.lead(s,s.contact,speed),speed,null,strike)
  }
  s.span=s.to.clone().sub(s.recovery?.from??plant).dot(f)
 }
 strike(s,speed){
  return s.run?clamp(.06*(speed-4.9)-.18*s.resistance,-.20,.10):-clamp(Math.max(0,s.span)*.32,0,.25)
 }
 walkSwing(s,j,f,u,w,handoff,angle){
  const lag=this.center.clone().sub(s.from).dot(f)
  if(u===0||s.rise==null)s.rise=clamp(Math.max(s.angle,lag*1.93),0,1.06)
  const rise=s.rise
  const takeoff=s.angle+(rise-s.angle)*handoff
  this.angles[j]=takeoff*(1-smooth(u/.78))+angle*smooth((u-.55)/.42)
  const travel=s.to.distanceTo(s.from)
  const lift=clamp(travel*.045,.024,.075)
  const arc=x=>16*x*x*(1-x)*(1-x)
  const early=2.1*u*u*(1-u)**4
  const foot=this.feet[j].copy(s.from).lerp(s.to,w+early)
  foot.y=lift*arc(u)*(1.42-.97*u)
  // On the way out of a tight turn the two ankle paths may cross even
  // if both endpoints are well apart. Make room beside the loaded sole
  // while the feet pass, with no correction at lift-off or touchdown.
  const sign=j?1:-1,k=1-j
  const a=sign*Math.sin(this.yaw[j]-this.heading),b=sign*Math.sin(this.yaw[k]-this.heading)
  const gap=foot.clone().sub(this.feet[k])
  const side=axis(this.heading+Math.PI/2)
  const width=sign*gap.dot(side)+.065*(a-b)-.09*(Math.abs(a)+Math.abs(b))
  const overlap=smooth((.43-Math.abs(gap.dot(axis(this.heading))))/.23)
  foot.addScaledVector(side,sign*overlap*clamp(.119-width,0,.16*arc(u)))
 }
 update(dt){
  this.time+=dt
  if(this.stop)this.predictRest()
  if(this.grasp&&this.task!=='walk'){
   const displacement=flat(this.ball).sub(flat(this.last))
   if(!this.grasp.held){
    const measured=displacement.divideScalar(dt).clampLength(0,3)
    this.velocity.lerp(measured,1-Math.exp(-dt*13))
   }
   if(!this.touched)this.grasp.plan(this)
   this.goal.copy(this.grasp.destination(this,0))
  }
  if(this.active&&this.elapsed>=this.active.total-1e-7){
   this.previous=this.active
   this.next=1-this.active.side
   this.count++
   this.active=null
  }
  if(this.reconsider&&this.active){
   const error=turnError(this)
   if(error||this.active.steering)turnStep(this,error,this.active)
   this.active.brakingStep=!!this.stop
  }
  this.reconsider=false
  if(!this.active){
   this.planStep()
   if(!this.active)this.previous=null
  }
  const s=this.active
  this.running=this.dynamics.spring('running',s?.run?1:0,13,1,dt)
  if(s)this.elapsed=Math.min(s.total,this.elapsed+dt)
  const t=this.elapsed
  this.bounce(s,t,dt)
  this.drive(s,t,dt)
  if(this.stop&&!s&&this.speed<.01&&(!this.stop.inPlace||this.goal.distanceTo(this.center)<.01)){
   // Later disturbances are balance tasks about the new resting point.
   this.brakeDistance=this.center.distanceTo(this.stop.start)
   this.stop=null
   this.goal.copy(this.center)
  }
  const heading=this.heading
  for(const j of [0,1])this.footVelocity[j].copy(this.feet[j])
  if(s)this.moveFeet(s,t,dt)
  else{
   this.r+=(.5-this.r)*(1-Math.exp(-dt*10))
   this.toes=[]
   this.angles=this.angles.map(a=>a*Math.exp(-dt*18))
  }
  for(const j of [0,1]){
   const v=this.footVelocity[j]
   v.subVectors(this.feet[j],v).multiplyScalar(1/dt)
  }
  this.yawRate=(this.heading-heading)/dt
  this.lookAhead=turnError(this)
  this.contacts()
  this.phase=!s?'双脚站稳':s.catchStep?'补步恢复':s.pivot?'前掌转向':this.flight?'腾空':s.run&&t>=s.total-1e-7?'着地':t<s.transfer?'双脚承重':s.side?'右脚支撑':'左脚支撑'
  this.last.copy(this.ball)
  this.pose=this.solve(dt)
  this.pose.relax=this.running*(1-this.engage)
  this.grasp?.resolve(this,dt)
  if(!this.flight){
   // Correct both states when the loaded leg limits the predicted
   // height. Do not inject this positional correction in free flight.
   const h=this.vertical
   const correction=this.pose.com.y-h.y
   h.v+=clamp(correction/dt,-g*dt,g*dt)
   h.y=this.pose.com.y
  }
 }
 contacts(){
  const weights=[this.r,1-this.r]
  const ground=this.planner.acc.clone().setY(g*this.normal).multiplyScalar(this.planner.config.mass)
  const request=this.center.clone().add(this.pressureOffset)
  this.dynamics.contacts=weights.map((share,j)=>({
   point:solePoint(this,j,request),force:ground.clone().multiplyScalar(share)
  }))
  this.load=this.dynamics.contacts[1].point.clone().lerp(this.dynamics.contacts[0].point,this.r)
 }
}
