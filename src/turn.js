import {Vector3} from 'three'
import {forefoot,swivelFoot} from './pivot.js'
import {forceRate} from './gait.js'
import {profile} from './contact.js'
import {swingWork} from './momentum.js'

// Centre of Xbot's loaded forefoot patch during a rolling brake.
// Rest turns and reach pivots keep their original support geometry.
const radius=.124
const toeCenter=(p,a)=>forefoot(p,a,radius)
const up=new Vector3(0,1,0)
const axis=a=>new Vector3(Math.sin(a),0,Math.cos(a))
const lateral=a=>axis(a+Math.PI/2)
const clamp=(x,a,b)=>Math.min(b,Math.max(a,x))
const smooth=x=>{const u=clamp(x,0,1);return u*u*(3-2*u)}
const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a))
const flat=p=>p.clone().setY(0)
const heelRoll=(body,center,plant,yaw)=>{
 const trailing=center.clone().sub(plant).dot(axis(yaw))
 return clamp(2.2*(trailing/body.L-.19),0,.74)
}

// If either shoulder may lead, prefer the side on which the nearest
// braking foot can open the stance. Retain any turn already in progress.
export function sideBearing(body){
 const s=body.active
 const keep=Math.abs(body.yawRate??0)>.8
 const ahead=body.speed>.25?Math.atan2(body.motion.x,body.motion.z):body.heading
 const next=s&&(s.run||s.total-body.elapsed<.15)
 const swing=next?1-s.side:s?.side??body.next
 const support=next?s.to:body.feet[1-swing]
 const aheadOfCenter=toeCenter(support,body.yaw[1-swing]).sub(drift(body,.36)).dot(axis(ahead))
 const side=(swing?1:-1)*(aheadOfCenter>=0?1:-1)
 return ahead+(keep?Math.sign(body.yawRate):side)*Math.PI/2
}

// At a reversal the sign of atan2 is ambiguous. A few mm of lateral
// sway must not switch the intended shoulder while the foot unloads.
export function turnError(body){
 if(body.task!=='walk'||body.grasp?.held||body.paceCommand!=null)return 0
 const d=body.goal.clone().sub(body.center)
 if(body.facing==null&&(body.stop||d.length()<.32))return 0
 const a=wrap((body.facing??Math.atan2(d.x,d.z))-body.heading)
 if(Math.abs(a)>Math.PI-.10){
  if(!body.turnSide){
   const s=body.active
   // Commit to the foot which will actually take the turn. A swing
   // committed to its landing still has to accept the brake impulse.
   const committed=s&&!s.steering&&(s.run||s.total-body.elapsed<.095||
    drift(body,.34).distanceTo(body.feet[1-s.side])>.48)
   const j=committed?1-s.side:s?.side??body.next
   const base=committed?s.to:body.feet[1-j]
   const lever=toeCenter(base,body.yaw[1-j]).sub(drift(body,.34)).dot(axis(body.heading))
   body.turnSide=(j?1:-1)*(lever<0?-1:1)
  }
  return Math.sign(a)===body.turnSide?a:a+2*Math.PI*body.turnSide
 }
 if(Math.abs(a)>.1)body.turnSide=Math.sign(a)
 return a
}

// Predict the horizontal travel before touchdown under braking. The
// muscle ramp delays the first effective ground impulse.
export function drift(body,t=Infinity){
 const v=body.speed
 if(v<.001)return flat(body.center)
 const a=body.gaits.brakingCapacity()
 const delay=.5*Math.max(0,a+body.shear.dot(body.motion)/v)/forceRate
 const brake=clamp(t-delay,0,v/Math.max(.01,a))
 const time=Math.min(t,delay)+brake*(1-.5*brake*a/v)
 return body.center.clone().addScaledVector(body.motion,time)
}

// Use the same steering objective during prediction and execution.
// The faster the turn, the smaller the speed compatible with a bent
// support leg and the available lateral ground force.
export function turnVelocity(body,center,heading,velocity,limit){
 if(body.paceCommand!=null)return axis(heading).multiplyScalar(Math.min(limit,body.demand(0)))
 const d=body.goal.clone().sub(center),distance=d.length()
 const f=axis(heading),dest=d.normalize(),align=Math.max(0,dest.dot(f))
 const pace=Math.min(limit,body.demand(distance))
 return f.lerp(dest,.35/(1+(velocity.length()/1.5)**4)).normalize().multiplyScalar(pace*align**2)
}

function rotation(s,t,span,transfer){
 const {change,initial,rate}=s
 const delay=initial?0:.52*transfer
 const q=clamp((t-delay)/(span-delay),0,1)
 return smooth(q)*change+(span-delay)*q*(1-q)*((1-q)*initial-q*rate)
}

// The derivative of the heading curve is quadratic. Its peak is at
// an endpoint or the zero of the angular acceleration. Budget both
// building and shedding this angular momentum across foot exchanges.
function rotationalWork(s,span,transfer,inertia){
 const t=span-(s.initial?0:.52*transfer)
 const a=s.initial,b=6*s.change/t-4*a-2*s.rate,c=s.rate-a-b
 const u=c===0?0:clamp(-b/(2*c),0,1)
 const peak=Math.max(Math.abs(a),Math.abs(s.rate),Math.abs(a+b*u+c*u*u))
 const acceleration=Math.max(Math.abs(b),Math.abs(b+2*c))/t
 const reversing=a*s.rate<0
 const drive=inertia*.5*(peak*peak-(reversing?0:a*a))
 const brake=drive+inertia*.5*(a*a-s.rate*s.rate)
 return {drive,brake,peak,acceleration}
}

// Roll the active shear forward over the proposed support, including
// acceleration into the new direction. Pure stopping distance alone
// underestimates the travel in a shallow bend.
function forecast(body,steering,span,transfer){
 const center=body.center.clone(),v=body.motion.clone(),force=body.shear.clone()
 const capacity=body.gaits.brakingCapacity()
 const n=Math.ceil(span*30),dt=span/n
 for(let i=0;i<n;i++){
  const heading=body.heading+rotation(steering,i*dt,span,transfer)
  const change=turnVelocity(body,center,heading,v,steering.limit).sub(v)
  const friction=body.stop||change.dot(v)<0?capacity:3.15
  const request=change.multiplyScalar(body.stop?9:5.6).clampLength(0,friction)
  force.add(request.sub(force).clampLength(0,forceRate*dt))
  center.addScaledVector(v,dt).addScaledVector(force,.5*dt*dt)
  v.addScaledVector(force,dt)
 }
 return {center,v}
}

// Sample the reachable change of bearing for this support only. Score
// travel time saved against the cost of loading a twisted or extended
// leg. A planted forefoot stays put even when its heel swings around.
export function turnStep(body,delta,ongoing=null){
 const size=Math.abs(delta),speed=body.speed
 const active=ongoing?.steering
 if(ongoing?.run||body.flight||(!active&&(size<.42||ongoing?.pivot)))return
 // Reject small waypoint motion, but allow a cancelled turn or a new
 // destination to redirect the same swing around the same support.
 if(active&&active.stop===!!body.stop&&Math.abs(wrap(body.heading+delta-active.target))<.42)return
 // A runner can only change support mode at touchdown. The free leg
 // may already be high in recovery, so double support is unavailable.
 const landing=!ongoing&&body.previous?.flight
 if(landing&&body.gaits.decide(Math.max(.35,speed-.5*body.previous.contact*body.gaits.brakingCapacity()),
  {previous:body.previous,reserve:body.reserve,remaining:body.goal.distanceTo(body.center),turn:delta}).run)return
 const cfg=body.planner.config,old=body.heading
 const j=ongoing?.side??(body.previous?body.next:Number(delta>0)),k=1-j,sign=j?1:-1
 const start=ongoing?body.elapsed:0
 const timeLeft=ongoing?ongoing.total-start:Infinity
 if(timeLeft<(active?.16:.095))return
 const from=body.feet[j].clone(),base=flat(body.feet[k])
 const anchor=toeCenter(base,body.yaw[k])
 const transfer=landing?0:ongoing?clamp(ongoing.transfer-start,0,.085):Math.max(.055,.097-.023*speed)
 const state={feet:body.feet.map(flat),yaw:body.yaw.slice()}
 const oldRate=body.yawRate??0
 const direction=Math.sign(delta)
 const room=clamp((.57*body.L-drift(body,.34).distanceTo(base))/.22,0,1)
 const reachTime=active?timeLeft:ongoing?timeLeft+.17*room:Infinity
 // Scale the comfortable turn rate with available ground force and
 // leg length. The inertia radius is a fraction of the measured leg.
 const capacity=body.gaits.brakingCapacity()
 const inertia=cfg.mass*(.205*body.L)**2
 const rateLimit=3*Math.sqrt(capacity/body.L)
 const accelerationLimit=rateLimit/(.025+capacity/forceRate)
 const sweep=rateLimit*.65
 if(!capacity)return
 // Estimate momentum when the foot actually takes the turning load.
 // A nearly complete braking stride frees up more yaw than the same
 // speed at toe-off, especially when there is grip to spare.
 const loadTime=Math.min(.5*Math.sqrt(body.L/9.81),reachTime*.5)
 const ramp=speed?.5*Math.max(0,capacity+body.shear.dot(body.motion)/speed)/forceRate:0
 const residual=Math.max(0,speed-capacity*Math.max(0,loadTime-ramp))
 const available=Math.min(size,1.67/(1+.67*residual**2/(capacity*body.L)),sweep*reachTime)
 let best
 for(let n=0;n<9;n++){
  const change=direction*available*(1-n*.095)
  const heading=old+change,remaining=delta-change
  const f=axis(heading),l=lateral(heading)
  const pivot=clamp(wrap(heading-body.yaw[k]),-1.47,1.47)
  const plantYaw=body.yaw[k]+pivot
  const plant=anchor.clone().addScaledVector(axis(plantYaw),-radius)
  const lead=clamp(remaining*.37,-.44,.44)
  const footYaw=heading+lead
  const distance=body.paceCommand==null?body.goal.distanceTo(body.center):Infinity
  const exit=smooth(1-Math.abs(remaining)/1.56)*(body.stop?0:Math.min(1,distance))
  const arrival=Math.max(.26,.16+Math.abs(change)/5.6,Math.abs(change)/sweep,
   transfer+Math.abs(wrap(footYaw-body.yaw[j]))/7.4)
  let time=arrival,to,predicted,gap,steering
  const limit=Math.min(active?.limit??Infinity,Math.sqrt(body.L*body.gaits.brakingCapacity()/(.84+Math.abs(change))))
  const swivel=clamp(remaining-lead,-1.3,1.3)
  for(let pass=0;pass<3;pass++){
   const rate=direction*Math.min(sweep,Math.abs(change)/time*1.24,Math.sqrt(24*Math.abs(remaining)),8*Math.abs(remaining))
   const initial=active?oldRate:direction*clamp(oldRate*direction,0,1.5*Math.abs(change)/time)
   steering={start,initial,rate,change,limit,target:old+delta,stop:!!body.stop}
   const {center,v}=forecast(body,steering,time,transfer)
   predicted=center
   const breadth=.104+.032*Math.min(1,speed/1.5)
   to=predicted.clone().addScaledVector(f,-.038+exit*(.105+.14*Math.max(0,v.dot(f))))
    .addScaledVector(l,sign*breadth)
   // Allow for the motion of this heel in the next support.
   to.addScaledVector(axis(footYaw+swivel),.09).addScaledVector(axis(footYaw),-.09)
   gap=sign*to.clone().sub(plant).dot(l)
   const width=.144+.13*Math.max(0,-sign*Math.sin(lead))
   if(gap<width)to.addScaledVector(l,sign*(width-gap))
   time=Math.max(arrival,transfer+.10+from.distanceTo(to)/3.45)
   if(active)time=Math.min(time,timeLeft)
  }
  time=Math.ceil(time*120)/120
  // Score leg reach at the ankle. As the heel comes up it travels
  // forward even though the forefoot is fixed to the floor.
  const roll=heelRoll(body,predicted,plant,plantYaw)
  const ankle=plant.clone().addScaledVector(axis(plantYaw),profile(k,roll).dz)
  const extension=ankle.distanceTo(predicted),travel=from.distanceTo(to)
  const twist=wrap(heading-plantYaw)
  const crossed=plant.clone().sub(predicted).dot(l)*sign
  const release=toeCenter(to,footYaw)
   .addScaledVector(axis(footYaw+swivel),-radius).sub(predicted)
  const penalty=24*Math.max(0,extension-.29)**2+25*Math.max(0,crossed+.012)**2+
   18*Math.max(0,release.length()-.30)**2+6*Math.max(0,.10-gap)**2+
   .34*travel**2+.5*twist**2+.09*pivot**2+9*Math.max(0,time-reachTime)**2
  const spin=rotationalWork(steering,time,transfer,inertia)
  const excess=Math.max(0,spin.peak/rateLimit-1)**2+Math.max(0,spin.acceleration/accelerationLimit-1)**2
  const effort=(spin.drive+cfg.braking*spin.brake)/(time*body.reserve.available(time))
  const benefit=active?Math.abs(wrap(old+delta-ongoing.next.heading))-Math.abs(remaining):Math.abs(change)
  // If a leg is already swinging, completing its old trajectory also
  // takes time. Charge only the extra delay to redirect that leg.
  const delay=ongoing&&!active?time-timeLeft:time
  const score=benefit-.70*delay-penalty-4*excess-.18*effort
  if(best&&best.score>=score)continue
  const total=start+time,swing=time-transfer
  const work=swingWork(travel,0,swing,cfg)
  work.drive+=spin.drive
  work.brake+=spin.brake
  const next={heading,feet:state.feet.slice(),yaw:state.yaw.slice()}
  next.feet[j]=to;next.feet[k]=plant
  next.yaw[j]=footYaw;next.yaw[k]=plantYaw
  best={heading:old,side:j,from,to,next,turn:delta,state,anchor,radius,steering,score,
   pivot,contact:total,transfer:start+transfer,swing,total,run:false,flight:0,work,
   span:to.clone().sub(plant).dot(f),startLoad:body.r,yaw:body.yaw[j],
   angle:body.angles[j],plantAngle:body.angles[k],watts:(work.drive+cfg.braking*work.brake)/time}
 }
 if(best.score<(active?-.85:.06))return
 if(landing)best.steering.velocity=body.footVelocity[j].clone().clampLength(0,3.6)
 if(ongoing){
  // Continue from the airborne ankle's measured state. Only the
  // remaining portion of its swing is being replaced.
  best.rise=null
  best.steering.velocity=body.footVelocity?.[j].clone().clampLength(0,3.6)
  return Object.assign(ongoing,best)
 }
 return best
}

export function moveTurn(body,s,t){
 const {start,change,velocity}=s.steering
 const j=s.side,k=1-j,span=s.total-start
 const u=clamp((t-s.transfer)/s.swing,0,1),w=smooth(u)
 const load=s.transfer>start?smooth((t-start)/(s.transfer-start)):1
 body.r=s.startLoad+(j-s.startLoad)*load
 // Hermite interpolation matches angular velocity at the exchange.
 body.heading=s.heading+rotation(s.steering,t-start,span,s.transfer-start)
 const arc=16*u*u*(1-u)*(1-u)
 const step=s.to.distanceTo(s.from)
 const roll=heelRoll(body,body.center,body.feet[k],body.yaw[k])
 const release=smooth((t-start)/.13)
 body.angles[k]=s.plantAngle*(1-release)+roll*release
 swivelFoot(s,u,body.feet,body.yaw,body.angles)
 // Interpolate the free leg relative to the swivelling support. A
 // straight world-space chord would cut through the loaded shin.
 const end=s.to.clone().sub(s.next.feet[k]).applyAxisAngle(up,-change*(1-w))
 const foot=body.feet[j].copy(s.from).sub(s.state.feet[k]).applyAxisAngle(up,change*w)
  .lerp(end,w).add(body.feet[k])
 if(velocity&&s.from.y>0)foot.addScaledVector(velocity,u*(1-u)**2*s.swing)
 foot.addScaledVector(lateral(body.heading),(j?1:-1)*.032*arc)
 foot.y=Math.max(0,foot.y)+arc*clamp(.030+.052*step,.035,.083)
 body.yaw[j]=s.yaw+wrap(s.next.yaw[j]-s.yaw)*w
 const lag=body.center.clone().sub(s.from).dot(axis(s.yaw))
 if(s.rise==null||u===0)s.rise=s.from.y>0?s.angle:clamp(Math.max(s.angle,1.9*lag),0,.94)
 const takeoff=s.angle+(s.rise-s.angle)*load
 body.angles[j]=takeoff*(1-smooth(u/.75))+.14*arc
 body.toes=[]
}
