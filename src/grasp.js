import {Vector3,Quaternion,Matrix4} from 'three'
import {R,palmLength,target} from './solver.js'

const V=(...a)=>new Vector3(...a),up=V(0,1,0)
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x))
const smooth=x=>{const u=clamp(x,0,1);return u*u*(3-2*u)}
const local=(v,b)=>v.clone().applyAxisAngle(up,-b.heading)
const forward=a=>V(Math.sin(a),0,Math.cos(a))
// Skin thickness at Xbot's palm, calibrated in check_rig.py.
const pad=.021,wristOffset=V(-palmLength,-R-pad,0)
const contactTolerance=.004
const shoulderLane=.23,previewTime=.28

// A single object goal. Before contact the ball belongs to the world.
// After contact its fixed transform in the solved hand owns its position.
export class GraspGoal{
 constructor(body,{pace=1.75,objectMass=.35}={}){
  // Effective distal mass. The load affects catch compliance and the
  // retraction response, not whole-body rigid-body dynamics.
  this.loadShare=Math.max(0,objectMass)/(.70+Math.max(0,objectMass))
  this.pace=clamp(pace,.45,2)
  this.pad=pad
  this.arm=body.model.lengths[0].reduce((a,b)=>a+b)
  this.held=false
  this.grip=0
  this.settle=0
  this.rate=V()
  this.rest=V(-.34,1.04,.18)
 }
 release(){
  this.stop=this.contact=this.offset=this.correction=this.previous=this.observed=null
  this.done=this.held=false
  this.settle=0
 }
 plan(b){
  if(this.held)return
  const jump=b.ball.distanceTo(b.last)>.08
  if(jump){
   b.last.copy(b.ball)
   this.observed=null
   b.velocity.setScalar(0)
  }
  const d=b.ball.clone().sub(b.center).setY(0)
  const dist=d.length()
  // Choose an approach line that puts the sphere on the right side.
  // Retain the bearing inside the arm span to avoid circling a near goal.
  const relative=d.clone().addScaledVector(b.motion,-previewTime)
  const overrun=this.direction&&relative.dot(this.direction)<-.12&&b.motion.dot(this.direction)>.25
  if(!this.stop||jump||dist>.85||overrun){
   if(jump&&b.active){
    const feet=b.active.next.feet
    const committed=feet[0].clone().lerp(feet[1],.5)
    if(committed.distanceTo(b.center)>previewTime*b.speed)relative.copy(b.ball).setY(0).sub(committed)
   }
   // A committed landing can bring the projected displacement all
   // the way to zero. Interpolate bearings on the shorter circular arc.
   const range=relative.length()
   const bearing=Math.atan2(relative.x,relative.z)+Math.asin(Math.min(.7,shoulderLane/Math.max(.01,range)))
   const diff=bearing-b.heading
   const weight=smooth((range-.13)/.20)
   this.direction=forward(b.heading+weight*Math.atan2(Math.sin(diff),Math.cos(diff)))
  }
  const f=this.direction,right=V(-f.z,0,f.x)
  const height=Math.abs(b.ball.y-1.4)
  const range=Math.min(Math.max(.31,dist),Math.sqrt(Math.max(.09,(.91*this.arm)**2-(.76*height)**2)))
  // Leave some braking travel inside the arm workspace. Shorter reaches
  // and low speeds need less follow-through after first contact.
  const approachSpeed=Math.sqrt(2*b.approachDecel*Math.max(0,dist-range))
  const speed=Math.max(b.motion.dot(f),Math.min(this.pace,approachSpeed))
  const travel=Math.min(range-.26,speed*speed/(2*2.6))
  this.stop=b.ball.clone().setY(0).addScaledVector(right,-shoulderLane).addScaledVector(f,-range+travel)
  // Compare the actual solved palm with the object after settling.
  // If reach saturated, move the support center by the residual instead
  // of extending the skeleton or pulling the object into contact.
  if(jump||b.velocity.length()>.12)this.correction=null
  const settled=!b.active&&b.speed<.04&&this.rate.length()<.03
  if(settled&&!jump&&b.engage>.985&&b.miss>contactTolerance&&b.pose.chains[0].bend<.2){
   this.correction=b.ball.clone().sub(b.palm).setY(0)
   this.correction.addScaledVector(f,.05).clampLength(0,.14)
  }
  if(this.correction)this.stop.add(this.correction)
  const p=local(d,b).setY(b.ball.y)
  const shoulder=b.pose?.t.origins[0]??V(-.16,1.4,0)
  if(!this.correction&&!b.active&&b.speed<.15&&p.z>.23&&p.x<.15&&target(p,pad).wrist.distanceTo(shoulder)<this.arm-.025){
   this.stop=b.center.clone()
   this.direction=forward(b.heading)
  }
 }
 destination(b,look){
  const goal=this.stop.clone()
  if(!this.held)goal.addScaledVector(b.velocity,Math.min(look+.15,.7))
  return goal
 }
 reach(b,p,shoulder,dt){
  const closing=local(b.motion.clone().sub(b.velocity),b)
  const d=target(p,pad).wrist.sub(shoulder)
  const approach=Math.max(0,closing.dot(d.clone().normalize()))
  // A raised target needs a longer arc. Use the same response time to
  // preview the encounter and to blend the hand out of free swing.
  const k=12.5-2.6*smooth((p.y-1.32)/.6)
  const preview=.56*12.5/k
  // Sprint braking changes the distance travelled over the hand's
  // response time. Predict from sustained shear, not the impulse of
  // a single foot (which vanishes in flight).
  const brake=b.shear?Math.max(0,-b.shear.dot(b.motion)/Math.max(.01,b.speed)):0
  const mean=approach-.5*Math.min(approach,brake*preview)*(b.running??0)
  const need=(this.arm+.21+mean*preview-d.length())/(.14+.26*mean)
  // When a new target appears inside the minimum stopping distance,
  // retain the running arm until a controlled interception is possible.
  const excess=b.gaits?b.gaits.stopDistance(Math.max(0,closing.z),true)-p.z+.26:0
  const available=smooth(1-excess/this.arm)
  const wish=this.held?1:b.touched?0:available*smooth(need)*smooth((p.z-.02)/.14)
  this.intentRate=(this.intentRate??0)+dt*(k*k*(wish-b.engage)-2*k*(this.intentRate??0))
  b.engage=clamp(b.engage+dt*this.intentRate,0,1)
  if(this.held){
   // Damped retraction in the torso frame, initialized from approach
   // velocity. The object follows the arm, never the inverse.
   const error=this.rest.clone().sub(b.hand)
   this.settle=1-smooth(error.length()/.36)
   const omega=8*Math.sqrt(1-this.loadShare)
   this.rate.addScaledVector(error.multiplyScalar(omega**2).addScaledVector(this.rate,-2*omega).clampLength(0,14),dt)
   b.hand.addScaledVector(this.rate,dt)
  }else{
   // A target behind the shoulder calls for a turn. Retire the reach
   // without dragging the wrist through the torso or its orientation pole.
   const front=smooth((p.z-.04)/.12)
   const handGoal=this.rest.clone().lerp(p,front).sub(shoulder).clampLength(0,this.arm+.17).add(shoulder)
   const delta=handGoal.sub(b.hand)
   // Track local object velocity once it is inside the reaching workspace.
   const feed=front*smooth((this.arm+.17-d.length())/.14)
   // Measure velocity in the turning body frame. Subtracting the
   // two linear world velocities alone leaves a persistent sideways
   // error while the last step is still rotating under the reaching arm.
   const relative=this.observed?this.observed.sub(p).divideScalar(dt):closing
   this.observed=p.clone()
   this.rate.copy(delta).multiplyScalar(25).addScaledVector(relative,-feed*(1-25*dt)).clampLength(0,2.8)
   b.hand.addScaledVector(this.rate,dt)
  }
  return b.engage
 }
 // Align the hand with the loaded forearm while bringing the palm
 // inward and up. Solve the matching wrist before IK, preserving the
 // calibrated grip point in the hand frame.
 wristPose(b,dt){
  if(!this.held)return
  const hand=target(b.hand,pad).hand
  const forearm=b.pose.chains[0].b
  const palm=V(1,.54,.18).projectOnPlane(forearm)
  if(palm.lengthSq()>1e-5){
   palm.normalize()
   const basis=new Matrix4().makeBasis(forearm.clone().negate(),palm.clone().negate(),forearm.clone().cross(palm))
   hand.slerp(new Quaternion().setFromRotationMatrix(basis),.82*this.settle)
  }
  const pose=this.orientation.clone().rotateTowards(hand,dt*8)
  return {hand:pose,wrist:b.hand.clone().sub(wristOffset.clone().applyQuaternion(pose))}
 }
 // During a handover, distribute the available motion between shoulder,
 // elbow and hand. Project the shoulder velocity along the hand's travel
 // so a simultaneous turn or forward stride spends part of the budget.
 transfer(b,f,dt){
  if(this.held||!b.pose||!b.engage)return
  const from=b.pose.chains[0],orientation=b.pose.g.hand
  const prev=local(b.palm.clone().sub(b.center),b)
  const carried=from.end.clone().add(wristOffset.clone().applyQuaternion(orientation))
  f.transfer={from,orientation,weight:(arm,hand,shoulder)=>{
   const delta=arm.end.clone().add(wristOffset.clone().applyQuaternion(hand)).sub(carried)
   const move=delta.length()
   if(move<1e-7)return 1
   const support=shoulder.clone().add(carried).sub(prev)
   const rate=support.dot(delta)/move/dt
   const transverse=Math.max(0,support.lengthSq()/(dt*dt)-rate**2)
   const reachRate=Math.sqrt(Math.max(0,(this.arm/.145)**2-transverse))
   const budget=Math.max(.9,reachRate-rate)*dt
   // Smoothly approach the comfortable speed. This limits the rate of
   // the arm task only, leaving free swing and held objects untouched.
   const soft=.65*budget
   return move<=soft?1:(soft+(budget-soft)*Math.tanh((move-soft)/(budget-soft)))/move
  }}
 }
 resolve(b,dt){
  const {t,chains,g}=b.pose
  if(this.orientation){
   this.orientation.rotateTowards(g.hand,dt*11)
   g.hand.copy(this.orientation)
  }else this.orientation=g.hand.clone()
  const wrist=t.origins[0].clone().add(chains[0].end)
  const world=offset=>offset.clone().applyQuaternion(g.hand).add(wrist).applyAxisAngle(up,b.heading).add(b.center)
  b.palm=world(wristOffset)
  b.miss=b.palm.distanceTo(b.ball)
  const relative=b.palm.clone().sub(b.ball)
  const slip=this.previous?relative.clone().sub(this.previous).divideScalar(dt):null
  const speed=slip?slip.length():Infinity
  this.previous=relative
  const handPoint=local(b.palm.clone().sub(b.center),b)
  if(b.task==='touch'&&!b.touched&&!this.dragging&&b.engage>.95&&b.miss<.015&&speed<1.1){
   b.touched=b.ball.clone()
  }
  if(b.task!=='touch'&&!this.held&&!this.dragging&&b.engage>.97&&b.miss<contactTolerance&&speed<1.1){
   this.offset=local(b.ball.clone().sub(b.center),b).sub(wrist).applyQuaternion(g.hand.clone().invert())
   this.contact={center:b.center.clone(),position:b.ball.clone(),speed:b.speed,time:b.time,miss:b.miss,relativeSpeed:speed}
   // Share approach momentum with the ball at contact. A gentle catch
   // produces almost no reaction. No timed recoil is added.
   this.rate.copy(handPoint).sub(this.lastHand).divideScalar(dt)
    .addScaledVector(local(slip,b),-this.loadShare)
   this.held=true
  }
  this.lastHand=handPoint
  if(this.held){
   b.ball.copy(world(this.offset))
   b.last.copy(b.ball)
   b.velocity.setScalar(0)
   b.miss=b.palm.distanceTo(b.ball)
   b.pose.offset=this.offset
  }
  this.grip+=(Number(this.held)-this.grip)*(1-Math.exp(-dt*19))
  b.pose.open=b.engage
  b.pose.grip=this.grip
  this.done=this.held&&!b.active&&b.speed<.025&&this.rate.length()<.03&&this.settle>.99
 }
}
