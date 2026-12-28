import {Vector3} from 'three'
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
 constructor(body,{pace=1.75}={}){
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
  this.stop=this.contact=this.offset=this.correction=null
  this.done=this.held=false
  this.settle=0
 }
 plan(b){
  if(this.held)return
  const jump=b.ball.distanceTo(b.last)>.08
  if(jump){
   b.last.copy(b.ball)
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
   const yaw=!overrun&&relative.length()<.28?b.heading:Math.atan2(relative.x,relative.z)+Math.asin(Math.min(.7,shoulderLane/relative.length()))
   this.direction=forward(yaw)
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
  // Predict the encounter over the time the arm needs to leave free swing.
  const need=(this.arm+.20+approach*.47-d.length())/(.14+.24*approach)
  const wish=this.held?1:smooth(need)*smooth((p.z-.02)/.14)
  const k=14
  this.intentRate=(this.intentRate??0)+dt*(k*k*(wish-b.engage)-2*k*(this.intentRate??0))
  b.engage=clamp(b.engage+dt*this.intentRate,0,1)
  if(this.held){
   // Damped retraction in the torso frame, initialized from approach
   // velocity. The object follows the arm, never the inverse.
   const error=this.rest.clone().sub(b.hand)
   this.settle=1-smooth(error.length()/.36)
   this.rate.addScaledVector(error.multiplyScalar(64).addScaledVector(this.rate,-16).clampLength(0,14),dt)
   b.hand.addScaledVector(this.rate,dt)
  }else{
   // A target behind the shoulder calls for a turn. Retire the reach
   // without dragging the wrist through the torso or its orientation pole.
   const front=smooth((p.z-.04)/.12)
   const handGoal=this.rest.clone().lerp(p,front).sub(shoulder).clampLength(0,this.arm+.17).add(shoulder)
   const delta=handGoal.sub(b.hand)
   // Track local object velocity once it is inside the reaching workspace.
   const feed=front*smooth((this.arm+.17-d.length())/.14)
   this.rate.copy(delta).multiplyScalar(25).addScaledVector(closing,-feed*(1-25*dt)).clampLength(0,2.8)
   b.hand.addScaledVector(this.rate,dt)
  }
  return b.engage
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
  const speed=this.previous?relative.distanceTo(this.previous)/dt:Infinity
  this.previous=relative
  if(!this.held&&!this.dragging&&b.engage>.97&&b.miss<contactTolerance&&speed<1.1){
   this.offset=local(b.ball.clone().sub(b.center),b).sub(wrist).applyQuaternion(g.hand.clone().invert())
   this.contact={center:b.center.clone(),position:b.ball.clone(),speed:b.speed,time:b.time,miss:b.miss}
   this.held=true
  }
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
