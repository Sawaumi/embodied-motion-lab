import {Vector3} from 'three'
import {G,ease,reconstruct} from './walk.js'
import {footFrame,swingProgress} from './contact.js'
import {rankPeriods} from './adaptive.js'

const V=(...args)=>new Vector3(...args),up=V(0,1,0)
const clamp=(v,a,b)=>Math.max(a,Math.min(b,v))
const rot=(v,a)=>v.applyAxisAngle(up,a)
const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a))
const flat=v=>v.clone().setY(0)
const mid=feet=>feet[0].clone().lerp(feet[1],.5)
const foot=(j,yaw)=>rot(V(j?.105:-.105,0,0),yaw)
const forward=yaw=>rot(V(0,0,1),yaw)
const omega=Math.sqrt(G/.99)

// All contact anchors are stored on the floor in world space. During
// a turn only the airborne foot changes heading.
export class Chase{
 constructor(model){
  this.model=model
  this.L=model.lengths[1].reduce((a,b)=>a+b)
  this.ball=V(-.18,1.26,.47)
  this.last=this.ball.clone()
  this.velocity=V()
  this.center=V(0,0,.04)
  this.state={feet:[foot(0,0),foot(1,0)],yaw:[0,0],heading:0,next:0}
  this.heading=0
  this.elapsed=this.count=this.time=this.speed=0
  this.r=.5
  this.hand=this.ball.clone()
  this.active=null
  this.load=V()
 }
 // Extrapolate only measured input. Slow down within a stopping distance.
 propose(state,continuing,look=0){
  const {feet,yaw,heading}=state
  const base=mid(feet)
  const target=flat(this.ball).addScaledVector(this.velocity,Math.min(1.4,look+.12))
  const diff=target.sub(base),distance=diff.length()
  const targetYaw=Math.atan2(diff.x,diff.z)+.34*ease((1.6-distance)/1.05)
  const course=Math.atan2(this.velocity.x,this.velocity.z)
  const leadTurn=clamp((this.velocity.length()-.12)*1.8,0,.7)
  const bearing=distance>.08?wrap(targetYaw+leadTurn*wrap(course-targetYaw)-heading):0
  const turn=clamp(bearing,-.66,.66)
  const gap=distance-.49
  const moving=this.velocity.dot(forward(heading))>.15
  const tooClose=diff.dot(forward(heading))<.305
  // At a real step boundary, test whether the extrapolated COM would
  // outrun the foremost toe even if the hand no longer needs to move.
  const axis=forward(heading)
  const lead=Math.max(...feet.map(p=>p.dot(axis)))
  const capture=look===0&&this.motion?this.center.dot(axis)+this.motion.dot(axis)/omega-lead-.15:0
  const brake=capture>.025&&gap<.12&&Math.abs(bearing)<.7&&this.velocity.dot(axis)<.35&&!this.previous?.brake
  const need=this.planner?.halt||(this.planner&&moving&&this.tracking>.045&&gap>.04)||brake||(continuing&&moving)||gap>(continuing?.115:.19)||Math.abs(bearing)>.55||tooClose
  const stagger=Math.abs(feet[0].clone().sub(feet[1]).dot(forward(heading)))
  const closing=!need&&continuing&&(stagger>.19||Math.abs(wrap(yaw[0]-yaw[1]))>.28)
  if(!need&&!closing)return null
  const side=continuing?state.next:Math.abs(turn)>.2?(turn>0?1:0):state.next
  const other=1-side
  const facing=heading+(closing||brake?0:turn)
  const error=flat(this.ball).sub(base).addScaledVector(this.velocity,look).length()-.5
  const pace=clamp(this.velocity.dot(forward(heading)),0,1.8)
  if(this.planner){
   return this.planner.choose(this,{state,continuing,look,bearing,side,other,facing,closing,brake,capture,base})
  }
  const demand=clamp(pace+1.85*error,.38,2)
  const speed=brake?clamp(this.speed,.8,1.8):closing?.55:Math.abs(bearing)>1.05?.96:Math.max(.32,demand*Math.max(.35,Math.cos(bearing)))
  const maxStep=.74*this.L
  const period=clamp(rankPeriods(this.L,speed)[0].period,.35,Math.min(1.08,maxStep/speed))
  const transfer=continuing?clamp(.1*period**2/Math.sqrt(this.L/G),.068,.35):.22
  const swing=clamp(period-transfer,.28,.72)
  const stance=feet[other].clone().sub(foot(other,facing))
  const direction=forward(facing)
  // Stance is ahead of the pelvis at transfer. Aim beyond touchdown
  // by half a step so a moving ball doesn't leave a persistent gap.
  const horizon=Math.min(1.75,look+transfer+swing+period*.5)
  const remain=flat(this.ball).addScaledVector(this.velocity,horizon).sub(stance).dot(direction)-.46
  const span=brake?clamp(capture+.08,.14,maxStep):closing?0:Math.abs(bearing)>1.05?0:clamp(remain,-.22,Math.min(speed*period,maxStep))
  const to=stance.addScaledVector(direction,span).add(foot(side,facing))
  // Limit one swing during reversal, and keep the legs on their own sides.
  const travel=to.clone().sub(feet[side]).clampLength(0,1.46)
  to.copy(feet[side]).add(travel)
  const length=travel.length()
  if(length<.065&&Math.abs(wrap(facing-yaw[side]))<.22)return null
  const next={feet:feet.slice(),yaw:yaw.slice(),heading:facing,next:other}
  next.feet[side]=to;next.yaw[side]=facing
  return {brake,launch:!continuing,state,next,side,span,transfer,swing,total:transfer+swing,length,closing,
   turn:Math.abs(bearing)>1.05,from:feet[side],to}
 }
 pressure(step,t,startLoad){
  const {side,transfer,swing,state}=step
  const r=startLoad+(side-startLoad)*ease(t/transfer)
  const u=clamp((t-transfer)/swing,0,1)
  const p=state.feet[1].clone().lerp(state.feet[0],r)
  // Keep the pressure under the trailing forefoot through transfer.
  const offset=clamp(step.span,-.35,.68)
  const behind=step.launch?-.065:offset*.18
  const z=.038+offset*(.18*u+.013)+behind*(1-ease(t/transfer))
  return {p:p.addScaledVector(forward(state.heading),this.planner?clamp(z,-.06,.139):z),r}
 }
 // Stable part of linear inverted pendulum motion. The divergent component
 // is the exponentially weighted integral of the provisional support path.
 preview(){
  const list=[]
  let s=this.active,start=-this.elapsed,load=this.startLoad
  while(s&&list.length<4){
   list.push({s,start,load})
   start+=s.total
   load=s.side
   s=s.closing?null:this.propose(s.next,true,start)
  }
  const end=list.at(-1)?.s.next??this.state
  const rest=mid(end.feet).addScaledVector(forward(end.heading),.038)
  const dt=.02,k=1-Math.exp(-omega*dt)
  let xi=rest
  for(let i=79;i>=0;i--){
   const t=(i+.5)*dt
   const segment=list.find(a=>t>=a.start&&t<a.start+a.s.total)
   if(segment)xi=xi.clone().lerp(this.pressure(segment.s,t-segment.start,segment.load).p,k)
  }
  return xi
 }
 heelStrike(s){return -clamp(s.span*.34,0,.23)}
 update(dt){
  this.time+=dt
  const measured=this.paceCommand!=null?this.velocity:flat(this.ball).sub(flat(this.last)).multiplyScalar(1/dt).clampLength(0,2.3)
  this.velocity.lerp(measured,1-Math.exp(-dt*10))
  if(this.planner){
   this.quiet=measured.lengthSq()<1e-8?(this.quiet??0)+dt:0
   this.tracking=this.quiet?0:(this.tracking??0)+dt
   if(this.quiet>=.05)this.velocity.setScalar(0)
  }
  this.last.copy(this.ball)
  const done=this.active&&this.elapsed+(this.paceCommand!=null?1e-9:0)>=this.active.total
  if(done){
   this.lastHeel={j:this.active.side,angle:this.heelStrike(this.active),time:this.time}
   this.previous=this.active
   this.state=this.active.next
   this.count++
   this.r=this.active.side
   this.active=null
  }
  if(!this.active){
   this.active=this.propose(this.state,!!done&&!done.closing)
   if(!this.active)this.previous=null
   this.startRoll=this.angles?.[this.active?.side]??0
   this.startLoad=this.r
   this.elapsed=0
  }
  const s=this.active,t=this.elapsed
  const feet=this.state.feet.map(p=>p.clone()),yaw=this.state.yaw.slice(),angles=[0,0]
  if(this.lastHeel){
   const {j,angle,time}=this.lastHeel
   angles[j]=angle*(1-ease((this.time-time)/.1))
  }
  this.phase='双脚站稳'
  if(s){
   this.adjust?.(s,t,dt)
   const {p,r}=this.pressure(s,t,this.startLoad)
   this.load=p;this.r=r
   const u=clamp((t-s.transfer)/s.swing,0,1),j=s.side
   const arc=16*u*u*(1-u)*(1-u)
   const k=this.dynamics?u*u*(3-2*u)+2.8*u*u*(1-u)**4-.65*u**3*(1-u)**2:swingProgress(u)
   feet[j].lerp(s.to,k)
   feet[j].y=arc*(.025+.04*s.length+.06*s.length*(2*u-1)**2)+.022*s.length*Math.sin(Math.PI*clamp(u*3,0,1))**2
   if(this.dynamics)feet[j].y*=.82*(1-.45*ease((u-.6)/.4))
   yaw[j]+=wrap(s.next.yaw[j]-yaw[j])*ease(u)
   this.heading=s.state.heading+wrap(s.next.heading-s.state.heading)*ease(t/s.total)
   // The loaded ankle rolls before the opposite heel lands.
   const roll=this.dynamics?clamp(s.span*.44,0,.33)*ease((u-.48)/.55):clamp(s.span*.18,0,.14)*ease((u-.61)/.45)
   // Heel rise follows hip travel. Lifting early shortens the loaded
   // leg while the other foot is still reaching for the ground.
   const trailing=this.center.clone().sub(feet[1-j]).dot(forward(this.heading))
   const lift=(this.task==='walk'||this.grasp)&&!s.pivot?(.32+.68*ease((trailing/Math.max(.2,s.span)-.31)/.36)):1
   angles[1-j]+=roll*lift
   const out=clamp(Math.max(this.startRoll,s.length*(this.dynamics?.72:.57)),0,this.dynamics?1.04:.77)
   const rollTime=clamp(t/s.transfer,0,1)
   const push=.7*rollTime+.3*ease(rollTime)
   angles[j]=(this.startRoll+(out-this.startRoll)*push)*(1-ease(u/.8))+this.heelStrike(s)*ease((u-.48)/.43)
   if(s.pivot)this.pivotFoot(s,u,feet,yaw,angles)
   this.phase=this.planner?.halt?'缓冲制动':u===0?'转移承重':s.brake?'惯性补步':s.closing?'收步':s.turn?'转向':j?'左脚摆动':'右脚摆动'
   this.elapsed+=dt
  }else{
   this.r+=(.5-this.r)*(1-Math.exp(-dt*11))
   this.load=feet[1].clone().lerp(feet[0],this.r).addScaledVector(forward(this.heading),.038)
  }
  const prev=this.center.clone()
  // Replanning can move the preview discontinuously. Bound the
  // velocity change during unexpected reversals.
  const v=this.preview().sub(this.center).multiplyScalar((1-Math.exp(-omega*dt))/dt)
  this.motion??=V()
  if(this.dynamics)this.contactFrame={feet,yaw,angles}
  if(this.planner)this.planner.integrate(this,v,dt,s,t)
  else this.motion.add(v.sub(this.motion).multiplyScalar(1-Math.exp(-dt*30)).clampLength(0,4.8*dt))
  this.center.addScaledVector(this.motion,dt)
  this.speed=prev.distanceTo(this.center)/dt
  this.feet=feet
  this.yaw=yaw
  this.angles=angles
  this.pose=this.solve(dt)
 }
 solve(dt){
  const feet=this.feet.map((p,j)=>{
   const shape=footFrame(j,this.angles[j],this.toes?.[j])
   const ankle=p.clone().addScaledVector(forward(this.yaw[j]),shape.dz)
   ankle.y+=shape.h
   return rot(ankle.sub(this.center),-this.heading)
  })
  const local=rot(this.ball.clone().sub(this.center),-this.heading)
  // Seek from the front even during a reversal. Never stretch the arm
  // or teleport the ball when the requested point is unreachable.
  let x
  if(this.dynamics)x=this.dynamics.intent(this,local,dt)
  else{
   const goal=local.clone()
   goal.z=Math.max(.25,goal.z)
   goal.x=clamp(goal.x,-.72,.28)
   const shoulder=V(-.15,1.39,0)
   goal.sub(shoulder).clampLength(.24,.74).add(shoulder)
   this.hand.lerp(goal,1-Math.exp(-dt*18))
   const reach=clamp((this.hand.z-.43)*.85,0,.26)
   const lean=(this.planner?.lean??0)+.07+.30*reach+.035*clamp(this.speed/1.75,0,1)+clamp(1.14-this.hand.y,0,.36)
   x=[lean,.12+this.hand.x*.4,-.12*this.hand.x,.14,.08,0]
  }
  // Estimate the height lost over a support arc from its horizontal chord.
  const s=this.active
  const drop=d=>this.L-Math.sqrt(this.L**2-(Math.max(0,d)*.5)**2)
  let low=0
  if(s&&!this.dynamics){
   const phase=clamp((this.elapsed-.022)/s.total,0,1)
   const depth=phase<.5?drop(this.previous?.span??0):drop(s.span)
   low=depth*Math.cos(phase*Math.PI)**2
  }
  const f={c:V(),feet,ball:this.hand,rounding:this.dynamics?.028:.009,limit:1.039-low*.87-Math.max(0,1.03-this.hand.y)*.46}
  this.dynamics?.support(this,f,x,dt)
  if(this.arm)f.freeChain=this.arm.step(this,dt)
  const pose=this.dynamics?this.dynamics.pose(this,f,x,dt):reconstruct(this.model,f,x,9)
  pose.angles=this.angles.slice()
  if(this.toes)pose.toes=this.toes.slice()
  pose.footYaw=this.yaw.map(a=>a-this.heading)
  const wrist=pose.t.origins[0].clone().add(pose.chains[0].end)
  this.palm=rot(wrist.sub(pose.g.wrist).add(this.hand),this.heading).add(this.center)
  this.miss=this.palm.distanceTo(this.ball)
  if(f.airborne){
   // Match free-ankle anchors to their retracted positions. The planted
   // foot is never moved here, even when the opposite knee is extended.
   for(const [j,air] of f.airborne.entries())if(air){
    const reached=pose.t.origins[j+1].clone().add(pose.chains[j+1].end)
    this.feet[j].add(rot(reached.clone().sub(feet[j]),this.heading))
    feet[j].copy(reached)
   }
  }
  this.ankleError=Math.max(...feet.map((p,j)=>pose.t.origins[j+1].clone().add(pose.chains[j+1].end).distanceTo(p)))
  return pose
 }
}
