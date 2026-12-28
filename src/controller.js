import {Vector3} from 'three'
import {Chase} from './chase.js'
import {defaults,reachLimit,stop,cruise,transferTime,swingWork,keep} from './momentum.js'

const clamp=(v,a,b)=>Math.max(a,Math.min(v,b))
const axis=a=>new Vector3(Math.sin(a),0,Math.cos(a))
const offset=(side,a)=>axis(a+Math.PI/2).multiplyScalar(side?.105:-.105)
const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a))

// Cubic speed reference plus velocity feedback, shared by preview and execution.
function brakeCommand(h,time){
 const u=Math.min(1,time/h.duration)
 return 8*(1-u*u*(3-2*u))-6*u*(1-u)/h.duration
}

// Roll the same braking controller forward in the current stance frame.
// Test where the next sole must support the COM before the following transfer.
function landing(h,c,x,v,a,other,dest,nominal){
 const dt=1/120,trace=[],speed=h.initial.dot(h.dir),limit=Math.min(c.force/c.mass,c.mu*9.81)
 for(let i=1;i<=96;i++){
  const wish=speed*brakeCommand(h,h.time+i*dt)-8*v
  a=clamp(a+clamp(wish-a,-24*dt,24*dt),-limit,limit)
  trace.push(x-c.height*a/9.81)
  v+=a*dt;x+=v*dt
 }
 let best=null
 const cap=reachLimit(c)
 for(const ticks of [36,40,44,48,54]){
  const total=ticks*dt
  for(let j=0;j<=16;j++){
   const span=clamp(dest+.09,0,cap)*j/16
   const travel=Math.abs(span-other)
   if(travel<.065||travel>4.5*total)continue
   let error=0
   for(let i=12;i<ticks+42;i+=2){
    const anchor=i<ticks?0:span
    const miss=Math.max(0,anchor-.06-trace[i],trace[i]-anchor-.14)
    if(i<ticks||i>=ticks+12)error+=miss*miss
   }
   const work=swingWork(travel,span,total-.10,c)
   const rest=Math.max(0,dest-span-.12)
   const cost=error+.14*rest**2+.035*(span-(nominal?.foot??dest))**2+
    .0003*(work.drive+c.braking*work.brake)+.035*total
   if(!best||cost<best.cost)best={span,total,cost}
  }
 }
 return best
}

// Extract a nominal contact cycle from the sagittal model. Only commit
// the next step, leaving later anchors available to the pressure preview.
class Planner{
 constructor(length,options){
  this.config={...defaults,length,...options}
  this.cache=new Map()
  this.lean=0
  this.acc=new Vector3()
  this.jerk=0
  this.balance={positive:0,negative:0,collision:0}
  this.peakForce=0
 }
 cycle(speed){
  const key=Math.round(speed*100)
  if(!this.cache.has(key))this.cache.set(key,cruise(key/100,this.config))
  return this.cache.get(key)
 }
 choose(body,{state,continuing,look,bearing,side,other,facing,closing,brake,capture,base,command}){
  const c=this.config
  if(body.stopTrial?.brakeTime&&!body.stopTrial.done){
   const dir=body.stopTrial.forward
   const gap=body.ball.clone().sub(base).dot(dir)-.038
   const width=Math.abs(state.feet[0].clone().sub(state.feet[1]).dot(dir))
   if(gap>=.275&&gap<=.5&&width<.28)return null
   if(!continuing&&!look){
    side=state.feet[0].dot(dir)>state.feet[1].dot(dir)?0:1
    other=1-side
   }
  }
  // After an abrupt halt the hand can briefly be behind the pelvis.
  // Recover a nearby carry pose by backing up, not by spinning around.
  const forward=axis(state.heading)
  if(this.halt){
   if(look)return null
   if(!continuing){
    side=state.feet[0].dot(forward)<state.feet[1].dot(forward)?0:1
    other=1-side
   }
   const plant=state.feet[other],h=this.halt
   const x=body.center.clone().sub(plant).dot(forward)
   const prev=state.feet[side].clone().sub(plant).dot(forward)
   const speed=Math.max(0,body.motion.dot(forward))
   const dest=h.origin.clone().addScaledVector(h.dir,h.distance).sub(plant).dot(forward)
   if(dest<.12&&h.index>0)return null
   const nominal=stop(speed,c,{x,other:prev})
   const pick=landing(h,c,x,speed,this.acc.dot(forward),prev,dest,nominal?.path[0])
   if(!pick)return null
   const {span,total}=pick
   const to=plant.clone().addScaledVector(forward,span).add(offset(side,state.heading)).sub(offset(other,state.heading))
   const from=state.feet[side],length=to.distanceTo(from)
   if(length<.065)return null
   const next={...state,feet:state.feet.slice(),yaw:state.yaw.slice(),next:other}
   next.feet[side]=to;next.yaw[side]=state.heading
   const transfer=.10
   h.index++
   return {state,next,side,from,to,span,length,total,transfer,swing:total-transfer,brake:true,
    work:swingWork(length,Math.max(0,span),total-transfer,c)}
  }
  const local=body.ball.clone().sub(base)
  const behind=local.dot(forward)
  const lateral=local.dot(axis(state.heading+Math.PI/2))
  const recover=command==null&&behind<.31&&behind>-1&&Math.abs(lateral+.18)<.27&&body.velocity.length()<.45
  const stopping=command==null&&continuing&&behind<.65&&behind>-1&&Math.abs(lateral+.18)<.27&&body.quiet>=.016
  if(stopping||recover){facing=state.heading;closing=false}
  const dir=axis(facing),turn=!recover&&!stopping&&Math.abs(bearing)>1.05
  const from=state.feet[side],plant=state.feet[other].clone().sub(offset(other,facing))
  const ball=body.ball.clone().addScaledVector(body.velocity,look)
  const pace=clamp(body.velocity.dot(dir),0,2.25)
  // The controlled variable is the distance to a comfortable carry
  // position. Matching velocity alone leaves a constant error.
  const origin=look>0?base:body.center
  const gap=ball.clone().sub(origin).dot(dir)-.46
  const boost=pace>.55?clamp((gap-.08)*3,0,.86):0
  const demand=command??clamp(pace+(boost>0?Math.max(1.45*gap,boost):1.45*gap),.32,body.task==='walk'?2.1:2.48)
  let speed=brake?clamp(body.speed,.8,1.8):closing?.55:turn?.86:Math.max(.32,demand*Math.max(.45,Math.cos(bearing)))
  let q=this.cycle(speed)
  while(!q&&speed>.33){speed-=.04;q=this.cycle(speed)}
  if(!q)return null
  const transfer=stopping||recover?.09:continuing?transferTime(q.t,c):.19
  const swing=q.t-transferTime(q.t,c)
  const projected=ball.clone().addScaledVector(body.velocity,transfer+swing+q.t*.5)
  const remain=projected.sub(plant).dot(dir)-.46
  const cap=reachLimit(c)
  let span=command!=null?Math.min(cap,command*Math.ceil(q.t*120-1e-7)/120):brake?clamp(capture+.08,.14,cap):closing||turn?0:clamp(remain,-.22,q.foot)
  // Leave room for the COM to continue past the stance ankle on stopping.
  if(!look&&continuing&&!turn&&!closing&&!brake&&pace<.35&&capture>.025)
   span=Math.max(span,Math.min(cap,capture+.06))
  if(recover||stopping){
   const dest=body.ball.clone().sub(plant).dot(dir)-.43
   span=clamp(dest,body.stopTrial?-.36:-.27,.12)
   if(!look&&capture>.025)span=Math.min(.32,capture+.045)
   if(Math.abs(dest)<.12&&!brake)span=0
  }
  const to=plant.addScaledVector(dir,span).add(offset(side,facing))
  const travel=to.clone().sub(from).clampLength(0,2*cap)
  to.copy(from).add(travel)
  const length=travel.length()
  if(length<.065&&Math.abs(wrap(facing-state.yaw[side]))<.22)return null
  const next={feet:state.feet.slice(),yaw:state.yaw.slice(),heading:facing,next:other}
  next.feet[side]=to;next.yaw[side]=facing
  const duration=stopping||recover?clamp(.26+.29*length,.32,.56):transfer+swing
  const total=Math.ceil(duration*120-1e-7)/120
  const work=look?null:swingWork(length,Math.max(0,span),total-transfer,c)
  return {state,next,turn,closing,brake,launch:!continuing,side,from,to,span,length,total,
   transfer,swing:total-transfer,work,pace,speed,gap}
 }
 integrate(body,desired,dt,s,t){
  const cfg=this.config,m=cfg.mass,v=body.motion,B=this.balance
  const before=v.clone()
  const energy=()=>.5*m*v.lengthSq()
  const start=energy()
  if(t===0&&body.previous){
   const direction=axis(body.heading)
   const reach=clamp(body.previous.to.clone().sub(body.center).dot(direction),0,.45)
   this.impact=direction.multiplyScalar(Math.max(0,v.dot(direction))*(1-keep(reach,cfg)))
  }
  const ahead=axis(body.heading)
  const delta=body.ball.clone().sub(body.center).dot(ahead)-.46
  // Start decelerating during swing when the target slows unexpectedly.
  // Preserve the existing foot anchor and let the next decision recover.
  if(s&&delta<0&&body.velocity.dot(ahead)<v.dot(ahead)-.025){
   const limit=Math.max(0,body.velocity.dot(ahead)+delta)
   desired.addScaledVector(ahead,Math.min(0,limit-desired.dot(ahead)))
  }

  const bound=Math.min(cfg.force/m,cfg.mu*9.81)*dt
  // Spread the contact impulse over the exchange. Both braking and
  // active correction draw from the same horizontal impulse budget.
  const h=this.halt
  const planned=this.control?.(s,t)
  let target
  if(h){
   const a=h.initial.clone().multiplyScalar(brakeCommand(h,h.time+=dt)).addScaledVector(before,-8)
   if(planned!=null)a.addScaledVector(ahead,clamp(planned-a.dot(ahead),-.35,.35)*Math.max(0,1-h.time/h.duration))
   const limited=this.acc.clone().add(a.sub(this.acc).clampLength(0,24*dt)).clampLength(0,bound/dt)
   target=before.clone().addScaledVector(limited,dt)
   if(h.time>=h.duration&&target.length()<.04){
    body.stopTrial.brakeSteps=body.count-body.stopTrial.at
    body.stopTrial.brakeTime=h.time
    this.halt=null
   }
  }
  if(!target&&body.stopTrial&&!body.stopTrial.done){
   const a=desired.clone().sub(before).multiplyScalar(.42*(1-Math.exp(-dt*22))/dt)
   a.clampLength(0,2.6).sub(this.acc).multiplyScalar(1-Math.exp(-dt*19)).clampLength(0,24*dt).add(this.acc)
   target=before.clone().addScaledVector(a.clampLength(0,bound/dt),dt)
  }
  let used=0
  if(this.impact&&s&&t<s.transfer){
   const portion=this.impact.clone().multiplyScalar(dt/s.transfer)
   used=Math.min(bound,portion.length(),Math.max(0,v.dot(axis(body.heading))))
   if(target)used=Math.min(used,Math.max(0,before.clone().sub(target).dot(ahead)))
   v.addScaledVector(ahead,-used)
  }
  const after=energy()
  B.collision+=start-after
  if(target)v.copy(target)
  else {
   const a=desired.sub(v).multiplyScalar((1-Math.exp(-dt*22))/dt)
   if(s){
    // Feed forward the stance force. Feedback only corrects preview drift.
    const support=body.center.clone().sub(body.load).dot(ahead)*9.81/cfg.height
    a.addScaledVector(ahead,support+used*Math.exp(-dt*22)/dt)
   }
   if(planned!=null){
    const net=a.dot(ahead)-used/dt
    const blended=s?net+.45*(planned-net):planned
    const request=body.constrain(s,t,ahead,blended)
    a.addScaledVector(ahead,request-net)
   }
   v.addScaledVector(a.clampLength(0,(bound-used)/dt),dt)
   if(planned!=null)v.sub(before).clampLength(0,3.9*dt).add(before)
  }
  const acceleration=v.clone().sub(before).multiplyScalar(1/dt)
  this.jerk=Math.max(this.jerk,this.acc.distanceTo(acceleration)/dt)
  // The trunk follows sustained propulsive acceleration, not a ball teleport.
  this.drive=(this.drive??0)+(acceleration.dot(ahead)-(this.drive??0))*(1-Math.exp(-dt*5))
  const bend=clamp(Math.atan(this.drive/9.81),-.055,.19)
  this.lean+=(bend-this.lean)*(1-Math.exp(-dt*10))
  this.acc.copy(acceleration)
  this.peakForce=Math.max(this.peakForce,v.distanceTo(before)*m/dt)
  const work=energy()-after
  B.positive+=Math.max(0,work);B.negative+=Math.max(0,-work)
 }
}
export class Pursuit extends Chase{
 constructor(model,options={}){
  super(model)
  this.planner=new Planner(this.L,options)
 }
 beginStop(){
  const p=this.planner
  p.peakForce=p.jerk=0
  const dir=axis(this.heading),speed=this.motion.dot(dir)
  const decel=Math.min(3,p.config.force/p.config.mass,p.config.mu*9.81)
  const duration=Math.max(.52,1.5*speed/decel,Math.sqrt(6*Math.max(0,speed)/24))
  if(speed>.45&&(this.task==='walk'||this.ball.clone().sub(this.center).dot(dir)<1.05)){
   p.halt={index:0,origin:this.center.clone(),dir,initial:this.motion.clone(),distance:.5*speed*duration,time:0,duration}
  }
  this.stopTrial={initial:.5*p.config.mass*this.speed**2,at:this.count,
   start:this.center.clone(),forward:axis(this.heading),furthest:0,base:{...p.balance},settled:0}
 }
 update(dt){
  if(this.ball.x!==this.last.x||this.ball.z!==this.last.z)this.stopTrial=null
  if(!this.stopTrial){
   this.planner.halt=null
   if(!this.grasp&&this.quiet>=.04&&this.quiet<.04+dt&&this.speed>.6&&
      this.ball.clone().sub(this.center).dot(axis(this.heading))<.95)this.beginStop()
  }
  super.update(dt)
  const a=this.stopTrial
  if(!a||a.done)return
  const p=this.planner
  if(p.halt)this.phase="缓冲制动"
  a.steps=this.count-a.at
  a.distance=this.center.distanceTo(a.start)
  a.furthest=Math.max(a.furthest,this.center.clone().sub(a.start).dot(a.forward))
  a.peak=p.peakForce
  a.jerk=p.jerk
  for(const k of ['positive','negative','collision'])a[k]=p.balance[k]-a.base[k]
  a.settled=!this.active&&this.speed<.01?a.settled+dt:0
  a.done=a.settled>=.12
 }
}
