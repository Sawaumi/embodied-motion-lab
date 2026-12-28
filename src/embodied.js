import {Vector3} from 'three'
import {Pursuit} from './controller.js'
import {FreeArm} from './free-arm.js'
import {reachLimit,swingWork} from './momentum.js'

const clamp=(x,l,h)=>Math.max(l,Math.min(h,x))
const axis=y=>new Vector3(Math.sin(y),0,Math.cos(y))

// Finite horizon quadratic control in the sagittal plane. For each contact
// schedule eliminate acceleration backwards, then roll the policy forward.
// State is [x,v]. p=x-ha/g is the pressure required by the LIPM.
export function predict({v,pace,gap,contacts,limit,height,halt}){
 const closing=halt?pace:pace+clamp(gap/.85,-.5,.86)
 const h=height/9.81,dt=.05,b=.5*dt*dt,N=30
 const rows=[]
 let k=0
 for(let i=0;i<N;i++){
  const t=i*dt
  while(k+1<contacts.length&&contacts[k+1].t<=t+1e-8)k++
  const c=contacts[k],prev=contacts[Math.max(0,k-1)]
  const u=clamp((t-c.t)/c.transfer,0,1)
  const next=contacts[k+1]??c
  const progress=clamp((t-c.t-c.transfer)/Math.max(.1,next.t-c.t-c.transfer),0,1)
  const p=prev.x+(c.x-prev.x)*u+.038+clamp(next.x-c.x,0,.68)*(.013+.18*progress+.18*(1-u))
  const lo=(u<1?Math.min(prev.x,c.x):c.x)-.06
  const hi=(u<1?Math.max(prev.x,c.x):c.x)+.14
  const goal=gap+pace*t
  rows.push({p,lo,hi,goal})
 }
 const end=halt?contacts.at(-1).x+.04:gap+pace*N*dt
 let A=50,B=0,C=15,D=-50*end,E=-15*pace
 for(let i=N-1;i>=0;i--){
  const r=rows[i],P=120,R=.15+P*h*h
  const m=A*b+B*dt,n=B*b+C*dt
  const H=R+b*m+dt*n
  const x=m-P*h,y=n+dt*m,z=b*D+dt*E+P*h*r.p
  r.l=-x/H;r.m=-y/H;r.n=-z/H
  const track=halt?2:8
  C+=2*dt*B+dt*dt*A+3-y*y/H
  B+=dt*A-x*y/H
  A+=P+track-x*x/H
  E+=dt*D-3*closing-y*z/H
  D+=-P*r.p-track*r.goal-x*z/H
 }
 let x=0,cost=0,first,violation=0
 for(const r of rows){
  const a=clamp(r.l*x+r.m*v+r.n,-limit,limit)
  first??=a
  const p=x-h*a,miss=Math.max(0,r.lo-p,p-r.hi)
  violation+=miss*miss*dt
  cost+=dt*(120*miss**2+8*(x-r.goal)**2+3*(v-closing)**2+.15*a*a)
  x+=v*dt+b*a;v+=a*dt
 }
 return {first,cost:cost+12*(x-end)**2+4*(v-pace)**2,violation,x,v}
}

export class Embodied extends Pursuit{
 constructor(model,options={}){
  super(model,options)
  this.arm=new FreeArm()
  this.planner.control=(s,t)=>this.control(s,t)
 }
 inputs(dir){
  const cfg=this.planner.config
  const v=this.motion?.dot(dir)??0
  const pace=this.planner.halt?0:clamp(this.velocity.dot(dir),0,2.25)
  const gap=this.ball.clone().sub(this.center).dot(dir)-.46
  return {v,pace,gap,halt:!!this.planner.halt,height:cfg.height,limit:Math.min(cfg.force/cfg.mass,cfg.mu*9.81)}
 }
 schedule(step,dir,delay=0){
  const project=p=>p.clone().sub(this.center).dot(dir)
  const plant=project(step.state.feet[1-step.side])
  const start=project(step.from)
  const contacts=[{t:-1,x:start,transfer:.1},{t:-delay,x:plant,transfer:step.transfer}]
  let t=step.total-delay,x=project(step.to)
  const cfg=this.planner.config,halt=this.planner.halt
  const goal=halt?halt.origin.clone().sub(this.center).dot(dir)+halt.distance:0
  for(let i=0;i<4;i++){
   contacts.push({t,x,transfer:.10})
   const next=halt?clamp(goal-x,0,reachLimit(cfg)):step.span
   if(halt&&next<.06)break
   x+=next;t+=step.total
  }
  // Terminal support should be close to the end of the horizon.
  while(contacts.length>3&&contacts.at(-1).t>1.55)contacts.pop()
  return contacts
 }
 propose(state,continuing,look=0){
  let s=super.propose(state,continuing,look)
  if(look)return s
  const dir=axis(state.heading),input=this.inputs(dir),cfg=this.planner.config
  const feet=state.feet.map(p=>p.clone().sub(this.center).dot(dir))
  const xi=input.v*Math.sqrt(input.height/9.81)
  const margin=xi-Math.max(...feet)-.14
  const hold=predict({...input,contacts:[{t:0,x:clamp(xi,Math.min(...feet),Math.max(...feet)),transfer:.1}]})
  if(!s&&!input.halt&&margin>.025&&input.v>.35){
   const side=feet[0]<feet[1]?0:1
   s=this.planner.choose(this,{state,continuing:true,look:0,bearing:0,side,other:1-side,
    facing:state.heading,closing:false,brake:true,capture:margin,base:state.feet[0].clone().lerp(state.feet[1],.5)})
  }
  this.decision={margin,hold}
  this.launch=null
  // While the ball moves away, shift pressure toward the heels. Wait for
  // the extrapolated COM to reach the front of the support before lifting.
  if(!continuing&&!this.stopTrial&&input.v>-.03&&input.v<.45&&input.pace>.15&&
     input.gap>.04&&margin<-.012&&Math.abs(this.velocity.dot(axis(state.heading+Math.PI/2)))<.18){
   const heel=Math.min(...feet)-.055
   this.launch=clamp(-heel*9.81/input.height,0,input.limit)
   if(this.launch>.2)return null
   this.launch=null
  }
  if(!s||s.turn||s.closing||s.span<.12||Math.abs(s.next.heading-state.heading)>.15||
     (!input.halt&&input.pace<.35))return s
  let best
  for(const dl of [-.055,0,.04])for(const ticks of [-3,0,3]){
   const total=s.total+ticks/120,span=clamp(s.span+dl,.1,reachLimit(cfg))
   const to=s.to.clone().addScaledVector(dir,span-s.span)
   const length=to.distanceTo(s.from),swing=total-s.transfer
   if(length>5.25*total||swing<.15)continue
   const step={...s,total,span,to,swing,length}
   const contacts=this.schedule(step,dir)
   const plan=predict({...input,contacts})
   const work=swingWork(length,span,swing,cfg)
   const cost=plan.cost+16*(span/total-s.span/s.total)**2+cfg.leg*(work.drive+cfg.braking*work.brake)*.002
   if(!best||cost<best.cost)best={step,plan,work,cost}
  }
  if(!best)return s
  if(!continuing&&!input.halt&&Math.abs(input.gap)<.09&&margin<=0&&
     input.pace<.5&&hold.cost<best.cost)return null
  const step=best.step
  step.next.feet[step.side]=step.to
  step.work=best.work
  step.plan=best.plan
  this.decision.plan=best.plan
  return step
 }
 constrain(s,t,dir,a){
  if(!s)return a
  const x=this.center.clone().sub(s.state.feet[1-s.side]).dot(dir)
  const y=t<s.transfer?this.center.clone().sub(s.from).dot(dir):x
  const w2=9.81/this.planner.config.height
  const possible=clamp(a,(Math.min(x,y)-.14)*w2,(Math.max(x,y)+.06)*w2)
  const gap=this.ball.clone().sub(this.center).dot(dir)-.46
  return a+clamp(1-Math.abs(gap)*6,0,.94)*(possible-a)
 }
 update(dt){
  super.update(dt)
  if(!this.active&&this.launch){
   this.phase='移压起步'
   this.load.copy(this.center).addScaledVector(axis(this.heading),-this.launch*this.planner.config.height/9.81)
  }
 }
 control(s,t){
  if(!s)return this.launch
  if(!s.plan)return null
  const dir=axis(this.heading)
  const input=this.inputs(dir)
  if(input.halt!==!!s.brake||!input.halt&&input.pace<.35)return null
  const contacts=this.schedule(s,dir,t)
  return predict({...input,contacts}).first
 }
}
