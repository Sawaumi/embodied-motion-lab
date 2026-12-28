import {swingProgress} from './contact.js'
import {Vector3,Quaternion,Euler} from 'three'
const clamp=(x,l,h)=>Math.max(l,Math.min(h,x))
const link=q=>new Vector3(.14,-Math.cos(q),Math.sin(q)).normalize()

// Sagittal reduced arm. Only the shoulder can receive an active torque.
// Forearm and wrist coordinates are relative to their moving parents.
export class FreeArm{
 constructor(){
  this.q=[-.08,.29,0]
  this.w=[0,0,0]
  this.drive=0
  this.work=0
  this.load=0
 }
 step(body,dt,sign=1){
  const [l,r]=body.model.lengths[0],q=this.q,w=this.w
  const f=new Vector3(Math.sin(body.heading),0,Math.cos(body.heading))
  const separation=sign*body.feet[0].clone().sub(body.feet[1]).dot(f)
  let rate=(separation-(this.last??separation))/dt
  const step=body.active
  if(step&&!body.dynamics){
   // Estimate leg momentum over the shoulder response time, including
   // the upcoming swing during the double-support interval.
   const u=clamp((body.elapsed+.14-step.transfer)/step.swing,0,1)
   const travel=step.to.clone().sub(body.feet[step.side]).dot(f)
   const remaining=step.to.clone().sub(step.from).dot(f)*(1-swingProgress(u))
   rate=(step.side?-1:1)*(travel-remaining)/.14
  }
  this.last=separation
  // Leg yaw momentum proxy: opposite lateral moment arms, leg COM
  // travelling a fraction of the foot speed. Reject the swing-rate spikes.
  const prior=this.drive
  if(body.dynamics)this.drive+=(clamp(rate,-8,8)-prior)*(1-Math.exp(-52*dt))
  else this.drive+=(clamp(rate,-4,4)-prior)*(1-Math.exp(-9*dt))
  const inertia=2.1*l*l/3+1.4*((l+.45*r)**2+r*r/12)
  const g=9.81,base=body.planner.acc.dot(f)
  const passive=-g*(2.1*.45*l+1.4*(l+.45*r))*Math.sin(q[0])-1.2*w[0]
    -base*(2.1*.45*l+1.4*(l+.45*r))*Math.cos(q[0])
  // Minimize squared residual yaw momentum and normalized shoulder effort
  // over a short response window. Distal active torque is identically zero.
  const window=.14,lever=.19*(2.1*.45*l+1.4*(l+.45*r))
  const residual=.105*10*.36*this.drive-lever*(w[0]+window*passive/inertia)
  const gain=lever*window/inertia
  const balance=residual*gain/(gain*gain+.012)
  let command=balance
  if(body.dynamics){
   // Impulse and its integral come from measured motion, including a
   // redirected swing. A stalled leg supplies no periodic excitation.
   // Leg leverage varies with excursion, while the actual leg impulse
   // continues to drive the direction and timing of the shoulder.
   const excursion=Math.abs(separation)/body.L
   const ratio=.45-.10*Math.max(0,1-excursion/.75)**2
   const remaining=step?sign*step.to.clone().sub(body.feet[step.side]).dot(f)*(step.side?-1:1):0
   const forecast=step?remaining/Math.max(.1,step.total-body.elapsed):0
   const impulse=ratio*(this.drive-prior)/dt
   const weight=step?clamp((.295/step.swing)**3,0,1):0
   const mismatch=ratio*(weight*forecast+(1-weight)*this.drive)-w[0]
   const offset=ratio*(separation+.09*forecast)-q[0]-.09
   command=inertia*( .09*impulse+14*mismatch+68*offset)-.65*passive
   const lateral=sign*body.planner.acc.dot(new Vector3(f.z,0,-f.x))
   const spread=this.spread??0,angular=this.angular??0
   const effort=clamp(-1.35*lateral+Math.abs(base)*.4,-1.3,5)
   this.angular=angular+dt*(effort/.42-36*spread-8*angular)
   this.spread=clamp(spread+dt*this.angular,-.08,.39)
   this.sideTorque=effort
  }
  const torque=body.dynamics?clamp(command,-8,8):clamp(command,-6,6)
  const alpha=(torque+passive)/inertia
  const beta=-.55*alpha-49*(q[1]-.34)-9*w[1]-9*Math.sin(q[0]+q[1])-base*1.5
  const gamma=-.38*(alpha+beta)-85*q[2]-14*w[2]
  this.torque=torque
  this.work+=Math.abs(torque*w[0])*dt
  this.load+=torque**2*dt
  for(const [i,a,lo,hi] of [[0,alpha,-.63,.7],[1,beta,.04,1.25],[2,gamma,-.32,.32]]){
   w[i]+=a*dt
   const raw=q[i]+w[i]*dt
   q[i]=clamp(raw,lo,hi)
   if(raw!==q[i])w[i]=0
  }
  const a=link(q[0]),b=link(q[0]+q[1])
  a.x*=sign;b.x*=sign
  const roll=new Quaternion().setFromAxisAngle(new Vector3(0,0,1),sign*(this.spread??0))
  a.applyQuaternion(roll);b.applyQuaternion(roll)
  const end=a.clone().multiplyScalar(l).addScaledVector(b,r)
  const hand=new Quaternion().setFromEuler(new Euler(-q[0]-q[1]-q[2],0,-1.43*sign,'XYZ'))
  return {a,b,end,bend:q[1],hand:hand.premultiply(roll)}
 }
}
