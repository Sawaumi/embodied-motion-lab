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
  // Turning the shoulder girdle accelerates the two shoulder joints in
  // opposite directions. Let the free arms lag and widen under inertia.
  const spinning=body.task==='walk'&&body.vertical
  const oldSpin=this.spin??0
  const spin=this.spin=oldSpin+((spinning?body.yawRate:0)-oldSpin)*(1-Math.exp(-dt*19))
  const shoulder=.19
  const tangent=sign*shoulder*(spin-oldSpin)/dt
  const radial=shoulder*spin*spin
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
   const effort=clamp(-1.35*lateral+Math.abs(base)*.4+.88*radial,-1.3,5)
   this.angular=angular+dt*(effort/.42-36*spread-8*angular)
   this.spread=clamp(spread+dt*this.angular,-.08,.39)
   this.sideTorque=effort
  }
  const running=body.running??0
  // The ankle travels far behind the knee while the thigh is already
  // advancing. Follow contralateral thigh momentum, not the ankle, in flight.
  const effort=clamp(body.speed/6.5,0,1)
  if(body.vertical){
   const legs=body.pose?.chains
   const scissor=legs?sign*(legs[1].a.z-legs[2].a.z):0
   const speed=(scissor-(this.lastScissor??scissor))/dt
   this.lastScissor=scissor
   this.rate=(this.rate??0)+(clamp(speed,-18,18)-(this.rate??0))*(1-Math.exp(-dt*28))
   const lever=.31+.26*effort
   const mid=-.39+.12*effort
   const omega=Math.PI/(step?.total??.4)
   const rate=lever*this.rate
   const turn=lever*scissor+.056*rate
   const acceleration=omega**2*(mid-q[0])+165*(mid+turn-q[0])+21*(rate-w[0])
   const pump=inertia*acceleration-.67*passive
   command+=running*(pump-command)
  }
  const capacity=8+running*(8+23*effort**2)
  const torque=body.dynamics?clamp(command,-capacity,capacity):clamp(command,-6,6)
  const alpha=(torque+passive)/inertia+tangent/(l+.6*r)
  // A bent elbow shortens the moving lever. It opens on the backswing
  // and closes as the hand is driven up, with compliance at the wrist.
  const folding=spinning?Math.min(1,radial*.24+.58*(body.braking??0)):0
  const flexion=running*(1.38-.18*effort+.38*(q[0]+.34)+.035*w[0])+.58*(1-running)*folding
  const beta=-(.55-.24*running)*alpha-(49+running*169)*(q[1]-.34-flexion)-(9+running*12)*w[1]-9*Math.sin(q[0]+q[1])-base*1.5
  const gamma=-.38*(alpha+beta)-85*q[2]-14*w[2]
  this.torque=torque
  this.work+=Math.abs(torque*w[0])*dt
  this.load+=torque**2*dt
  for(const [i,a,lo,hi] of [[0,alpha,-.63-.81*running,.7+.2*running],[1,beta,.04,1.25+.82*running],[2,gamma,-.32,.32]]){
   w[i]+=a*dt
   if(body.vertical){
    // Dissipate outward energy before the anatomical stop. Travel back
    // toward the comfortable range is unrestricted.
    const band=[.14,.22,.11][i]
    const room=w[i]>0?hi-q[i]:q[i]-lo
    if(room<band){
     const edge=1-clamp(room/band,0,1)
     const rate=Math.max(0,room)*48
     w[i]=Math.sign(w[i])*Math.min(rate,Math.abs(w[i])*Math.exp(-dt*80*edge**2))
    }
   }
   const raw=q[i]+w[i]*dt
   q[i]=clamp(raw,lo,hi)
   if(raw!==q[i])w[i]=0
  }
  const a=link(q[0]),b=link(q[0]+q[1])
  a.x*=sign;b.x*=sign
  const forearm=b.clone()
  if(running){
   // The elbow clears the rib cage while the hand returns inwards.
   const front=clamp((q[0]+1.12)/1.55,0,1)
   a.x+=sign*running*(1-front)*.085
   b.x-=sign*running*(.22+.33*front)
   a.normalize();b.normalize()
  }
  const wrist=new Quaternion().setFromUnitVectors(forearm,b)
  const roll=new Quaternion().setFromAxisAngle(new Vector3(0,0,1),sign*(this.spread??0))
  a.applyQuaternion(roll);b.applyQuaternion(roll)
  const end=a.clone().multiplyScalar(l).addScaledVector(b,r)
  const hand=new Quaternion().setFromEuler(new Euler(-q[0]-q[1]-q[2],0,-1.43*sign,'XYZ'))
  return {a,b,end,bend:running?a.angleTo(b):q[1],hand:hand.premultiply(wrist).premultiply(roll)}
 }
}
