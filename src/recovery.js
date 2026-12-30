import {footFrame,profile,toeBend} from './contact.js'

const clamp=(v,a,b)=>Math.max(a,Math.min(b,v))
const smooth=u=>{const t=clamp(u,0,1);return t*t*(3-2*t)}
const mix=(a,b,t)=>a+(b-a)*t

// Plan one free leg from release until its own next strike. The other
// foot lands in the meantime. Keep the same swing through that exchange.
export function releaseLeg(body,j,axis,duration,rollRate=0){
 const angle=body.angles[j],shape=profile(j,angle)
 const from=body.feet[j].clone()
 const z=from.clone().sub(body.center).dot(axis)+shape.dz
 const speed=Math.max(0,body.motion.dot(axis))
 const L=body.L
 const radius=.986*L
 const start=Math.asin(clamp(z/radius,-.93,.93))
 return {from,angle,axis,speed,start,duration,rollRate,origin:body.center.clone(),radius,
  hip:shape.h+radius*Math.cos(start)}
}

// Swing in polar coordinates about the travelling hip. Fast legs can
// save rotational work by folding the shank. The preferred radius follows
// from the ratio of translational kinetic energy to gravitational work.
export function recoverLeg(body,release,j,phase,end,speed,landing,angle){
 const {from,duration,start,radius,axis:f}=release
 // Keep the take-off frame through the opposite touchdown. A new
 // destination may turn the next step while this leg is already in air.
 const s=body.active
 const correction=landing?smooth((body.elapsed-s.transfer)/s.swing):0
 release.lead??=end
 release.strike??=angle
 end=mix(release.lead,end,correction)
 angle=mix(release.strike,angle,correction)
 const L=body.L,u=phase,w=smooth(u),v=mix(release.speed,speed,w)
 const strike=profile(j,angle)
 const z1=end+strike.dz,finish=Math.asin(clamp(z1/radius,-.8,.8))
 const time=duration*v/L
 const cost=v*v/(9.81*L)
 const fold=1-1/Math.sqrt(1+cost)
 // Match leg angular velocity to the ground at the two contact edges.
 const entering=release.speed*duration/(radius*Math.cos(start))
 const leaving=speed*duration/(radius*Math.cos(finish))
 const arc=16*u*u*(1-u)*(1-u)
 const sweep=mix(start,finish,w)-entering*u*(1-u)**2+leaving*u*u*(1-u)
 const theta=sweep-time*arc*(.215-.12*u)
 // Extension after push-off delays folding. More angular momentum
 // carries the shank behind the thigh slightly longer.
 const peak=.5+.062*cost/(cost+.65)
 const flexPulse=(u/peak)**(3*peak/(1-peak))*((1-u)/(1-peak))**3
 const r=radius*(1-fold*flexPulse)
 const z=r*Math.sin(theta)
 const hip=mix(release.hip,strike.h+radius*Math.cos(finish),w)
 const ankleHeight=hip-r*Math.cos(theta)
 const distance=body.center.clone().sub(release.origin).dot(f)
 const foot=body.feet[j]
 const flex=Math.acos(clamp(r/L,0,1))
 const shank=flex-theta
 const lift=duration*u
 const follow=release.rollRate*lift*Math.exp(-lift/.03)*(1-w)
 const pitch=mix(release.angle,angle,w)+arc*(shank*.72-.17)+follow
 const toes=toeBend(pitch)*(1-smooth(u*5)*smooth((1-u)*6))
 body.angles[j]=pitch
 body.toes[j]=toes
 const frame=footFrame(j,pitch,toes)
 foot.copy(from)
 if(landing)foot.lerp(landing,correction)
 const along=foot.clone().sub(release.origin).dot(f)
 let target=distance+z-frame.dz
 if(landing){
  const remaining=body.active.total-body.elapsed
  const miss=landing.clone().sub(body.center).dot(f)-body.motion.dot(f)*remaining-end
  target+=miss*correction
 }
 foot.addScaledVector(f,target-along)
 foot.y=Math.max(.022*arc,ankleHeight-frame.h)
}
