import {swingWork} from './momentum.js'

export const topSpeed=6.5,forceRate=54
const g=9.81
const clamp=(x,l,h)=>Math.min(h,Math.max(l,x))

// Compare periodic contacts in dimensionless units. The two families
// differ in support topology. No transition velocity is prescribed.
export class GaitChoice{
 constructor(config){
  this.config=config
  this.cache=new Map()
 }
 candidates(speed){
  const key=Math.round(speed*100)
  if(this.cache.has(key))return this.cache.get(key)
  const c=this.config,L=c.length,m=c.mass,v=Math.max(.12,key/100)
  const pendulum=Math.sqrt(L/g)
  const pair={}
  for(const run of [false,true]){
   let best
   for(let ticks=run?24:38;ticks<=(run?53:122);ticks++){
    const period=ticks/120,span=v*period
    const overlap=run?0:Math.round(120*clamp(.113*period**2/pendulum,.055,.36*period))/120
    const cadence=period/pendulum
    // Comfortable excursions compete with the cost of fast reversals.
    // Very long steps additionally load the leading knee at transfer.
    const comfort=run?((cadence-1.20)/.245)**2:
     ((span/L-.81)/.213)**2*v*v/(v*v+.38**2)+((cadence-1.82)/.92)**2
    for(let air=run?2:0;air<=(run?Math.floor(.57*ticks):0);air+=1){
     const flight=air/120,contact=period-flight
     const sweep=v*contact/L
     const peak=run?Math.PI*period/(2*contact):1+.28*sweep
     const support=run?((contact/pendulum-.89)/.31)**2+
       .47*(sweep/.815)**10+.095*(peak-1.75)**2:
       .13*(span/(.88*L))**8+.09*(.50/period)**6
     const spring=run?1.00+(.83/v)**2+.24*(span/(1.55*L))**5+.13*(flight/.12)**2:0
     const base=comfort+support+spring
     if(best&&base>=best.cost)continue
     // Swing energy and braking are evaluated on the same mechanical
     // model as execution. Elastic recoil only offsets vertical work.
     const swing=period+flight-overlap
     const work=swingWork(2*span,v*swing,swing,c)
     const swingJ=work.drive+c.braking*work.brake
     const rebound=run?.38*m*g*(.045+g*flight**2/8):0
     const cost=base+.32*swingJ/(m*g*L)+.012*work.load
     if(!best||cost<best.cost)best={run,period,flight,contact,overlap,swing,span,speed:v,
      cost,comfort,support,spring,peak,watts:(swingJ+rebound)/period,work}
    }
   }
   pair[run?'run':'walk']=best
  }
  for(const q of [pair.walk,pair.run]){
   // One acceleration and one braking arc per shoulder per step.
   // Approximate the arc from the speed-scaled shoulder response. The
   // loaded arm reverses faster than a passive pendulum in a sprint.
   const amplitude=q.run?.15+.16*v:.54*q.span
   const peakRate=Math.PI*amplitude/q.period
   q.demandW=q.watts+.32*peakRate**2*(1+c.braking)/q.period
  }
  this.cache.set(key,pair)
  return pair
 }
 // The leg resists shear in proportion to the load it carries, up to
 // an eccentric force ceiling. Both caps are accelerations in m/s².
 brakingCapacity(normal=1){
  const {force,mass,mu}=this.config
  return Math.min(normal*g*mu,normal*.91*force/mass,2.4*force/mass)
 }
 // Integrate v / a(v) for each kind of arrival. Normal load averages one
 // over a stride. Sample the same stance impulse as the dynamic solver
 // to include the peak-force limit on short, heavily loaded contacts.
 stoppingCurve(urgent=false){
  const key=urgent?'emergency':'approach'
  if(this[key])return this[key]
  const curve=[0]
  for(let i=1;i<=topSpeed*10;i++){
   const {run,walk}=this.candidates(i/10)
   const q=run.cost<walk.cost?run:walk
   const duty=q.contact/q.period
   let capacity=0
   for(let k=0;k<16;k++){
    const normal=q.run?1.125*(1-((k+.5)/8-1)**8)/duty:1
    capacity+=this.brakingCapacity(normal)*duty/16
   }
   const decel=capacity*(urgent?1:.66)
   const response=urgent?0:.18
   curve.push(curve[i-1]+.1*(response+(i-.5)/10/Math.max(.01,decel)))
  }
  this[key]=curve
  return curve
 }
 stopDistance(speed,urgent=false){
  const d=this.stoppingCurve(urgent),x=clamp(speed*10,0,d.length-1)
  const i=Math.min(Math.floor(x),d.length-2)
  return d[i]+(x-i)*(d[i+1]-d[i])
 }
 approachSpeed(distance){
  const d=this.stoppingCurve()
  let lo=0,hi=d.length-1
  if(distance>=d[hi])return topSpeed
  while(hi-lo>1){
   const mid=(lo+hi)>>1
   if(d[mid]<distance)lo=mid
   else hi=mid
  }
  return (lo+(distance-d[lo])/(d[hi]-d[lo]))/10
 }
 // Reserve for a few upcoming contacts. A speed request remains live
 // while a fatigued runner recovers, but never replenishes the tank.
 affordable(request,reserve){
  const watts=reserve.available(1.55)
  let v=request
  while(v>.25){
   const q=this.decide(v,{reserve})
   if(q.demandW<=watts)return v
   v=Math.round((v-.1)*100)/100
  }
  return .25
 }
 decide(speed,{previous,reserve,remaining=Infinity,turn=0}){
  const pair=this.candidates(speed)
  const budget=reserve.available(.65)
  const score=q=>{
   const debt=Math.max(0,q.demandW/budget-.72)
   const change=previous&&previous.run!==q.run?.16:0
   const agility=q.run?.45*turn**2+.22*q.span/Math.max(.2,remaining):0
   return q.cost+2*debt**2+change+agility
  }
  const walking=score(pair.walk),running=score(pair.run)
  return {...(running<walking?pair.run:pair.walk),walking,running}
 }
}
