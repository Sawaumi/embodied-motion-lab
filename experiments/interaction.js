import assert from 'node:assert/strict'
import {Vector3} from 'three'
import {Route} from '../src/route.js'
import {forefoot} from '../src/pivot.js'
import {model,dt} from './xbot.js'

const V=(...v)=>new Vector3(...v),up=V(0,1,0)
const ahead=(c,d)=>c.center.clone().add(V(-.23,1.26,d).applyAxisAngle(up,c.heading))
const wrist=c=>c.pose.t.origins[0].clone().add(c.pose.chains[0].end).applyAxisAngle(up,c.heading).add(c.center)
const show=(...a)=>a.map(x=>x.toFixed(3)).join(' ')
const advance=(c,n)=>{for(let i=0;i<n;i++)c.update(dt)}

// Changing the goal must preserve the actor and the committed contact.
function command(c,fn){
 const before=[c.active,c.reserve,c.arm,c.right,c.time,c.count,c.elapsed,c.reserve.left]
 const p=c.center.clone(),v=c.motion.clone()
 fn()
 const after=[c.active,c.reserve,c.arm,c.right,c.time,c.count,c.elapsed,c.reserve.left]
 before.forEach((item,i)=>assert.equal(item,after[i]))
 assert(p.equals(c.center)&&v.equals(c.motion))
}

let maxSlip=0
function tick(c){
 const feet=c.feet.map(p=>p.clone()),yaw=c.yaw.slice(),v=c.motion.clone(),vy=c.vertical.v
 c.update(dt)
 if(c.flight){
  assert(c.normal===0&&c.dynamics.contacts.every(k=>k.force.length()<1e-7))
  assert(c.motion.distanceTo(v)<1e-7&&Math.abs(c.vertical.v-vy+9.81*dt)<1e-7)
  assert(c.feet.every(p=>p.y>0))
 }
 for(const [j,k] of c.dynamics.contacts.entries()){
  if(k.force.length()<1e-4)continue
  const s=c.active,pivot=s?.pivot&&s.side!==j
  const drift=pivot?forefoot(c.feet[j],c.yaw[j],s.radius).distanceTo(forefoot(feet[j],yaw[j],s.radius)):
   c.feet[j].distanceTo(feet[j])
  maxSlip=Math.max(maxSlip,drift)
  assert(drift<1e-6&&Math.abs(c.feet[j].y)<1e-6)
 }
}

// A stationary sphere is the only instruction. Record transitions in
// the solution instead of issuing a schedule of approach / reach / stop.
function intercept(distance,{urgency=42,tired=false,reverse=false,kind='grasp',initial=0,height=1.26}={}){
 const c=new Route(model,{urgency})
 if(initial){c.walkAt(initial);advance(c,660)}
 if(tired)c.reserve.left=0
 let point=ahead(c,distance).setY(height)
 command(c,()=>c.approach(point,kind))
 const g=c.grasp,start=c.time,touch=kind==='touch'
 let peak=0,air=0,walkAfterRun=false,reach,hit,turn=0,pivots=0,moved=false
 for(let i=0;i<2800;i++){
  if(reverse&&!moved&&c.center.z>7.2&&c.flight){
   point=ahead(c,-9)
   command(c,()=>c.approach(point))
   moved=true
  }
  const before=c.heading,step=c.active,held=g.held
  tick(c)
  if(!held)assert(c.ball.distanceTo(point)<1e-7,'object moved before attachment')
  peak=Math.max(peak,c.speed)
  if(c.flight)air++
  else if(air&&c.active&&!c.active.run)walkAfterRun=true
  if(step!==c.active&&c.active?.pivot){
   pivots++
   assert(c.speed<1.1)
  }
  turn+=Math.abs(c.heading-before)
  if(!reach&&c.engage>.1)reach={time:c.time,speed:c.speed,gap:c.center.clone().setY(point.y).distanceTo(point)}
  if(touch){
   assert(!g.held&&!g.done)
   if(c.touched&&!hit)hit={time:c.time,speed:c.speed,center:c.center.clone()}
   if(hit&&!c.active&&c.speed<.01&&c.engage<.01)break
  }else{
   if(g.held)assert(c.miss<.004&&g.contact.relativeSpeed<1.1)
   if(g.done){hit=g.contact;break}
  }
 }
 assert(hit&&reach&&reach.time+.2<hit.time,'no anticipatory reach or no contact')
 assert(!c.active&&c.speed<.025)
 if(touch)assert(c.touched&&c.engage<.01&&!g.held)
 else assert(g.done&&g.held&&g.grip>.98&&c.ball.distanceTo(c.center.clone().setY(c.ball.y))<.42)
 const follow=c.center.clone().sub(hit.center).dot(g.direction)
 if(distance===.5)assert.equal(c.count,0)
 else{
  assert(reach.gap>.8&&reach.speed>hit.speed&&hit.speed>.2&&follow>.05)
  if(air)assert(walkAfterRun&&reach.speed<peak-.5)
 }
 if(reverse||initial){
  assert((!reverse||moved)&&pivots>0&&Math.abs(turn-Math.PI)<.55)
  assert(reach.speed<2,'premature reach before a controllable interception')
 }
 const label=[kind,distance+'m',height+'m high','price='+urgency,tired?'depleted':'',reverse?'reverse':'',initial?'from sprint':''].filter(Boolean).join(' ')
 console.log(label,'steps',c.count,'air ticks',air,'peak / reach t / hit t / hit v / follow / end t',
  show(peak,reach.time-start,hit.time-start,hit.speed,follow,c.time-start))
 return {c,peak,air}
}
intercept(.5)
const quick=intercept(4.5)
assert(quick.peak>1.5&&quick.air===0)
const easy=intercept(18,{urgency:0})
const normal=intercept(18)
const urgent=intercept(18,{urgency:130})
const tired=intercept(18,{urgency:130,tired:true})
assert(!easy.air&&normal.air>40&&urgent.peak>normal.peak+.5&&tired.peak<urgent.peak-.5)
assert(easy.c.time>normal.c.time&&normal.c.time>urgent.c.time)
intercept(15)
intercept(22)
for(const d of [15,18])intercept(d,{urgency:130,height:1.65})
intercept(18,{reverse:true})
intercept(18,{kind:'touch'})
for(const d of [-10,.3,1,3])intercept(d,{initial:6.5})
// A target just inside the braking envelope can require an oblique
// backstep. Check every solver frame across the change in support.
{
 const c=new Route(model)
 c.walkAt(6.5)
 advance(c,620)
 command(c,()=>c.approach(ahead(c,5.1)))
 let maxRise=0
 for(let i=0;i<1200&&!c.grasp.done;i++){
  const hip=c.pose.q[1]
  tick(c)
  maxRise=Math.max(maxRise,Math.abs(c.pose.q[1]-hip)/dt)
 }
 assert(c.grasp.done&&maxRise<2,'backstep hip speed '+maxRise)
 console.log('sprint to oblique backstep, max hip speed',maxRise)
}
console.log('max loaded anchor slip (m)',maxSlip)

// A cancelled reach previously snapped the wrist back to the spring
// saved by an earlier walk. Measure a physical wrist, not the UI marker.
{
 const c=new Route(model)
 advance(c,60)
 c.approach(ahead(c,4.5))
 for(let i=0;i<600&&c.engage<.88;i++)c.update(dt)
 assert(c.engage>.87&&!c.grasp.held)
 command(c,()=>c.navigate(ahead(c,5)))
 let peak=0
 for(let i=0;i<110;i++){
  const p=wrist(c)
  c.update(dt)
  peak=Math.max(peak,p.distanceTo(wrist(c))/dt)
 }
 assert(c.engage<.002&&peak<4.5)
 console.log('cancelled reach, peak wrist speed',peak)
}

// A carried sphere remains in hand through a new velocity request and
// braking. The waypoint may change without becoming the ball position.
{
 const c=normal.c,g=c.grasp,offset=g.offset.clone()
 command(c,()=>c.walkAt(4.4))
 let air=0
 for(let i=0;i<870;i++){
  if(i===480){
   assert(c.speed>4&&!g.done)
   command(c,()=>c.beginStop())
  }
  tick(c)
  if(c.flight)air++
  assert(g.held&&c.grasp===g&&c.miss<.004&&offset.equals(g.offset))
 }
 assert(air>0&&g.done&&!c.stop&&c.brakeDistance>2)
 console.log('carried through run and stop',c.brakeDistance)
}

function push(c,delta){
 const origin=c.center.clone(),count=c.count,brake=c.brakeDistance
 c.motion.z+=delta
 let recovered=false,offset=0,margin
 for(let i=0;i<400;i++){
  tick(c)
  if(i===0)margin=c.balance.margin
  if(c.active?.catchStep)recovered=true
  offset=Math.max(offset,c.load.distanceTo(origin))
  if(c.grasp)assert(c.grasp.held&&c.miss<.004)
 }
 const steps=c.count-count
 assert(!c.active&&c.speed<.01&&origin.distanceTo(c.center)<.01)
 assert.equal(c.brakeDistance,brake)
 if(delta<.2)assert(margin>0&&!recovered&&steps===0&&offset>.02)
 else assert(margin<0&&recovered&&steps>0)
 console.log('push',delta,'step count',steps,'capture margin / pressure travel',show(margin,offset))
}
for(const c of [new Route(model),quick.c,normal.c]){
 advance(c,120)
 push(c,.15)
 push(c,.85)
}

// Stress several phases of a sprint separately from long approaches.
// When a ball appears inside the stopping envelope a backstep is valid.
// Check actual support, pose continuity and the final grip in either case.
if(process.env.INTERACTION_SWEEP==='1'){
 let cases=0,hipPeak=0,armPeak=0,turnPeak=0,maxRelative=0
 function check(d,height,angle,price,kind='grasp',phase=null){
  const label=[d,height,angle,price,kind,phase].join('/')
  const c=new Route(model,{urgency:price})
  if(phase!=null){c.walkAt(6.5);advance(c,620+phase)}
  const p=V(-.23,height,d).applyAxisAngle(up,angle).add(c.center)
  command(c,()=>c.approach(p,kind))
  let turn=0,hand,peak=0,hip=c.pose?.q[1]
  for(let i=0;i<(13+1.3*d)/dt;i++){
   const yaw=c.heading
   tick(c)
   turn+=Math.abs(c.heading-yaw)
   if(hip!=null)peak=Math.max(peak,Math.abs(c.pose.q[1]-hip)/dt)
   hip=c.pose.q[1]
   const g=c.grasp,w=wrist(c)
   if(!g.held){
    assert(c.ball.distanceTo(p)<1e-8,label)
    if(hand&&c.engage>.35)armPeak=Math.max(armPeak,hand.distanceTo(w)/dt)
   }
   hand=w
   if(kind==='touch'){
    assert(!g.held,label)
    if(c.touched&&c.engage<.01&&!c.active&&c.speed<.01)break
   }else if(g.done)break
  }
  const g=c.grasp
  assert(!c.active&&c.speed<.025&&Number.isFinite(c.miss),label)
  if(kind==='touch')assert(c.touched&&c.engage<.01,label)
  else{
   assert(g.held&&g.done&&c.miss<.004,label)
   if(phase==null&&d>6)assert(g.contact.speed>.1,label+' caught after stopping')
   maxRelative=Math.max(maxRelative,g.contact.relativeSpeed)
  }
  assert(peak<2&&turn<4.8,label+' hip speed / turn '+show(peak,turn))
  hipPeak=Math.max(hipPeak,peak)
  turnPeak=Math.max(turnPeak,turn)
  cases++
 }
 for(const d of [6,10,15,18,22,30,50])for(const h of [.78,1,1.26,1.65,1.91])
  for(const price of [0,42,130])check(d,h,0,price)
 for(const d of [4.5,18])for(const h of [.78,1.26,1.91])for(const a of [-2.7,0,1.5])
  for(const price of [0,42,130])check(d,h,a,price,'touch')
 for(const d of [.2,2,5.1,6,8,18])for(const h of [.78,1.26,1.91])for(const a of [-2.5,-1.2,0,.7])
  for(const phase of [0,14,27])check(d,h,a,42,'grasp',phase)
 console.log({cases,maxSlip,hipPeak,armPeak,turnPeak,maxRelative})
 assert.equal(cases,375)
 // These bounds cover acquisition only. A free hand in a sprint
 // can move faster simply because of the athlete's forward velocity.
 assert(armPeak<4.5&&maxRelative<1.1)
}
