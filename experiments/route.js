import assert from 'node:assert/strict'
import {Vector3} from 'three'
import {Route} from '../src/route.js'
import {forefoot} from '../src/pivot.js'
import {model,dt} from './xbot.js'

const deg=a=>180*a/Math.PI
const maxBy=(rows,key)=>rows.reduce((a,b)=>a[key]>b[key]?a:b)
const near=(x,y,tol)=>assert(Math.abs(x-y)<=tol,`${x} outside ${y} +/- ${tol}`)

// Look at the solved leg over one full ipsilateral cycle. Measure the
// displacement and cadence from successive landings, not the command.
function cycle(v){
 const c=new Route(model)
 c.walkAt(v)
 const rows=[],land=[]
 for(let i=0;i<1350;i++){
  c.update(dt)
  const s=c.active,p=c.pose,leg=p.chains[1]
  assert(s&&c.feet.every(f=>f.y>=-1e-7))
  if(i<660)continue
  if(c.elapsed>=s.total-1e-7&&(!s.side||land.length)){
   land.push({t:c.time,z:c.feet[s.side].z})
   if(land.length===3)break
  }
  if(!land.length)continue
  if(v===6.5){
   for(const arm of [c.arm,c.right])assert(arm.q[1]<2.07&&Math.abs(arm.q[2])<.32)
   assert(Math.abs(p.t.leftClav.y)>1e-6)
  }
  const wrist=p.t.origins[0].clone().add(p.chains[0].end)
  rows.push({support:c.feet[0].y<1e-7,air:c.normal<.01,run:s.run,
   knee:deg(leg.bend),thigh:deg(Math.atan2(leg.a.z,-leg.a.y)),
   lead:p.freeOrigin.z+p.freeChain.end.z-wrist.z,hand:wrist.y-p.q[1],
   pitch:deg(c.dynamics.chest[0]),toe:c.toes[0]??0})
 }
 assert.equal(land.length,3)
 const period=(land[2].t-land[0].t)/2
 const span=(land[2].z-land[0].z)/2
 near(span/period,v,.018)
 const support=rows.filter(r=>r.support),swing=rows.filter(r=>!r.support)
 const stance=maxBy(support,'knee'),fold=maxBy(swing,'knee'),front=maxBy(swing,'thigh')
 const stats={span,cadence:60/period,knee:fold.knee,thigh:front.thigh,stance:stance.knee,
  hand:maxBy(rows,'hand').hand,lean:maxBy(rows,'pitch').pitch,
  contact:(support.length-1)*dt,flight:rows.filter(r=>r.air).length*dt/2}
 console.log(v,'m/s',Object.entries(stats).map(([k,n])=>k+'='+n.toFixed(3)).join(' '))
 if(v<2){
  assert(rows.every(r=>!r.run&&!r.air))
  assert(stats.contact>period)
 }else{
  assert(rows.every(r=>r.run))
  assert(stats.flight>.065&&stats.flight<.2)
  near(stats.contact+stats.flight,period,dt)
  assert(rows[0].knee>12&&rows[0].knee<30&&stats.stance>35&&stats.stance<52)
  assert(rows.indexOf(fold)<rows.indexOf(front)&&front.knee<fold.knee-10)
  assert(front.thigh>rows[0].thigh+12&&front.lead>.18)
  assert(Math.abs(fold.toe)<.01)
 }
 return stats
}
const [small,slow,walk,brisk,jog,run,sprint]=[.25,.8,1.25,1.75,2.6,4.4,6.5].map(cycle)
assert(small.span<.3&&slow.span>.55&&slow.span>.78*walk.span)
assert(slow.span<walk.span&&walk.span<brisk.span&&brisk.span<.87)
assert(slow.cadence<walk.cadence&&walk.cadence<brisk.cadence)
for(const [s,knee,thigh] of [[jog,93,40],[run,120,50],[sprint,137,61]]){
 near(s.knee,knee,8);near(s.thigh,thigh,7)
}
assert(jog.contact>run.contact&&run.contact>sprint.contact)
assert(jog.hand<.30&&run.hand>jog.hand+.07&&sprint.hand>run.hand+.04)
assert(jog.lean<run.lean&&run.lean<sprint.lean&&sprint.lean<20)

// The same speed can favour different support patterns depending on
// prior momentum, direction change and remaining distance.
{
 const c=new Route(model)
 const choice=(v,context)=>c.gaits.decide(v,{reserve:c.reserve,...context}).run
 assert(choice(2.18,{previous:{run:true}})&&!choice(2.18,{previous:{run:false}}))
 assert(choice(2.28,{})&&!choice(2.28,{remaining:.35}))
}

{
 const c=new Route(model)
 c.walkAt(6.5)
 let peak=0
 for(let i=0;i<2400;i++){
  c.update(dt)
  peak=Math.max(peak,c.speed)
 }
 assert(peak>6.35&&c.speed<peak-1&&c.reserve.left<c.reserve.capacity*.1)
 const left=c.reserve.left
 c.walkAt(1.25)
 for(let i=0;i<900;i++)c.update(dt)
 near(c.speed,1.25,.04)
 assert(c.reserve.left>left+200)
}

// Stop or redirect mid-step. Check the world anchors, the actual
// reconstructed COM, and horizontal momentum throughout each flight.
const results={route:[],stop:[],pace:[],redirect:[]}
function trial(kind,v,t,x,z,urgency=42){
 const c=new Route(model,{urgency})
 if(v)c.walkAt(v)
 else c.navigate(c.center.clone().add(new Vector3(x,0,z)))
 const label=[kind,v,t,x,z,urgency].join('/')
 let peak=0,changes=0,slip=0,reverse=0,turn=0,hip=2,maxRise=0,force=0,footSpeed=0
 const limit=t+Math.max(1680,((v*t*dt+Math.hypot(x,z))/1.05+5)/dt)
 for(let i=0;i<limit;i++){
  if(i===t&&v){
   if(kind==='pace')c.walkAt(z)
   else{
    c.beginStop()
    if(kind==='redirect')c.navigate(c.center.clone().add(new Vector3(x,0,z)))
   }
  }
  const last=c.pose,heading=c.heading,feet=c.feet.map(f=>f.clone()),yaw=c.yaw.slice()
  const before=c.motion.clone(),vy=c.vertical.v
  c.update(dt)
  const p=c.pose,s=c.active
  if(i<t)continue
  assert(c.ankleError<1e-5&&c.feet.every(f=>f.y>=-1e-7),label)
  near(p.com.y,c.vertical.y,1e-5)
  if(s&&c.previous&&s.run!==c.previous.run&&c.elapsed<=dt&&last){
   assert(Math.abs(p.com.y-last.com.y)/dt<1.4,label+' COM at gait exchange')
  }
  if(c.flight){
   assert(c.normal===0&&c.dynamics.contacts.every(o=>o.force.length()<1e-7),label)
   assert(c.feet.every(f=>f.y>0)&&Math.abs(p.com.y-c.vertical.y)<1e-5,label)
   assert(c.motion.distanceTo(before)<1e-6,label)
   near(c.vertical.v,vy-9.81*dt,1e-7)
  }
  for(const [j,contact] of c.dynamics.contacts.entries()){
   const travel=c.feet[j].distanceTo(feet[j])
   if(contact.force.length()>1e-4){
    const swivel=s?.pivot&&s.side!==j
    const drift=swivel?forefoot(c.feet[j],c.yaw[j],s.radius).distanceTo(forefoot(feet[j],yaw[j],s.radius)):travel
    if(swivel)assert(forefoot(c.feet[j],c.yaw[j],s.radius).distanceTo(s.anchor)<1e-7,label)
    slip=Math.max(slip,drift,Math.abs(c.feet[j].y))
   }
   footSpeed=Math.max(footSpeed,travel/dt)
  }
  if(s&&c.previous&&s.run!==c.previous.run&&c.elapsed<=dt)changes++
  if(last)maxRise=Math.max(maxRise,Math.abs(p.q[1]-last.q[1])/dt)
  hip=Math.min(hip,p.q[1])
  peak=Math.max(peak,c.speed)
  turn+=Math.abs(c.heading-heading)
  force=Math.max(force,c.normal)
  reverse+=Math.max(-c.motion.z,0)*dt
  if(!s&&c.speed<.01||kind==='pace'&&i>t+580)break
 }
 const cruise=kind==='pace'
 const gap=cruise?Math.abs(c.motion.z-z):c.goal.distanceTo(c.center)
 assert(cruise||(!c.active&&c.speed<.01),label+' did not settle')
 assert(gap<.04&&slip<1e-6,label+' endpoint or slip '+gap+' '+slip)
 assert(hip>.90&&maxRise<2.0&&force<3.6&&footSpeed<14,
  label+' posture '+JSON.stringify({hip,maxRise,force,footSpeed}))
 if(kind==='route'||kind==='stop'){
  assert(turn<.35&&reverse<.035&&changes<=2,label+' extra turn or reversal')
 }
 const result={gap,slip,peak,changes,hip,force}
 results[kind].push(result)
 return result
}
const full=process.env.ROUTE_SWEEP==='1'
const distances=full?[.15,.5,1,1.5,2,2.5,3,5,7.5,12,15,22,30,40,50]:[1,3,22,50]
for(const d of distances){
 const byPrice={}
 for(const u of full?[0,5,8,20,42,80,130]:[0,42,130])byPrice[u]=trial('route',0,0,0,d,u)
 if(d===1)assert(!byPrice[130].changes&&byPrice[130].peak<2)
 if(d===22){
  console.log('22 m, peak speeds',Object.values(byPrice).map(r=>r.peak.toFixed(2)))
  assert(!byPrice[0].changes&&byPrice[0].peak<1.6)
  assert(byPrice[42].changes===2&&byPrice[42].peak>3.6)
  assert(byPrice[130].peak>byPrice[42].peak+.45)
 }
}
for(const v of full?[.25,.55,.8,1.25,1.75,2.15,2.3,2.6,3.5,4.4,4.6,5.5,6.5]:[.8,2.6,3.5,6.5]){
 for(const t of full?[482,493,506,519,530,541]:[493,530])trial('stop',v,t,0,0)
 for(const z of full?[.55,1.75,2.6,4.6]:[.55,4.6])trial('pace',v,497,0,z)
 for(const [x,z] of full?[[0,-4],[.5,0],[3,4],[1.5,1],[-4,0],[3,-4]]:[[0,-4],[3,4]])trial('redirect',v,503,x,z)
}
for(const [kind,rows] of Object.entries(results)){
 console.log(kind,rows.length,'max error',maxBy(rows,'gap').gap.toFixed(4),kind==='pace'?'m/s':'m',
  'max slip',maxBy(rows,'slip').slip.toFixed(7),'m','min hip',Math.min(...rows.map(r=>r.hip)).toFixed(3),'m')
}
