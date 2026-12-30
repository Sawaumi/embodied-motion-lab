import * as T from 'three'
import {model,dt} from './xbot.js'
import assert from 'node:assert/strict'

import {Whole} from '../src/whole.js'
import {Route} from '../src/route.js'
const unified=process.env.GRASP_ROUTE==='1'

const V=(...a)=>new T.Vector3(...a)
const launch=()=>V(-.23,1.26,4.54)
const withinReach=V(-.18,1.26,.47)
let cases=0,worstGrip=0,worstFoot=0,maxSpeed=0
let peakWrist=0,peakLocal=0,peakContact=0,peakDeviation=0,pivots=0

// Record events from solved poses. No instruction to start, brake, reach,
// close the hand or stop is sent during a trial.
function trial(point,{pace=1.75,change,velocity,drag=false,depleted=false}={}){
 // In the unified run only the deliberately slow control uses a
 // different time price. Randomized positions share the default policy.
 const c=unified?new Route(model,{task:'grasp',urgency:pace===.8?0:42}):
  new Whole(model,{task:'grasp',pace})
 const g=c.grasp
 if(depleted)c.reserve.left=0
 c.ball.copy(change?launch():point)
 const label=JSON.stringify({point,pace,change,velocity,drag,depleted})
 let lastWrist,lastLocal
 let reach,peak=0,cruise=0,rotation=0,progress=0,initialSpread,endSpread
 for(let i=0;i<1800;i++){
  if(change&&i===Math.round(change/dt)){
   if(g.held)g.release()
   c.ball.copy(point)
  }
  g.dragging=drag&&i<120
  if(velocity&&!g.held&&i<450)c.ball.addScaledVector(velocity,dt)
  const last=c.palm,hand=c.pose?.g.hand,heading=c.heading
  const held=g.held,object=c.ball.clone()
  c.update(dt)
  assert(Number.isFinite(c.speed+c.miss+c.pose.q[1]),label)
  if(!held)assert(c.ball.distanceTo(object)<1e-8,'object moved before contact '+label)
  if(g.dragging)assert(!g.held,'drag owns target '+label)
  // The inferred sphere center includes angular motion about the wrist.
  const local=c.pose.t.origins[0].clone().add(c.pose.chains[0].end)
  const wrist=local.clone().applyAxisAngle(V(0,1,0),c.heading).add(c.center)
  if(last){
   maxSpeed=Math.max(maxSpeed,c.palm.distanceTo(last)/dt)
   peakWrist=Math.max(peakWrist,wrist.distanceTo(lastWrist)/dt)
   peakLocal=Math.max(peakLocal,local.distanceTo(lastLocal)/dt)
  }
  if(!held&&g.held)peakContact=Math.max(peakContact,g.contact.relativeSpeed)
  if(c.active?.pivot&&c.elapsed<=dt)pivots++
  lastWrist=wrist;lastLocal=local
  if(hand)assert(hand.angleTo(c.pose.g.hand)<=11*dt+1e-7,'wrist discontinuity '+label)
  rotation+=Math.abs(c.heading-heading)
  peak=Math.max(peak,c.speed)
  worstFoot=Math.max(worstFoot,c.ankleError)
  if(c.engage>.1&&!reach)reach={time:c.time,speed:c.speed,miss:c.miss}
  if(!reach&&Math.abs(c.speed-pace)<.22)cruise+=dt
  if(g.held){
   worstGrip=Math.max(worstGrip,c.miss)
   const rel=c.ball.clone().sub(c.center).applyAxisAngle(V(0,1,0),-c.heading)
   initialSpread??=rel.z
   endSpread=rel.z
   if(held)assert(c.ball.distanceTo(object)<4*dt,'object jump '+label)
   progress=c.center.clone().sub(g.contact.center).dot(g.direction)
  }
  if(g.done&&(!change||c.time>change+dt))break
 }
 assert(g.done&&g.held&&!c.active&&c.speed<.025,'failed to settle '+label)
 assert(g.grip>.98&&endSpread<.21&&c.ball.distanceTo(c.center.clone().setY(c.ball.y))<.42,label)
 assert(rotation<4.6,'unnecessary turn '+label)
 const handAxis=V(-1,0,0).applyQuaternion(c.pose.g.hand)
 const palm=V(0,-1,0).applyQuaternion(c.pose.g.hand)
 peakDeviation=Math.max(peakDeviation,handAxis.angleTo(c.pose.chains[0].b)*180/Math.PI)
 assert(palm.x>.55&&palm.y>.12,'resting palm posture '+label)
 cases++
 return {c,g,reach,peak,cruise,progress,initialSpread,endSpread}
}
const fast=trial(launch()),slow=trial(launch(),{pace:.8})
for(const {c,g,reach,peak,cruise,progress,initialSpread,endSpread} of [fast,slow]){
 const hit=g.contact
 assert(cruise>.65&&reach.miss>.35&&reach.time<hit.time-.2)
 assert(hit.speed>.25&&hit.speed<peak-.12&&progress>.08)
 assert(initialSpread-endSpread>.25&&c.ball.z<hit.position.z-.05)
 console.log('approach',unified?'time price '+c.urgency:g.pace+' m/s',JSON.stringify({steps:c.count,peak,cruise,reach,
  contact:hit.time,speed:hit.speed,advance:progress,pull:initialSpread-endSpread,stop:c.time}))
 const rest=c.ball.clone(),steps=c.count
 for(let i=0;i<240;i++)c.update(dt)
 assert(g.held&&c.count===steps&&rest.distanceTo(c.ball)<.02&&c.speed<.001)
}
assert(fast.peak>1.55&&slow.peak<1.1&&fast.g.contact.time<slow.g.contact.time)
assert.equal(trial(withinReach).c.count,0)
trial(withinReach,{drag:true})
trial(launch(),{depleted:true})
for(const [x,z] of [[.45,0],[0,.8],[0,1.4],[0,-.8],[-.6,.6],[.6,-.5]])
 trial(launch(),{velocity:V(x,0,z)})

const points=[...Array.from({length:18},(_,i)=>[-.23,.3+i*.28]),
 [0,.15],[0,0],[.5,0],[-.8,0],[0,-.55],[0,-3],[2,2],[2,-2],[-2,-2],[-2,2]]
for(const y of [.78,1,1.26,1.6,1.91]){
 for(const [x,z] of points)trial(V(x,y,z))
}
for(const change of [.08,.35,.76,1.3,2.1,2.45,2.65,2.8,2.95,3.35,4.55]){
 for(const point of [[0,1.26,6],[1,1.26,3],[-1.25,.78,4.5],[0,1.91,2],[-.23,1.26,0],[0,1.26,-1],[0,1.26,3.75]])
  trial(V(...point),{change})
}
if(process.env.GRASP_SWEEP){
 let seed=12345678
 const random=()=>((seed=(seed*1664525+1013904223)>>>0)/4294967296)
 for(let i=0;i<300;i++){
  const y=.78+1.13*random(),a=(random()-.5)*6.28,d=.1+random()**2*5.5
  trial(V(d*Math.sin(a),y,d*Math.cos(a)),{pace:.45+random()*1.55})
 }
}
console.log({cases,worstGrip,worstFoot,maxSpeed,peakWrist,peakLocal,peakContact,peakDeviation,pivots})
assert(worstGrip<.004&&worstFoot<.001&&maxSpeed<4.5)
assert(peakDeviation<6&&pivots>0&&peakContact<1.1)
