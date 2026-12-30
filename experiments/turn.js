import assert from 'node:assert/strict'
import {Vector3} from 'three'
import {Route} from '../src/route.js'
import {forefoot} from '../src/pivot.js'
import {solePoint} from '../src/balance.js'
import {model,dt} from './xbot.js'

const rad=Math.PI/180
const axis=a=>new Vector3(Math.sin(a),0,Math.cos(a))
const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a))
const range=(rows,key)=>[Math.min(...rows.map(r=>r[key])),Math.max(...rows.map(r=>r[key]))].map(x=>x.toFixed(3)).join('–')
const full=process.env.TURN_SWEEP==='1'
const phases=process.env.TURN_PHASES==='1'
const shared=new Route(model).gaits
function moving(v,ticks,options){
 const c=new Route(model,options)
 if(!options)c.gaits=shared
 if(v)c.walkAt(v)
 for(let i=0;i<ticks;i++)c.update(dt)
 return c
}

// Count a new footfall only at touchdown. A swivel, a continuing
// support and a new plan for the same airborne foot are not new steps.
function measure(c,angle,kind='route',interrupt=null){
 const base=c.center.clone(),start=c.time,heading=c.heading,initial=c.speed
 const label=[kind,initial.toFixed(2),Math.round(start/dt),angle].join('/')
 const target=heading+angle*rad
 const goal=base.clone().addScaledVector(axis(target),4)
 if(kind==='route')c.navigate(goal,{pace:1.75})
 else if(kind==='place')c.beginStop({facing:target})
 else c.beginStop({side:kind==='side'})
 const direction=c.facing??target
 const turn=wrap(direction-heading),split=Math.abs(turn)
 let head,chest,hips,first,aligned,turnSteps,exit,stop,redirect
 let low=2,rise=0,peak=0,spin=0,slip=0,pivotGap=0,steps=0,travel=0,bank=0,lean=0,separation=0,arm=0,clearance=1
 for(let tick=0;tick<1300;tick++){
  if(interrupt&&tick===interrupt.tick)interrupt.send(c)
  const p=c.pose,h=c.heading,feet=c.feet.map(f=>f.clone()),yaw=c.yaw.slice()
  const before=c.motion.clone(),commit=c.active,side=commit?.side
  c.update(dt)
  const s=c.active,t=c.time-start
  if(!tick&&commit&&commit===s)assert.equal(s.side,side)
  if(s&&c.elapsed>=s.total-1e-7)steps++
  const rotated=Math.abs(c.heading-heading)
  const hipYaw=c.heading+c.pose.q[4]
  const headYaw=c.heading+c.pose.gaze[0]
  if(!head&&Math.abs(headYaw-heading)>4*rad)head=t
  if(!chest&&Math.abs(c.heading+c.dynamics.chest[1]-heading)>4*rad)chest=t
  if(!hips&&Math.abs(hipYaw-heading)>4*rad)hips=t
  if(!first&&rotated>10*rad)first=t
  const progress=split>Math.PI-.10?rotated:(c.heading-heading)*Math.sign(turn)
  if(!aligned&&progress>=split*.90){
   aligned=t
   turnSteps=steps+(s&&c.elapsed<s.total-1e-7?1:0)
  }
  if(!stop&&c.speed<.06)stop=t
  if(!exit&&c.motion.dot(axis(direction))>.60)exit=t
  if(interrupt&&tick===interrupt.tick)redirect=s?.next.heading
  spin+=Math.abs(c.heading-h)
  peak=Math.max(peak,Math.abs(c.heading-h)/dt)
  rise=Math.max(rise,Math.abs(p.q[1]-c.pose.q[1])/dt)
  low=Math.min(low,c.pose.q[1])
  travel=Math.max(travel,base.distanceTo(c.center))
  if(t<1.7){
   bank=Math.max(bank,Math.abs(c.dynamics.chest[2]))
   lean=Math.min(lean,c.dynamics.chest[0])
   separation=Math.max(separation,Math.abs(c.pose.gaze[0]-c.pose.q[4]))
   arm=Math.max(arm,c.arm.q[1],c.right.q[1])
   if(c.feet.every(f=>f.y<.04)){
    for(const a of [-.025,.04,.10,.155])for(const b of [-.025,.04,.10,.155]){
     const left=c.feet[1].clone().addScaledVector(axis(c.yaw[1]),a)
     const right=c.feet[0].clone().addScaledVector(axis(c.yaw[0]),b)
     clearance=Math.min(clearance,left.distanceTo(right))
    }
   }
  }
  if(c.flight){
   assert(c.normal===0&&before.distanceTo(c.motion)<1e-6,label+' airborne impulse')
  }
  assert(c.ankleError<1e-5&&Number.isFinite(c.pose.q[1]),label+' ankle or pose')
  for(const [j,contact] of c.dynamics.contacts.entries()){
   const travel=c.feet[j].distanceTo(feet[j])
   assert(travel<14*dt&&c.feet[j].y>=-1e-7,label+' discontinuous foot')
   if(contact.force.length()<1e-4)continue
   const swivel=s?.pivot&&s.side!==j
   if(swivel&&Math.abs(c.yaw[j]-yaw[j])>1e-7){
    // The mathematical pivot must also be near a patch of sole
    // actually on the ground, including the first brake contact.
    assert(c.angles[j]>=0,label+' pivoting on the braking heel')
    pivotGap=Math.max(pivotGap,solePoint(c,j,s.anchor).distanceTo(s.anchor))
   }
   const drift=swivel?forefoot(c.feet[j],c.yaw[j],s.radius).distanceTo(forefoot(feet[j],yaw[j],s.radius)):travel
   slip=Math.max(slip,drift,c.feet[j].y)
  }
  if(!s&&!c.stop&&c.speed<.01&&(!interrupt||tick>=interrupt.tick))break
 }
 const result={initial,first,aligned,turnSteps,steps,stop,exit,total:c.time-start,travel,spin,peak,low,rise,
  slip,pivotGap,clearance,bank,lean,head,chest,hips,separation,arm,redirect}
 const debug=()=>label+' '+JSON.stringify(result)
 if(c.active||c.stop||c.speed>=.01||c.center.distanceTo(c.goal)>.04||low<=.90||rise>=2||
    slip>1e-6||pivotGap>.01||peak>7||clearance<.075)assert.fail(debug())
 if(interrupt)return result
 if(kind==='route'){
  if(c.center.distanceTo(goal)>.04||!aligned||!exit||spin>split+.70)assert.fail(debug())
  if(initial<2&&(turnSteps>3||aligned>1.30||first>.46))assert.fail(debug())
 }else{
  if(Math.abs(wrap(direction-c.heading))>.085||initial<2&&steps>3)assert.fail(debug())
  if(kind==='place'){
   if(!(head<chest&&chest<hips&&travel>.02&&travel<.09&&base.distanceTo(c.center)<.012&&
    separation>.19&&separation<.57&&arm>.5))assert.fail(debug())
  }else if(initial>1&&initial<2&&lean>-.07)assert.fail(debug())
 }
 return result
}

const baseline=measure(moving(1.25,616),180)
const slick=measure(moving(1.25,616,{mu:.22}),180)
assert(baseline.first<.2&&baseline.aligned<1&&baseline.turnSteps<=2&&baseline.exit<1.1)
assert(slick.peak<baseline.peak&&slick.aligned>baseline.aligned)
console.log('1.25 m/s reversal, 10° / 90% / exit, steps / slick 90%',
 baseline.first,baseline.aligned,baseline.exit,baseline.turnSteps,slick.aligned)
for(const angle of [-90,90,180]){
 const r=measure(moving(0,120),angle,'place')
 console.log('standing',angle,'head / chest / hip onset',r.head,r.chest,r.hips,'contacts',r.steps)
}
const walking=[],stops=[]
for(const v of phases?[.8,1.25,1.75,1.9]:[.8,1.25,1.75]){
 const span=Math.round(shared.candidates(v).walk.period/dt)
 const times=phases?Array.from({length:span+1},(_,i)=>240+i):
  full?Array.from({length:16},(_,i)=>160+7*i):[171,196,221,242]
 for(const t of times){
  for(const angle of [-90,90,180])walking.push(measure(moving(v,t),angle))
 }
}
for(const v of full?[.25,.55,.8,1.25,1.75,2.1,2.6,3.5,4.4,6.5]:[.8,1.25,1.75,2.6,4.4,6.5]){
 const start=v>2.1?433:182
 for(const t of full?Array.from({length:16},(_,i)=>start+5*i):[start+5,start+35]){
  for(const kind of ['front','side'])stops.push(measure(moving(v,t),0,kind))
 }
}
const lateral=measure(moving(1.75,503),0,'side')
assert(lateral.bank>5*rad&&lateral.aligned<lateral.stop+.25)
console.log('walking turns',walking.length,'time to 90%',range(walking,'aligned'),'footfalls through turn',range(walking,'turnSteps'))
console.log('pivot to loaded sole mm',1000*Math.max(...stops.concat(walking).map(r=>r.pivotGap)))
console.log('stops',stops.length,'walking contacts',range(stops.filter(r=>r.initial<2),'steps'),'max slip m',Math.max(...stops.concat(walking).map(r=>r.slip)))
const changes={
 front:c=>c.beginStop(),
 side:c=>c.beginStop({side:true}),
 left:c=>c.navigate(c.center.clone().addScaledVector(axis(c.heading+Math.PI/2),4),{pace:1.75}),
 right:c=>c.navigate(c.center.clone().addScaledVector(axis(c.heading-Math.PI/2),4),{pace:1.75}),
 cancel:c=>c.navigate(c.center.clone().addScaledVector(axis(0),4),{pace:1.75})
}
let n=0
for(const v of full?[1.25,1.75,2.6,4.4]:[1.75,4.4]){
 for(const [name,send] of Object.entries(changes)){
  for(const tick of full?[11,22,32,52,79,93,115]:[22,79]){
   const r=measure(moving(v,311),180,'route',{send,tick})
   if(name==='cancel'&&v===4.4&&tick===79)assert(Math.abs(r.redirect)<.15&&r.spin<.35)
   n++
  }
 }
}
console.log('mid-turn changes',n)
