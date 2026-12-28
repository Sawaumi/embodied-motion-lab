import * as T from 'three'
import {readFileSync} from 'node:fs'
import {makeModel} from '../src/solver.js'
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const b={}
for(const n of json.nodes)if(n.translation)b[n.name.replace('mixamorig:','')]=new T.Vector3(...n.translation).multiplyScalar(.01)
const model=makeModel(b)
import assert from 'node:assert/strict'


import {Embodied} from '../src/embodied.js'
import {Whole} from '../src/whole.js'
// Continuous carry remains the reference case for the original wrist tests.
class Pursuit extends Whole{constructor(model){super(model,{task:'carry'})}}

import {profile,project} from '../src/contact.js'
function tick(c){
 const step=c.active,prior=step?.to.clone()
 c.update(1/120)
 if(c.ankleError>.001)console.log("bad",c.time,c.ankleError,c.center.z,c.feet.map(x=>x.z),c.motion.z,c.reserve.watts,c.pose.q[1])
 assert(c.ankleError<.001&&Number.isFinite(c.miss))
 assert(c.r>=0&&c.r<=1)
 assert(Number.isFinite(c.dynamics.residual.length()))
 for(const [j,{force,point}] of c.dynamics.contacts.entries()){
  const sole=profile(j,c.angles[j])
  const local=point.clone().sub(c.feet[j]).setY(0).applyAxisAngle(new T.Vector3(0,1,0),-c.yaw[j])
  local.z-=sole.dz
  assert(project(sole.patch,local).distanceTo(local)<=.030001)
  assert(force.y>=0&&Math.hypot(force.x,force.z)<=force.y*c.planner.config.mu+1e-7)
 }
 if(step&&step===c.active){
  assert(step.rateLimit<=.72)
  if(c.elapsed-1/120>step.transfer+.62*step.swing)assert(prior.equals(step.to))
  assert(prior.distanceTo(step.to)<=(step.rateLimit??0)/120+1e-10)
  const fixed=1-step.side
  if(step.pivot){
   const a=c.yaw[fixed]
   assert(c.feet[fixed].clone().add(new T.Vector3(.14*Math.sin(a),0,.14*Math.cos(a))).distanceTo(step.anchor)<1e-8)
  }else assert(c.feet[fixed].equals(step.state.feet[fixed]))
  if(c.feet[step.side].y>0)assert.equal(c.r,step.side)
 }
}
import {cruise} from '../src/momentum.js'

if(!process.env.CHASE_ONLY)for(const v of [1.75,1.25,2,.8]){
 const c=new Pursuit(model)
 const reference=new Embodied(model)
 const samples=[]
 let refMin=10,refMax=0,refJerk=0,jerk=0
 let min=10,max=0,startPeak=0,peak=0,low=1,hit=0
 for(let i=0;i<1920;i++){
  if(i<720){reference.ball.z+=v/120;reference.update(1/120)}
  if(i<1200)c.ball.z+=v/120
  if(i===720)c.ball.z+=.8
  if(i===1200)c.beginStop()
  if(i===480){c.planner.jerk=0;reference.planner.jerk=0}
  tick(c)
  peak=Math.max(peak,c.reserve.watts);low=Math.min(low,c.reserve.left/c.reserve.capacity)
  if(i<480)startPeak=Math.max(startPeak,c.motion.z)
  if(i>=480&&i<720){
   refMin=Math.min(refMin,reference.motion.z);refMax=Math.max(refMax,reference.motion.z);refJerk=reference.planner.jerk;jerk=c.planner.jerk
   samples.push([c.feet[0].z-c.feet[1].z,c.pose.freeChain.end.z])
   min=Math.min(min,c.motion.z);max=Math.max(max,c.motion.z)

  }
  if(i>720&&c.miss<.025&&!hit)hit=i-720
 }
 const mean=samples.reduce((s,r)=>s+r[1],0)/samples.length
 const reversed=samples.filter(([d,z])=>Math.abs(d)>.12&&d*(z-mean)<0).length
 console.log('check phase',v,reversed,max-min,peak,hit,c.stopTrial.done,c.miss)
 if(reversed)console.log('rev',mean,samples.filter(([d,z])=>Math.abs(d)>.12&&d*(z-mean)<0))
 assert(reversed===0)
 console.log('check ripple',v,refMax-refMin,max-min,refJerk,jerk)
 assert(jerk<refJerk&&max-min<.3)
 assert(peak<=690.01&&hit>0&&hit<300&&c.stopTrial.done&&c.miss<.025)
 console.log('result',v,min,max,startPeak,peak,low,hit/120,c.miss,c.speed,c.stopTrial.steps,c.stopTrial.done)
}

if(!process.env.CHASE_ONLY)for(const v of [1.75,2]){
 for(const delay of [0,10,20,30,40]){
  const c=new Pursuit(model)
  for(let i=0;i<720+delay;i++){c.ball.z+=v/120;tick(c)}
  c.beginStop()
  let lean=1
  for(let i=0;i<720;i++){
   tick(c)
   if(c.planner.halt)lean=Math.min(lean,c.pose.q[3]+c.pose.q[5])
  }
  const s=c.stopTrial
  assert(s.done&&s.turned&&lean<-.13&&s.brakeSteps>=2&&s.steps<=3&&c.miss<.025)
  console.log('check',v,delay,s.brakeSteps,s.turned,lean,c.heading,s.furthest,c.miss,c.speed,s.done)
 }
}

import {Reserve} from '../src/whole.js'
const pool=new Reserve()
for(let i=0;i<1200;i++)pool.spend(pool.available(1/120),1/120)
assert(pool.available(1/120)<pool.steady+1)
for(let i=0;i<600;i++)pool.spend(0,1/120)
assert(pool.left>0&&pool.available(1/120)>pool.steady)
// Exhaust the reserve on repeated pulls, then check recovery at rest.
{
 const c=new Pursuit(model)
 let low=Infinity
 for(let i=0;i<3600;i++){
  if(i<2400)c.ball.z+=2/120
  if([480,900,1320].includes(i))c.ball.z+=.8
  if(i===2400)c.beginStop()
  tick(c)
  low=Math.min(low,c.reserve.left)
  assert(c.reserve.watts<=c.reserve.burst+.001)
 }
 console.log('reserve',low,c.reserve.left,c.miss)
 assert(low<c.reserve.capacity*.25&&c.reserve.left>low&&c.miss<.025)
}
import {verifyChase} from './pursuit-cases.js'
verifyChase(Pursuit)
