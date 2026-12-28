import * as T from 'three'
import {readFileSync} from 'node:fs'
import {makeModel} from '../src/solver.js'
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const b={}
for(const n of json.nodes)if(n.translation)b[n.name.replace('mixamorig:','')]=new T.Vector3(...n.translation).multiplyScalar(.01)
const model=makeModel(b)
import assert from 'node:assert/strict'


import {Embodied as Pursuit} from '../src/embodied.js'

function tick(c){
 const step=c.active,prior=step?.to.clone()
 c.update(1/120)
 assert(c.ankleError<.001&&Number.isFinite(c.miss))
 assert(c.r>=0&&c.r<=1)
 if(step&&step===c.active){
  assert(prior.equals(step.to))
  const fixed=1-step.side
  assert(c.feet[fixed].equals(step.state.feet[fixed]))
  if(c.feet[step.side].y>0)assert.equal(c.r,step.side)
 }
}
import {cruise} from '../src/momentum.js'
for(const v of [.26,.8,1.25,1.75,1.9,2]){
 const q=cruise(v),free=cruise(v,{leg:0})
 assert(q.t>free.t)
 assert(q.swing.drive>0&&Math.abs(q.swing.drive-q.swing.brake)<1e-8)
 if(v===1.75)assert(q.foot>.73&&q.t>.33)
 const c=new Pursuit(model)
 const hz=120,at=16*hz
 const angles=[]
 let max=0,caught=0,hold=0
 for(let i=0;i<at+15*hz;i++){
  const prev=c.motion?.clone()??new T.Vector3()
  if(i===at+10*hz)c.beginStop()
  if(i<at+10*hz)c.ball.z+=v/hz
  if(i===at){assert(c.miss<.025);c.ball.z+=.8}
  tick(c)
  if(v===1.75&&i===20)assert(!c.active&&c.launch>0&&c.speed>.08)
  if(i>at-240&&i<at)angles.push([...c.arm.q,c.feet[0].z-c.feet[1].z])
  assert(c.motion.distanceTo(prev)*70*hz<=310+1e-6)
  const B=c.planner.balance
  assert(Math.abs(B.positive-B.negative-B.collision-35*c.motion.lengthSq())<1e-6)
  if(i>=at&&i<at+10*hz){
   max=Math.max(max,c.motion.z)
   if(i===at)assert(c.miss>.5)
   hold=c.miss<.025?hold+1:0
   if(hold===hz&&!caught)caught=(i-at+1)/hz-1
  }
 }
 assert(angles.reduce((sum,a)=>sum+a[0]*a[3],0)>0)
 assert(angles.every(a=>Math.abs(a[2])<.13&&a[1]>.05))
 assert(c.arm.w.every(x=>Math.abs(x)<.1))
 console.log('arm',v,angles.reduce((sum,a)=>sum+a[0]*a[3],0).toFixed(1),angles[0].map((_,j)=>[Math.min(...angles.map(q=>q[j])),Math.max(...angles.map(q=>q[j]))].map(a=>Math.round(a*57.3))).flat().join('/'))
 const s=c.stopTrial
 console.log("metrics",v,caught,s.brakeTime,s.peak,s.jerk,s.steps,c.miss)
 if(v>=1.75)assert(caught<2&&s.brakeTime>0&&s.peak<280&&s.jerk<26)
 assert(s.done&&s.peak<=310+1e-6)
 assert(Math.abs(s.initial+s.positive-s.negative-s.collision)<.004)
 console.log('stop',s.peak,s.jerk,s.brakeSteps,s.brakeTime,s.steps,s.furthest,s.distance,s.positive,s.negative,s.collision)
 console.log('pace',v,'cycle',q.t,'span',q.foot,'peak',max,'reacquired',caught,'final',c.miss,c.phase)
 assert(caught>0&&max>v&&c.miss<.025&&!c.active)
}

for(const delay of [0,8,16,24,32,40,48]){
 const c=new Pursuit(model)
 for(let i=0;i<960+delay;i++){c.ball.z+=1.75/120;tick(c)}
 if(delay!==24)c.beginStop()
 for(let i=0;i<600;i++)tick(c)
 const s=c.stopTrial
 console.log('phase',delay,s?.brakeSteps,s?.steps,s?.peak,s?.jerk,c.miss)
 assert(s?.done&&s.brakeSteps>=2&&s.jerk<25&&c.miss<.025&&s.peak<310.001)
}

for(const speed of [.15,.85]){
 const c=new Pursuit(model)
 for(let i=0;i<120;i++)tick(c)
 c.motion.z=speed
 tick(c)
 console.log("probe",speed,c.decision.margin,c.active?.span)
 assert.equal(Boolean(c.active),speed>.5)
 for(let i=0;i<600;i++)tick(c)
 console.log('probe settled',speed,c.speed,c.count,c.miss)
 assert(c.speed<.01&&!c.active)
}

import {verifyChase} from './pursuit-cases.js'
verifyChase(Pursuit)
