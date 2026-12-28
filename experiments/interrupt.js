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


for(const delay of [0,12,36,80,150,300]){
 const c=new Pursuit(model)
 let lean=0,delta=0,peak=0
 for(let i=0;i<1900;i++){
  if(i<600)c.ball.z+=1.9/120
  if(i===600)c.beginStop()
  if(i>=600+delay&&i<960+delay){c.ball.x+=.009;c.ball.z-=.011}
  const s=c.active,to=s?.to.clone(),ts=performance.now()
  c.update(1/120)
  peak=Math.max(peak,performance.now()-ts)
  if(s&&s===c.active)delta=Math.max(delta,to.distanceTo(s.to)*120)
  if(i>=600&&i<600+delay)lean=Math.min(lean,c.pose.q[3]+c.pose.q[5])
  assert(c.ankleError<.001&&Number.isFinite(c.speed))
 }
 console.log('interrupt',delay,'deg',Math.round(lean*57.3),'retarget m/s',delta.toFixed(3),'peak ms',peak.toFixed(1),'miss',c.miss)
 assert(!c.active&&c.miss<.025)
}

for(const push of [.23,1.25]){
 const c=new Pursuit(model)
 c.update(1/120)
 let front=0
 for(let i=0;i<1150;i++){
  if(i===0||i===45)c.motion.z+=push
  c.update(1/120)
  if(i<10)front=Math.max(front,c.load.z)
  assert(c.ankleError<.001&&Number.isFinite(c.miss))
 }
 console.log('push',push,c.count,front,c.miss)
 assert(front>.07&&!c.active&&c.miss<.025)
}
