import * as T from 'three'
import {readFileSync} from 'node:fs'
import {makeModel} from '../src/solver.js'
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const b={}
for(const n of json.nodes)if(n.translation)b[n.name.replace('mixamorig:','')]=new T.Vector3(...n.translation).multiplyScalar(.01)
const model=makeModel(b)
import assert from 'node:assert/strict'
import {generate,FPS} from '../src/walk.js'
import {strategies} from '../src/follow.js'
for(const mode of ['cruise','stop','return','hold'])for(const dir of [0,-1,1]){
 const base=generate(model,dir,mode)
 const {original,effort,balanced,relaxed}=strategies(model,base)
 assert(effort.score<=original.score&&relaxed.score<=balanced.score*1.05)
 assert(relaxed.metrics.sums[0]+relaxed.metrics.sums[1]<=balanced.metrics.sums[0]+balanced.metrics.sums[1]+1e-9)
 for(const c of [original,effort,balanced,relaxed]){
  const {frames,plan}=c.result
  for(const i of [0,1])assert(frames[i].pose.q.every((v,j)=>Math.abs(v-base.frames[i].pose.q[j])<1e-9))
  assert(c.free>=0)
  if(mode==='hold')assert.equal(plan.steps.length,0)
  if(mode==='return')assert(plan.steps.some(s=>s.to.z<s.from.z))
  if(mode==='stop')assert(plan.steps.at(-1).land<=4.2)
  for(const [i,f] of frames.entries()){
   assert(f.ball.equals(base.frames[i].ball))
   assert(f.pose.g.wrist.z>=f.pose.t.origins[0].z)
   for(const j of [0,1]){
    const stance=plan.steps.filter(s=>s.side===j&&s.land<=f.t).at(-1)?.to??plan.start[j]
    if(plan.steps.some(s=>s.side===j&&s.lift<f.t&&s.land>f.t))assert.equal(j?1-f.r:f.r,0)
    else assert(f.feet[j].distanceTo(stance)<1e-8)
   }
  }
 }
 console.log(mode,dir,...[original,effort,balanced,relaxed].map(c=>[c.result.plan.steps.length,c.score,c.gap,c.lean,c.bend,c.peak,c.work].map(v=>v.toFixed(2)).join('/')))
}
