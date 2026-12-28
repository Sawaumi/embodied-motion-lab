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
import {strideChoices} from '../src/stride.js'
for(const mode of ['cruise','stop','return','hold'])for(const dir of [0,-1,1]){
 const base=generate(model,dir,mode)
 const choices=strideChoices(model,base)
 console.log(mode,dir,...Object.values(choices).map(c=>[c.result.plan.period,c.result.plan.lead,c.swing,c.sway,c.bounce,c.lean,c.bend,c.armRate].map(x=>x?.toFixed(2)).join('/')))
 if(mode==='cruise'){
  const {fluid,reference,compact,long}=choices
  assert(fluid.swing<reference.swing*.8)
  assert(fluid.sway<reference.sway)
  assert(compact.bend>reference.bend+15)
  assert(long.result.plan.period>=fluid.result.plan.period)
 }
 for(const c of Object.values(choices)){
  const {frames,plan}=c.result
  assert.equal(frames.length,481)
  assert(c.free>=0&&c.metrics.margin>=-1e-8)
  if(mode==='hold')assert.equal(plan.steps.length,0)
  if(mode==='return')assert(plan.steps.some(s=>s.to.z<s.from.z))
  for(const [i,f] of frames.entries()){
   assert(f.ball.equals((base.frames[i]??base.frames.at(-1)).ball))
   assert(f.r>=0&&f.r<=1)
   assert(f.feet[1].x-f.feet[0].x>=.11-1e-8)
   if(i<2)assert(f.pose.q.every((v,j)=>Math.abs(v-base.frames[0].pose.q[j])<1e-8))
   if(i>=frames.length-4)assert(f.pose.com.distanceTo(frames.at(-1).pose.com)<1e-8)
   for(const j of [0,1]){
    const swing=plan.steps.find(s=>s.side===j&&s.lift<f.t&&s.land>f.t)
    if(swing)assert.equal(j?1-f.r:f.r,0)
    else{
     const anchor=plan.steps.filter(s=>s.side===j&&s.land<=f.t).at(-1)?.to??plan.start[j]
     assert(f.feet[j].distanceTo(anchor)<1e-8)
    }
   }
  }
 }
}
