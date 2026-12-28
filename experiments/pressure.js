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
import {groundStats} from '../src/ground.js'

import {walkingChoices} from '../src/stride.js'
import {margin} from '../src/contact.js'
import {dynamics} from '../src/vertical.js'
for(const mode of ['brisk','cruise','return','stop','hold'])for(const dir of [0,1,-1]){
 const base=generate(model,dir,mode==='brisk'?'cruise':mode)
 base.plan.mode=mode
 const opts=walkingChoices(model,base)
 if(['brisk','cruise'].includes(mode)){
  const {plan,frames}=opts.long.result
  assert(plan.extended)
  const span=Math.abs(plan.steps[3].to.z-plan.steps[2].to.z)
  assert(span>(mode==='brisk'?.50:.33))
  assert(frames.some(f=>Math.max(...f.angles)>.35))
  console.log('extended',mode,dir,span,opts.long.bounce,opts.long.bend)
 }
 console.log(mode,dir,opts.fluid.result.plan.steps.length,...[opts.prototype,opts.roll,opts.fluid].map(c=>[c.score,c.work,c.bounce*100,c.swing,c.bend].map(x=>x.toFixed(2)).join('/')))
 for(const c of new Set([opts.roll,opts.fluid,opts.long,opts.vault,opts.compact])){
  const {frames,plan}=c.result
  if(mode==='hold'){assert.equal(plan.steps.length,0);continue}
  const dyn=dynamics(frames)
  assert(groundStats(model,c.result).friction<.6)
  assert(frames.at(-1).pose.com.distanceTo(frames.at(-2).pose.com)<1e-6)
  for(const [i,f] of frames.entries()){
   assert(Math.max(...f.err)<.001)
   assert(Math.abs(f.r-(frames[i-1]??f).r)*FPS<Math.max(8,1.9/plan.transfer)+1e-6)
   const p=new T.Vector3()
   for(const [j,q] of f.reaction.entries()){
    const share=j?1-f.r:f.r
    if(!q){assert.equal(share,0);continue}
    assert(margin(f.patches[j],q)>-1e-6)
    p.addScaledVector(q,share)
   }
   assert(p.distanceTo(dyn[i].p)<1e-7)
  }
 }
}
