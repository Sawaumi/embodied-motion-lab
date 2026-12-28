import * as T from 'three'
import {readFileSync} from 'node:fs'
import {makeModel} from '../src/solver.js'
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const b={}
for(const n of json.nodes)if(n.translation)b[n.name.replace('mixamorig:','')]=new T.Vector3(...n.translation).multiplyScalar(.01)
const model=makeModel(b)
import {referencePlan,adjustedPlan} from './reference.js'
import {choose,evaluatePlan,restStart,path} from '../src/walk.js'
import {FPS,ANKLE} from '../src/walk.js'
import {measure} from '../src/burden.js'
import assert from 'node:assert/strict'
const start=restStart(model)
console.log('case arm trunk knee motion peak margin_mm total knee2 knee3 hold1s')
const cases={original:referencePlan(ANKLE),adjusted:adjustedPlan(ANKLE),current:choose(-1)}
for(const [name,plan] of Object.entries(cases)){
 const {frames}=evaluatePlan(model,plan,null,start)
 for(const f of frames.slice(0,2)){
  assert(f.pose.com.distanceTo(start.pose.com)<1e-9)
  assert(f.pose.q.every((v,j)=>Math.abs(v-start.pose.q[j])<1e-9))
 }
 assert(frames.every((f,i)=>f.ball.equals(path(i/FPS,-1))))
 const metrics=measure(model,{frames,plan})
 assert(metrics)
 const {sums,peak,margin,total,terminal}=metrics
 const totals=[1,2,3].map(w=>total+(w-1)*sums[2])
 console.log(name,...[...sums,peak,margin*1000,...totals,totals[0]+terminal].map(v=>v.toFixed(3)))
}


import {compareEndings,rank} from '../src/finish.js'
import {generate} from '../src/walk.js'
for(const dir of [-1,0,1])for(const mode of ['cruise','stop','return','hold']){
 const base=generate(model,dir,mode)
 const before=base.frames.map(f=>[f.r,...f.c.toArray(),...f.p.toArray(),...f.pose.q])
 const results=compareEndings(model,base)
 assert.deepEqual(base.frames.map(f=>[f.r,...f.c.toArray(),...f.p.toArray(),...f.pose.q]),before)
 let previous=Infinity
 for(const seconds of [0,1,3]){
  const best=rank(results,seconds)[0]
  assert(results.length>0)
  assert(best,mode+dir+" "+seconds)
  const s=best.result.plan.steps.at(-1)
  if(seconds){
   assert(best.metrics.terminal<=previous+1e-9)
   previous=best.metrics.terminal
   const [prev,last]=best.result.frames.slice(-2)
   assert(last.pose.com.distanceTo(prev.pose.com)<1e-9)
   assert(last.p.distanceTo(last.c)<1e-9)
   assert(Math.abs(last.r-prev.r)<1e-9)
   assert(last.pose.q.every((v,j)=>Math.abs(v-prev.pose.q[j])<1e-9))
   assert(best.result.frames.every((f,i)=>f.ball.equals(base.frames[i].ball)))
  }
  if(mode==='cruise'&&dir===-1)assert(Math.abs(s.to.z-(seconds?1.6:1.53))<1e-9)
  if(seconds)assert(best.metrics.margin>=.005-1e-8)
  if(mode==='cruise')console.log(dir,seconds,s.to.z,s.load,best.cost,best.metrics.terminal,best.metrics.margin)
 }
}
