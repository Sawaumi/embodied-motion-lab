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
 const choices=strategies(model,base,true)
 const rows=[]
 for(const c of Object.values(choices)){
  const {frames,plan}=c.result
  assert.equal(frames.length,base.frames.length+FPS/2)
  assert(Math.abs(c.work-c.braking-c.potential)<1e-6)
  assert(c.result.settled)
  for(const [i,f] of frames.entries()){
   assert(f.ball.equals((base.frames[i]??base.frames.at(-1)).ball))
   if(i<2)assert(f.pose.q.every((v,j)=>Math.abs(v-base.frames[0].pose.q[j])<1e-8))
  }
  const last=frames.at(-1)
  for(const f of frames.slice(-4)){
   assert(f.pose.q.every((v,j)=>Math.abs(v-last.pose.q[j])<1e-8))
   assert(f.pose.com.distanceTo(last.pose.com)<1e-9)
   assert(f.feet.every((p,j)=>p.equals(last.feet[j])))
   assert(Math.abs(last.r-f.r)<1e-8)
  }
  rows.push([plan.steps.length,c.score,c.work,c.restore,c.work+c.restore,c.lean].map(x=>x.toFixed(2)).join('/'))
 }
 console.log(mode,dir,...rows)
}
