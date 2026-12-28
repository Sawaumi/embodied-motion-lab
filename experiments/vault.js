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




import {dynamics} from '../src/vertical.js'

import {assess} from '../src/follow.js'
import {stride,evaluateStride} from '../src/stride.js'
import {planPressure} from '../src/pressure.js'
for(const mode of ['brisk','cruise'])for(const dir of [0,1,-1]){
 const base=generate(model,dir,'cruise');base.plan.mode=mode
 const fast=mode==='brisk'
 const plan=stride(base.plan,fast?.645:1.32,1.55,.14,fast?.14:.42,true)
 const ref=evaluateStride(model,plan).result
 const solve=vault=>{
  const result=planPressure(model,{...ref,plan:{...plan,vault}},0)
  assert(!result.error,result.error)
  const a=assess(model,result)
  assert(a)
  const mid=result.frames.slice(FPS,6*FPS+1)
  const range=fn=>100*(Math.max(...mid.map(fn))-Math.min(...mid.map(fn)))
  const hip=range(f=>f.pose.q[1]),mass=range(f=>f.pose.com.y)
  const maxNormal=Math.max(...dynamics(result.frames).map(s=>s.normal))
  console.log(mode,dir,vault?'arc':'base',...[a.work,a.score,a.knee,a.peak,hip,mass,maxNormal].map(x=>x.toFixed(2)))
  return {...a,hip,mass}
 }
 const old=solve(false),arc=solve(true)
 assert(arc.work<old.work&&arc.knee<old.knee)
 assert(arc.hip<old.hip&&arc.mass<old.mass)
 assert(arc.peak<old.peak*1.1)
 for(const [i,f] of arc.result.frames.entries()){
  assert(f.ball.equals(old.result.frames[i].ball))
  if(!f.patches.every(Boolean))continue
  for(const [j,p] of f.feet.entries()){
   if(f.angles[j]===0&&old.result.frames[i].angles[j]===0)
    assert(p.equals(old.result.frames[i].feet[j]))
  }
 }
}
