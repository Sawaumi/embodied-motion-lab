import * as T from 'three'
import {readFileSync} from 'node:fs'
import {makeModel} from '../src/solver.js'
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const b={}
for(const n of json.nodes)if(n.translation)b[n.name.replace('mixamorig:','')]=new T.Vector3(...n.translation).multiplyScalar(.01)
const model=makeModel(b)
import assert from 'node:assert/strict'

import {adaptiveChoices} from '../src/adaptive.js'
import {dynamics} from '../src/vertical.js'
import {margin} from '../src/contact.js'
for(const dir of [0,1,-1]){
 let last=0
 for(const speed of dir?[.26,.8,1.75]:[.26,.55,.8,1.25,1.75]){
  const {auto,valid}=adaptiveChoices(model,dir,speed)
  const {period,transfer,steps}=auto.result.plan
  console.log(speed,dir,'period',period,'span',speed*period,'transfer',transfer.toFixed(3),'steps',steps.length,'work',auto.work.toFixed(1),'swing',auto.swing.toFixed(2),'bounce',auto.bounce.toFixed(3),'candidates',valid.map(c=>c.result.plan.period))
  assert(speed*period>last)
  last=speed*period
  for(const {result:{frames}} of valid){
   const samples=dynamics(frames)
   assert(frames.at(-1).pose.com.distanceTo(frames.at(-2).pose.com)<1e-6)
   for(const [i,f] of frames.entries()){
    assert(Math.max(...f.err)<.001&&samples[i].normal>0)
    const p=new T.Vector3()
    for(const [j,q] of f.reaction.entries()){
     const r=j?1-f.r:f.r
     if(!q){assert.equal(r,0);continue}
     assert(margin(f.patches[j],q)>-1e-6)
     p.addScaledVector(q,r)
    }
    assert(p.distanceTo(samples[i].p)<1e-7)
   }
  }
 }
}
