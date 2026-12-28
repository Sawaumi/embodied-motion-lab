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
import {compareEndings,heldEnding,planLoads,rank} from '../src/finish.js'
import {rate} from '../src/burden.js'

// Waiting until the last interval would violate the bound. Start shifting early.
const ranges=[[0,1],[0,1],...Array(4).fill([.75,1])]
assert.deepEqual(planLoads(ranges,0,.25,([lo])=>lo,()=>0),[.25,.5,.75,.75,.75,.75])
assert.equal(planLoads(ranges,0,.24,([lo])=>lo,()=>0),null)
for(const dir of [-1,0,1]){
 const candidates=compareEndings(model,generate(model,dir))
 const counts=new Map()
 for(const reserve of [.005,.01,.02])for(const maxRate of [.3,.9,2.1]){
  const choices=candidates.map(({result})=>({held:heldEnding(model,result,{reserve,maxRate})}))
  for(const {held} of choices){
   if(!held)continue
   const fs=held.result.frames,final=fs.at(-1)
   assert(Math.abs(held.metrics.terminal-rate(model,final,null,0).reduce((a,b)=>a+b))<1e-8)
   for(let i=fs.length-25;i<fs.length;i++){
    const f=fs[i],base=f.feet[1].clone().lerp(f.feet[0],f.r)
    assert(Math.abs(f.r-fs[i-1].r)*FPS<=maxRate+1e-8)
    assert(Math.abs(base.x-f.check.x)<=.055-reserve+1e-8)
    assert(Math.abs(base.z+.05-f.check.z)<=.114-reserve+1e-8)
   }
  }
  for(const weight of [1,2,3]){
   const best=rank(choices,1,weight)[0]
   assert(best)
   const step=best.result.plan.steps.at(-1)
   const key=[Math.round(step.to.z*100),step.load].join('/')
   counts.set(key,(counts.get(key)||0)+1)
  }
 }
 console.log(dir,Object.fromEntries(counts))
}
