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
import {compareEndings,rank} from '../src/finish.js'
import {dynamics,smoothHeight,verticalStats} from '../src/vertical.js'
import {measure} from '../src/burden.js'
import {G} from '../src/walk.js'
function report(result){
 const stats=measure(model,result)
 assert(stats)
 const ds=dynamics(result.frames)
 const accel=ds.map(s=>s.normal-G)
 const min=Math.min(...ds.map(s=>s.margin))
 const delta=Math.max(...ds.map((s,i)=>s.p.distanceTo(result.frames[i].p)))
 return [Math.min(...accel),Math.max(...accel),Math.hypot(...accel)/Math.sqrt(accel.length),min*1000,delta*1000,stats.sums[2],stats.total]
}
const summary=[]
for(const dir of [-1,0,1])for(const mode of ['cruise','return','stop','hold']){
 const base=generate(model,dir,mode)
 const candidates=compareEndings(model,base)
 for(const seconds of [null,0,1,3]){
  const original=seconds===null?base:rank(candidates,seconds)[0].result
  const smooth=smoothHeight(model,original)
  const before=verticalStats(original),after=verticalStats(smooth)
  assert(before&&after,mode+' '+dir+' '+seconds)
  const metrics=report(smooth)
  const peak=o=>Math.abs(o.accel[o.peak])
  if(mode!=='hold'){
   assert(after.rms<before.rms)
   assert(peak(after)<peak(before))
   summary.push([peak(before),peak(after),metrics[6]/report(original)[6]])
  }
  for(const [i,f] of smooth.frames.entries()){
   const ref=original.frames[i]
   assert(f.ball.equals(ref.ball)&&f.feet.every((foot,j)=>foot.equals(ref.feet[j])))
   if(i<2||i>=smooth.frames.length-(original.settled?4:2))assert.deepEqual(f.pose.q,ref.pose.q)
  }
  if(mode==='cruise'&&seconds===null)console.log(dir,'peak, rms, knee, total',peak(before),peak(after),after.rms,metrics[5],metrics[6])
 }
}
console.log('max peak before, after, max relative cost',...[0,1,2].map(j=>Math.max(...summary.map(s=>s[j]))))
