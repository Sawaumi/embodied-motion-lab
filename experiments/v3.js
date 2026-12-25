import * as T from 'three'
import {readFileSync} from 'node:fs'
import {makeModel} from '../src/solver.js'
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const b={}
for(const n of json.nodes)if(n.translation)b[n.name.replace('mixamorig:','')]=new T.Vector3(...n.translation).multiplyScalar(.01)
const model=makeModel(b)
import {generate,FPS,duration} from '../src/walk.js'
import assert from 'node:assert/strict'
const first=new Set()
for(const dir of [0,1,-1]){
 console.time('solve')
 const {frames,plan}=generate(model,dir)
 console.timeEnd('solve')
 assert.equal(frames.length,FPS*duration+1)
 first.add(plan.steps[0].side)
 let peak=0,dp=0,dy=0
 const anchors=plan.start.slice()
 for(const s of plan.steps){
  assert(s.begin<s.lift&&s.lift<s.land&&s.land<duration)
  assert.equal(s.scores[s.side+1],Math.min(...s.scores))
  assert(s.from.equals(anchors[s.side]))
  anchors[s.side]=s.to
 }
 for(const [i,f] of frames.entries()){
  assert(f.r>=0&&f.r<=1)
  for(let j=0;j<2;j++){
   const swing=plan.steps.find(s=>s.side===j&&f.t>s.lift&&f.t<s.land)
   if(swing)assert.equal(j?1-f.r:f.r,0)
   else{
    const lock=plan.steps.filter(s=>s.side===j&&s.land<=f.t).at(-1)?.to??plan.start[j]
    assert(f.feet[j].distanceTo(lock)<1e-8)
   }
  }
  const base=f.feet[1].clone().lerp(f.feet[0],f.r)
  assert(Math.abs(f.check.x-base.x)<.055&&Math.abs(f.check.z-base.z-.05)<.114)
  peak=Math.max(peak,...f.err)
  dp=Math.max(dp,f.check.distanceTo(f.p))
  if(i)dy=Math.max(dy,Math.abs(f.pose.q[1]-frames[i-1].pose.q[1]))
 }
 assert(peak<.001&&dp<.001&&dy<.01)
 console.log({dir,steps:plan.steps.map(s=>s.side?'L':'R').join(''),peak_mm:peak*1000,cop_mm:dp*1000,hip_delta_mm:dy*1000,lean:Math.max(...frames.map(f=>f.x[0]))*180/Math.PI})
}
assert.equal(first.size,2)
