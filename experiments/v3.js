import * as T from 'three'
import {readFileSync} from 'node:fs'
import {makeModel} from '../src/solver.js'
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const b={}
for(const n of json.nodes)if(n.translation)b[n.name.replace('mixamorig:','')]=new T.Vector3(...n.translation).multiplyScalar(.01)
const model=makeModel(b)
import {generate,FPS,duration,lo,hi,restStart} from '../src/walk.js'
import assert from 'node:assert/strict'
const first=new Set()
function verify(dir,mode){
 const {frames,plan}=generate(model,dir,mode)

 const initial=restStart(model)
 for(const f of frames.slice(0,2)){
  assert(f.pose.com.distanceTo(initial.pose.com)<1e-9)
  assert(f.pose.q.every((v,j)=>Math.abs(v-initial.pose.q[j])<1e-9))
 }
 assert.equal(frames.length,FPS*duration+1)
 if(mode==='cruise')first.add(plan.steps[0].side)
 if(mode==='hold'){
  assert.equal(plan.steps.length,0)
  assert(frames.every(f=>f.c.distanceTo(frames[0].c)<1e-9))
 }
 if(mode==='stop'){
  assert(plan.steps.length>0&&plan.steps.at(-1).land<4.2)
  assert(frames.slice(225).every(f=>f.ball.equals(frames[225].ball)))
  assert(frames.slice(300).every(f=>f.c.distanceTo(frames.at(-1).c)<.01))
 }
 if(mode==='return'){
  assert(frames[225].c.z>.55&&Math.abs(frames.at(-1).c.z)<.12)
  assert(frames[0].ball.equals(frames.at(-1).ball))
  assert(plan.steps.some(s=>s.to.z<s.from.z))
  assert(frames.every(f=>f.ball.z-f.c.z>.4))
 }
 let peak=0,dp=0,dy=0
 const anchors=plan.start.slice()
 for(const s of plan.steps){
  assert(s.begin<s.lift&&s.lift<s.land&&s.land<duration)
  assert.equal(s.scores[s.side+1],Math.min(...s.scores))
  assert(s.from.equals(anchors[s.side]))
  anchors[s.side]=s.to
 }
 for(const [i,f] of frames.entries()){
  f.x.forEach((v,j)=>assert(v>=lo[j]-1e-10&&v<=hi[j]+1e-10,`dir=${dir} frame=${i} axis=${j}`))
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
 const lean=Math.max(...frames.map(f=>f.x[0]))*180/Math.PI
 assert(lean<45 && (dir!==-1||lean<36), `excess lean ${lean} for ${dir}`)
 if(Number.isInteger(dir))console.log({mode,dir,steps:plan.steps.map(s=>s.side?'L':'R').join(''),peak_mm:peak*1000,cop_mm:dp*1000,hip_delta_mm:dy*1000,lean})
}
for(let k=-12;k<=12;k++)verify(k/10,'cruise')
assert.equal(first.size,2)
for(const mode of ['hold','stop','return'])for(const dir of [-1,0,1])verify(dir,mode)
