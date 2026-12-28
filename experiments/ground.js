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
import {body} from '../src/burden.js'
import {groundStats,reactions} from '../src/ground.js'
function verify(result){
 const {frames}=result,stats=groundStats(model,result)
 assert(stats)
 for(const [i,f] of frames.entries()){
  const {legs}=stats.samples[i]
  const c=f.pose.com,prev=(frames[i-1]??f).pose.com,next=(frames[i+1]??f).pose.com
  const v0=c.clone().sub(prev).multiplyScalar(FPS),v1=next.clone().sub(c).multiplyScalar(FPS)
  const net=new T.Vector3(0,-body*G,0),moment=new T.Vector3()
  for(const [j,leg] of legs.entries()){
   assert.equal(!!leg,(j?1-f.r:f.r)>0)
   if(!leg)continue
   assert(leg.force.y>0&&leg.p.y===0)
   assert(Math.abs(leg.p.x-f.feet[j].x)<=.05500001)
   assert(Math.abs(leg.p.z-f.feet[j].z-.05)<=.11400001)
   net.add(leg.force)
   moment.add(leg.p.clone().sub(c).cross(leg.force))
  }
  assert(moment.length()<1e-7)
  assert(net.distanceTo(v1.clone().sub(v0).multiplyScalar(FPS*body))<1e-6)
  assert(Math.abs(net.dot(v1.clone().add(v0).multiplyScalar(.5))-body*FPS*.5*(v1.lengthSq()-v0.lengthSq()))<1e-6)
 }
 const rise=frames.at(-1).pose.com.y-frames[0].pose.com.y
 assert(Math.abs(stats.positive+stats.negative-body*G*rise)<1e-6)
 return stats
}
for(const dir of [-1,0,1])for(const mode of ['cruise','stop','return','hold']){
 const base=generate(model,dir,mode),pair=[verify(base),verify(smoothHeight(model,base))]
 if(mode==='cruise')for(const s of pair)
  console.log(dir,...[s.knee,s.peakMoment,s.positive,s.negative,s.friction].map(v=>v.toFixed(3)))
 if(mode==='hold')assert(pair[0].positive<.01)
 if(mode==='cruise'){
  const i=base.frames.findIndex(f=>f.feet[0].y>.1)
  assert.equal(reactions(model,{...base.frames[i],r:.5},dynamics(base.frames)[i]),null)
 }
}
