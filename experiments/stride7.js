import * as T from 'three'
import {readFileSync} from 'node:fs'
import {makeModel} from '../src/solver.js'
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const b={}
for(const n of json.nodes)if(n.translation)b[n.name.replace('mixamorig:','')]=new T.Vector3(...n.translation).multiplyScalar(.01)
const model=makeModel(b)
import assert from 'node:assert/strict'



import {Whole} from '../src/whole.js'
const range=a=>Math.max(...a)-Math.min(...a)

let previous
for(const speed of [.25,.55,.8,1.25,1.75,2]){
 const c=new Whole(model,{task:'walk',comfort:1,braking:.25})
 const chest=[],arm=[],knee=[],span=[],cad=[],height=[]
 let startZ,low=750,maxDy=0,y=0,peak=0
 c.ball.copy(c.center).setY(1.26);c.last.copy(c.ball);c.update(1/120)
 for(let i=0;i<120*32;i++){
  c.walkAt(speed);c.update(1/120)
  if(i===599)startZ=c.center.z
  if(i>600)maxDy=Math.max(maxDy,120*Math.abs(y-c.pose.q[1]))
  y=c.pose.q[1]
  const s=c.active
  if(!s)continue
  peak=Math.max(peak,60/s.total);low=Math.min(low,c.reserve.left)
  if(process.env.TRACE&&speed===1.75&&c.elapsed<.009&&i<590)
   console.log('plan',c.count,...[c.reserve.left,s.speed,s.span,s.total,60/s.total,c.motion.z,c.ball.z-c.center.z,s.state.feet[1-s.side].z-c.center.z].map(x=>x?.toFixed(2)))
  if(i<600)continue
  if(c.elapsed<.009){span.push(s.span);cad.push(60/s.total)}
  const {q,t}=c.pose
  chest.push(new T.Euler().setFromQuaternion(t.rot,'YXZ').y*57.3)
  arm.push(c.arm.q[0]*57.3);height.push(q[1])
  if(Math.abs(c.center.z-c.feet[1-s.side].z)<.05)knee.push(c.pose.chains[2-s.side].bend*57.3)
 }
 const mean=a=>a.reduce((x,y)=>x+y,0)/a.length
 const measured=(c.center.z-startZ)/27
 assert(Math.abs(measured-speed)<.04)
 assert(peak<=165&&maxDy<.85&&range(height)<.065)
 assert(mean(knee)>8&&mean(knee)<24)
 if(previous&&mean(span)>previous.span+.04){
  assert(range(chest)>previous.chest&&range(arm)>previous.arm)
 }
 previous={span:mean(span),chest:range(chest),arm:range(arm)}
 if(speed>=1.75)assert(Math.min(...span)>.7)
 console.log('pace',speed,...[range(chest),range(arm),mean(knee),Math.min(...span),mean(span),Math.max(...cad),mean(cad),low,c.ball.z-c.center.z,range(height)*1000,maxDy,peak].map(x=>x.toFixed(2)))
}

for(const start of [0,750]){
 const c=new Whole(model,{task:'walk',comfort:1,braking:.25})
 c.reserve.left=start
 let cadence=0,maxW=0,minStride=1,peakV=0
 for(let i=0;i<2400;i++){
  if(i===600)c.reserve.left=start
  const speed=i<600?.8:i<1440?2:1.75
  c.walkAt(speed);c.update(1/120)
  const s=c.active
  if(s&&i>750){
   cadence=Math.max(cadence,60/s.total)
   minStride=Math.min(minStride,s.span)
  }
  peakV=Math.max(peakV,c.speed)
  maxW=Math.max(maxW,c.reserve.watts)
  assert(c.ankleError<.001)
 }
 assert(cadence<=165&&minStride>.68&&peakV<2.25&&maxW<690.01)
 console.log('change',start,cadence,minStride,maxW,peakV,c.reserve.left)
}

for(const speed of [.25,.8,1.75,2]){
 const c=new Whole(model,{task:'walk',comfort:1,braking:.25})
 for(let i=0;i<955;i++){c.walkAt(speed);c.update(1/120)}
 c.beginStop()
 for(let i=0;i<720;i++)c.update(1/120)
 console.log('stop',speed,c.stopTrial.done,c.stopTrial.steps,c.speed)
 assert(c.stopTrial.done&&c.stopTrial.steps<=3&&c.speed<.01&&Math.abs(c.heading)<.12)
}

// Inspect the actual landing posture, not only the final destination.
for(const [distance,speed] of [[.8,0],[1.8,0],[3,0],[5,0],[0,1.75],[0,2]]){
 const c=new Whole(model,{task:'walk',comfort:1,braking:.25})
 c.ball.copy(c.center).setY(1.26);c.last.copy(c.ball);c.update(1/120)
 c.ball.z+=distance
 let low=Infinity,reach=0,bend=0,landings=0
 for(let i=0;i<960;i++){
  c.ball.z+=speed/120
  c.update(1/120)
  low=Math.min(low,c.pose.q[1])
  const s=c.active
  if(!s||c.elapsed<s.total-1e-8)continue
  landings++
  reach=Math.max(reach,c.feet[s.side].z-c.center.z)
  bend=Math.max(bend,c.pose.chains[2-s.side].bend*180/Math.PI)
 }
 console.log('waypoint',distance,speed,landings,low,reach,bend)
 assert(landings>=2&&low>.93&&reach<.41&&bend<45)
 if(!speed)assert(!c.active&&c.center.distanceTo(c.ball.clone().setY(0))<.12)
}
