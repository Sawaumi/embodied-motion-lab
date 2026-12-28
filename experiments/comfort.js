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
for(const task of ['walk','touch'])for(const speed of [.8,1.25,1.75,2]){
 const c=new Whole(model,{task}),rows=[]
 for(let i=0;i<1080;i++){
  if(task==='walk')c.walkAt(speed)
  else c.ball.z+=speed/120
  c.update(1/120)
  if(i<600)continue
  const {t,gaze,q}=c.pose
  const chest=new T.Euler().setFromQuaternion(t.rot,'YXZ')
  rows.push([chest.x,chest.z,chest.y,gaze[1],gaze[2],gaze[0]+c.heading,q[1]])
 }
 const stats=rows[0].map((_,j)=>range(rows.map(r=>r[j]))*(j===6?1000:180/Math.PI))
 const [pitch,bank,twist,nod,roll,turn,height]=stats
 assert(pitch<4&&bank<3&&twist>3&&twist<9)
 assert(nod<1&&roll<.3&&height>8&&height<65)
 if(task==='walk')assert(turn<.5)
 console.log(task,speed,stats.map(x=>x.toFixed(2)).join(' '))
}

const tilt=[]
for(const comfort of [.25,1,2]){
 const body=new Whole(model,{task:'walk',comfort}),pitch=[]
 for(let i=0;i<960;i++){
  body.walkAt(1.75)
  body.update(1/120)
  if(i>480)pitch.push(new T.Euler().setFromQuaternion(body.pose.t.rot,'YXZ').x)
 }
 tilt.push(range(pitch))
}
console.log('pitch by comfort',tilt.map(a=>a*180/Math.PI))
assert(tilt[0]>tilt[1]&&tilt[1]>tilt[2])
const c=new Whole(model)
for(let i=0;i<720;i++){c.ball.z+=1.75/120;c.update(1/120)}
c.beginStop()
let lead=0
for(let i=0;i<120;i++){
 c.update(1/120)
 lead=Math.max(lead,Math.abs(c.pose.gaze[0]))
}
assert(lead>.6)
