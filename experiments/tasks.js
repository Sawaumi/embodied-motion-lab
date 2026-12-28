import * as T from 'three'
import {readFileSync} from 'node:fs'
import {makeModel} from '../src/solver.js'
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const b={}
for(const n of json.nodes)if(n.translation)b[n.name.replace('mixamorig:','')]=new T.Vector3(...n.translation).multiplyScalar(.01)
const model=makeModel(b)
import assert from 'node:assert/strict'


import {Embodied} from '../src/embodied.js'
import {Whole as Pursuit} from '../src/whole.js'

import {profile,project} from '../src/contact.js'

for(const speed of [.8,1.25,1.75,2]){
 const c=new Pursuit(model),ys=[],vs=[],acc=[]
 let y=0,v=0
 for(let i=0;i<1080;i++){
  c.ball.z+=speed/120
  c.update(1/120)
  const h=c.pose.q[1],dy=120*(h-y)
  if(i>=600){
   ys.push(h);vs.push(Math.abs(dy));acc.push(Math.abs(dy-v)*120)
  }
  v=dy;y=h
 }
 assert(Math.max(...ys)-Math.min(...ys)<.065&&Math.max(...vs)<.85)
 assert(c.engage===0&&!c.touched)
 console.log('speed',speed,'mm',(Math.max(...ys)-Math.min(...ys))*1000,'vy',Math.max(...vs),'ay',Math.max(...acc))
}
for(const task of ['touch','walk']){
 for(const [x,z] of [[0,3.5],[2,2],[-2,0],[0,-3],[0,1.2],[-.18,.48]]){
  const c=new Pursuit(model,{task})
  c.ball.set(x,1.26,z)
  for(let i=0;i<1200;i++)c.update(1/120)
  const gap=c.ball.clone().sub(c.center).setY(0).length()
  assert(!c.active&&c.engage===0)
  assert(task==='touch'?c.touched:gap<.12&&!c.touched)
  console.log(task,x,z,c.count,gap.toFixed(3),!!c.touched,c.engage,c.miss,c.phase)
 }
}

for(const y of [.78,1,1.26,1.6,1.91]){
 const c=new Pursuit(model)
 for(const delta of [0,.04,.13,.8,1.2]){
  c.ball.z+=delta;c.ball.y=y
  const at=c.count
  for(let i=0;i<700;i++)c.update(1/120)
  assert(c.touched&&c.engage===0&&!c.active)
  if(delta===.04)assert.equal(c.count,at)
  if(delta===.8&&y===1.26)assert.equal(c.count-at,2)
  console.log('touch',y,delta,c.count-at,!!c.touched,c.miss.toFixed(3),c.engage.toFixed(2),c.ball.z-c.center.z)
 }
}
for(const speed of [.8,1.75,2]){
 const c=new Pursuit(model,{task:'walk'})
 for(let i=0;i<960;i++){c.ball.z+=speed/120;c.update(1/120)}
 console.log('moving',speed,c.speed,c.count)
 c.beginStop()
 for(let i=0;i<720;i++)c.update(1/120)
 assert(c.stopTrial.done&&Math.abs(c.center.z-c.ball.z)<.12&&Math.abs(c.heading)<.1)
 console.log('walk stop',speed,c.stopTrial.done,c.stopTrial.steps,c.center.z-c.ball.z,c.heading)
}

// An interrupted reach must not mark the new destination as touched.
{
 const c=new Pursuit(model)
 for(let i=0;i<15;i++)c.update(1/120)
 assert(c.engage>0&&!c.touched)
 c.ball.x+=2
 for(let i=0;i<1200;i++){
  c.update(1/120)
  assert(c.ankleError<.001&&Number.isFinite(c.miss))
  if(i<60)assert(!c.touched)
 }
 assert(c.touched&&c.engage===0)
}
for(const speed of [1.75,2]){
 for(const delay of [0,17,33]){
  const c=new Pursuit(model)
  for(let i=0;i<720+delay;i++){
   c.ball.z+=speed/120;c.update(1/120)
  }
  assert(!c.touched&&c.engage<.01)
  c.beginStop()
  for(let i=0;i<720;i++)c.update(1/120)
  console.log('touch stop',speed,delay,c.stopTrial.steps,!!c.touched,c.miss)
  assert(c.stopTrial.done&&c.touched&&c.engage<.01)
 }
}
