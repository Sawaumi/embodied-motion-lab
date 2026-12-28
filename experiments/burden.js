import * as T from 'three'
import {readFileSync} from 'node:fs'
import {makeModel} from '../src/solver.js'
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const b={}
for(const n of json.nodes)if(n.translation)b[n.name.replace('mixamorig:','')]=new T.Vector3(...n.translation).multiplyScalar(.01)
const model=makeModel(b)
import {referencePlan,adjustedPlan} from './reference.js'
import {choose,evaluatePlan} from '../src/walk.js'
import {FPS} from '../src/walk.js'
import {rate} from '../src/burden.js'
const dt=1/FPS
function score(name,frames,m,steps=6){
 const sums=[0,0,0,0]
 let err=0
 frames.forEach((f,i)=>{
  err=Math.max(err,...f.err)
  if(i)rate(model,f,frames[i-1],m).forEach((v,j)=>sums[j]+=dt*v)
 })
 console.log(name,m,...sums.map(v=>v.toFixed(3)),(.15*steps).toFixed(2),(sums.reduce((a,b)=>a+b)+.15*steps).toFixed(3),(1000*err).toFixed(2))
}
console.log('case kg arm trunk knee motion step total max_err_mm')
const plan=referencePlan()
score('track',evaluatePlan(model,plan).frames,0)
const adjusted=adjustedPlan()
score('adjust',evaluatePlan(model,adjusted).frames,0)
const ease=t=>{const u=Math.min(1,Math.max(0,t));return u*u*(3-2*u)}
for(const gap of [.54,.42,.33,.24]){
 const {frames}=evaluatePlan(model,adjusted,f=>{
  const z=.54+(gap-.54)*ease(f.t/.8)*ease((7.5-f.t)/.8)
  f.ball.set(f.c.x-.24,1.20,f.c.z+z)
 })
 for(const m of [.2,2])score('carry'+gap,frames,m)
}
for(const z of [.75,.80,.85]){
 for(const step of [0,1]){
  const p=choose(0);p.steps.length=step
  const {frames}=evaluatePlan(model,p,f=>f.ball.set(-.22,1.25,z))
  for(const t of [1.6,3,7.5])score('hold'+z+'_'+step+'_'+t,frames.slice(0,1+Math.round(FPS*t)),0,step)
 }
}
