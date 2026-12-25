import * as T from 'three'
import {readFileSync} from 'node:fs'
import {makeModel} from '../src/solver.js'
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const b={}
for(const n of json.nodes)if(n.translation)b[n.name.replace('mixamorig:','')]=new T.Vector3(...n.translation).multiplyScalar(.01)
const model=makeModel(b)
import {choose,evaluatePlan} from '../src/walk.js'
import {FPS} from '../src/walk.js'
const V=(...x)=>new T.Vector3(...x)
const sq=x=>x*x,dt=1/FPS,gravity=9.81,body=70
// Moments about a joint under vertical loads. Positive masses point down.
function moment(o,...loads){
 const v=V()
 for(const [m,p] of loads)v.addScaledVector(p.clone().sub(o),m*gravity)
 return Math.hypot(v.x,v.z)
}
function rate(f,last,m){
 const {q,t,chains}=f.pose
 const hip=V(...q.slice(0,3)),shoulder=t.origins[0]
 const elbow=shoulder.clone().addScaledVector(chains[0].a,model.lengths[0][0])
 const wrist=elbow.clone().addScaledVector(chains[0].b,model.lengths[0][1])
 const payload=[m,f.ball],upper=[body*.03,shoulder.clone().lerp(elbow,.45)],lower=[body*.02,elbow.clone().lerp(wrist,.5)]
 const arm=sq(moment(shoulder,upper,lower,payload)/15)+sq(moment(elbow,lower,payload)/10)
 // Lump upper body excluding reaching arm. These are game cost scales.
 const trunk=sq(moment(hip,[body*.47,hip.clone().lerp(t.chest,.83)],upper,lower,payload)/70)
 const leg=[1,2].reduce((s,i)=>{
  const knee=t.origins[i].clone().addScaledVector(chains[i].a,model.lengths[i][0])
  const p=f.feet[i-1].clone();p.z+=f.p.z-f.feet[0].z*f.r-f.feet[1].z*(1-f.r)
  return s+sq(moment(knee,[(body+m)*(i===1?f.r:1-f.r),p])/90)
 },0)
 let move=0
 if(last){
  for(let i=0;i<3;i++)for(const k of ['a','b'])
   move+=sq(chains[i][k].angleTo(last.pose.chains[i][k])/dt/4)
  for(let i=0;i<3;i++)move+=sq((f.x[i]-last.x[i])/dt/2)
 }
 return [arm,trunk,leg,.12*move]
}
function score(name,frames,m,steps=6){
 const sums=[0,0,0,0]
 let err=0
 frames.forEach((f,i)=>{
  err=Math.max(err,...f.err)
  if(i)rate(f,frames[i-1],m).forEach((v,j)=>sums[j]+=dt*v)
 })
 console.log(name,m,...sums.map(v=>v.toFixed(3)),(.15*steps).toFixed(2),(sums.reduce((a,b)=>a+b)+.15*steps).toFixed(3),(1000*err).toFixed(2))
}
console.log('case kg arm trunk knee motion step total max_err_mm')
const plan=choose(-1)
score('track',evaluatePlan(model,plan).frames,0)
for(const i of [2,4,5])plan.steps[i].to.z+=.07
plan.steps[2].land-=.1
for(const step of plan.steps.slice(3))for(const key of ['begin','lift','land'])step[key]-=.1
for(const step of plan.steps)step.height=.05+.048*step.from.distanceTo(step.to)
score('adjust',evaluatePlan(model,plan).frames,0)
const ease=t=>{const u=Math.min(1,Math.max(0,t));return u*u*(3-2*u)}
for(const gap of [.54,.42,.33,.24]){
 const {frames}=evaluatePlan(model,plan,f=>{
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

