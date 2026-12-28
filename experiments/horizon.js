import * as T from 'three'
import {readFileSync} from 'node:fs'
import {makeModel} from '../src/solver.js'
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const b={}
for(const n of json.nodes)if(n.translation)b[n.name.replace('mixamorig:','')]=new T.Vector3(...n.translation).multiplyScalar(.01)
const model=makeModel(b)
import assert from 'node:assert/strict'


import {Pursuit as V5} from '../src/controller.js'
import {Embodied} from '../src/embodied.js'
import {Whole} from '../src/whole.js'
const Pursuit=process.env.TEST_V7?Whole:process.env.TEST_V6?Embodied:V5

function tick(c){
 const step=c.active,prior=step?.to.clone()
 c.update(1/120)
 assert(c.ankleError<.001&&Number.isFinite(c.miss))
 assert(c.r>=0&&c.r<=1)
 if(step&&step===c.active){
  assert(prior.distanceTo(step.to)<=(step.rateLimit??0)/120+1e-10)
  const fixed=1-step.side
  if(step.pivot){
   const a=c.yaw[fixed]
   assert(c.feet[fixed].clone().add(new T.Vector3(.14*Math.sin(a),0,.14*Math.cos(a))).distanceTo(step.anchor)<1e-8)
  }else assert(c.feet[fixed].equals(step.state.feet[fixed]))
  if(c.feet[step.side].y>0)assert.equal(c.r,step.side)
 }
}

// Sagittal LIPM consistency check. Use the whole sole even at heel strike:
// violations here cannot be explained by a more restrictive rolling contact.
let benchmark
for(const speed of process.env.FAST_CHECK?[1.75]:[1.25,1.75,2]){
 const buckets={}
 for(let delay=0;delay<48;delay+=4){
  const c=new Pursuit(model,{task:"carry"}),hz=120

  for(let i=0;i<15*hz+delay;i++){
   const n=i-delay
   if(n<10*hz)c.ball.z+=speed/hz
   if(n===6*hz)c.ball.z+=.8
   if(n===10*hz)c.beginStop()
   const key=n<4*hz?null:n<6*hz?'walk':n<8*hz?'pull':n<10*hz?null:c.planner.halt?'stop':'return'
   const z=c.center.z,v=c.motion?.z??0
   const prior=c.planner.acc.z
   tick(c)
   if(!key||c.stopTrial?.done)continue
   const a=(c.motion.z-v)*hz
   const pressure=z-c.planner.config.height*a/9.81
   const f=c.feet.filter(x=>x.y<1e-7).map(x=>x.z)
   const error=Math.max(0,Math.min(...f)-.06-pressure,pressure-Math.max(...f)-.145)
   const b=buckets[key]??={sum:0,bad:0,n:0,infeasible:0,peak:0,back:0,steps:0}
   if(key==='stop'){
    // Previous realized state is fixed. Can any next acceleration meet
    // the force, jerk and flat-foot bounds at this sample?
    const {height,force,mass,mu}=c.planner.config
    const limit=Math.min(force/mass,mu*9.81)
    const lo=Math.max(-limit,prior-24/hz,(z-Math.max(...f)-.145)*9.81/height)
    const hi=Math.min(limit,prior+24/hz,(z-Math.min(...f)+.06)*9.81/height)
    b.infeasible+=Number(lo>hi+1e-8)
   }
   b.sum+=error;b.bad+=Number(error>.02);b.n++;b.peak=Math.max(b.peak,error)
   if(key==='return')b.back+=Math.max(0,z-c.center.z)
  }
  const s=c.stopTrial
  buckets.return.steps+=s.steps-s.brakeSteps
  assert(s.done&&c.miss<.025)
 }
 if(speed===1.75)benchmark=buckets
 for(const [k,b] of Object.entries(buckets))console.log(speed,k,'mean cm',+(100*b.sum/b.n).toFixed(2),'outside %',Math.round(100*b.bad/b.n),'max cm',Math.round(100*b.peak),'back cm',Math.round(100*b.back/12),'steps',+(b.steps/12).toFixed(2),'infeasible %',k==='stop'?Math.round(100*b.infeasible/b.n):'—')
}

 {
  const buckets=benchmark
  assert(buckets.walk.bad/buckets.walk.n<.2)
  assert(buckets.pull.bad/buckets.pull.n<.4)
  assert(buckets.stop.sum/buckets.stop.n<.08)
 }
