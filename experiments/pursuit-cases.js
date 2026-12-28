import * as T from 'three'
import {readFileSync} from 'node:fs'
import {makeModel} from '../src/solver.js'
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const b={}
for(const n of json.nodes)if(n.translation)b[n.name.replace('mixamorig:','')]=new T.Vector3(...n.translation).multiplyScalar(.01)
const model=makeModel(b)
import assert from 'node:assert/strict'


export function verifyChase(Chase){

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
for(const [x,z] of [[-.18,.56],[0,4],[0,-4],[4,0],[-4,0],[2,2],[0,0]]){
 const c=new Chase(model)
 c.ball.set(x,1.26,z)
 for(let i=0;i<1440;i++)tick(c)
 console.log(x,z,c.count,c.phase,c.miss)
 assert(c.miss<.025&&!c.active)
 if(x===-.18)assert.equal(c.count,0)
}
let lastSpan=0,lastTransfer=Infinity
for(const v of [.26,.8,1.75,-1.5]){
 const c=new Chase(model)
 for(let i=0;i<2400;i++){
  if(i<960)c.ball.z+=v/120
  else if(i<1320)c.ball.x-=1.3/120
  else if(i<1680)c.ball.z-=v/120
  tick(c)
  if(i===959){
   console.log('tracking',v,c.active?.span,c.active?.transfer,c.miss)
   if(v>0){
    assert(c.miss<.025)
    assert(c.active.span>lastSpan&&c.active.transfer<lastTransfer)
    lastSpan=c.active.span
    lastTransfer=c.active.transfer
   }
  }
 }
 assert(c.miss<.025&&!c.active)
}
const c=new Chase(model)
for(let i=1;i<=32;i++){
 c.ball.set(3*Math.sin(i*1.6),1.26,3*Math.cos(i*2.8))
 for(let k=0;k<1080;k++)tick(c)
 assert(c.miss<.025,'miss '+i+' '+c.miss)
}

const push=new Chase(model)
push.update(1/120)
push.motion.z=1.25
push.update(1/120)
assert(push.active?.brake)
for(let i=0;i<960;i++)tick(push)
console.log('recovery',push.count,push.miss)
assert(!push.active&&push.miss<.025)
for(const end of [952,965,982,996]){
 const stop=new Chase(model)
 let brakes=0
 for(let i=0;i<1800;i++){
  if(i<end)stop.ball.z+=1.75/120
  tick(stop)
  if(stop.active?.brake&&stop.elapsed<.009)brakes++
 }
 console.log('stop',end,brakes,stop.miss)
 assert(!stop.active&&stop.miss<.025)
}
}
