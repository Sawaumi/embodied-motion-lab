import * as T from 'three'
import {readFileSync} from 'node:fs'
import {makeModel} from '../src/solver.js'
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const b={}
for(const n of json.nodes)if(n.translation)b[n.name.replace('mixamorig:','')]=new T.Vector3(...n.translation).multiplyScalar(.01)
const model=makeModel(b)
import assert from 'node:assert/strict'


import {Chase} from '../src/chase.js'

import {adaptiveChoices} from '../src/adaptive.js'
const deg=180/Math.PI
function stats(label,rows,hz){
 const h=rows.map(r=>100*r.pose.q[1])
 const v=h.slice(1).map((y,i)=>(y-h[i])*hz)
 const min=Math.min(...rows.map(r=>r.pose.chains[1+r.support].bend*deg))
 const span=Math.max(...h)-Math.min(...h),peak=Math.max(...v.map(Math.abs))
 console.log(label,{hipRangeCm:span,peakHipCmSec:peak,minSupportKnee:min})
 return {span,peak,min}
}
const c=new Chase(model),live=[],contacts=[]
for(let i=0;i<960;i++){
 c.ball.z+=1.75/120
 c.update(1/120)
 if(i<500)continue
 const {pose,active:s}=c
 live.push({pose,support:1-s.side})
 if(c.elapsed<.009){
  contacts.push({index:live.length-1,lead:1-s.side,rear:s.side,angle:c.angles[s.side]})
 }
}
const {span,peak,min}=stats('live',live,120)
assert(span<6&&peak<65&&min<21)
function phases(rows,contacts,hz){
 const values=[]
 for(const {index,lead,rear,angle} of contacts){
  const loading=rows[index+Math.round(.075*hz)]
  if(!loading)continue
  const {pose}=rows[index]
  values.push([pose.chains[rear+1].bend*deg,pose.chains[lead+1].bend*deg,
   loading.pose.chains[lead+1].bend*deg,angle*deg])
 }
 assert(values.length>=4)
 const mean=values[0].map((_,i)=>values.reduce((a,v)=>a+v[i],0)/values.length)
 console.log('rear, leading, leading +75 ms, rear heel roll (deg)',mean)
 assert(mean[2]>mean[1]&&mean[3]>0)
 return mean
}
assert(phases(live,contacts,120)[0]<32)
const {frames,plan}=adaptiveChoices(model,0,1.75).auto.result
const offline=frames.map(f=>({pose:f.pose,support:f.r>.5?0:1}))
stats('offline',offline.slice(120,300),60)
phases(offline,plan.steps.filter(s=>s.land>=2&&s.land<5).map(s=>{
 const index=frames.findIndex(f=>f.t>=s.land-1e-8)
 return {index,lead:s.side,rear:1-s.side,angle:frames[index].angles[1-s.side]}
}),60)
