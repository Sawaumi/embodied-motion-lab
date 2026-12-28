import {path,evaluatePlan,restStart,duration,FPS,G} from './walk.js'
import {settle} from './finish.js'
import {measure,body} from './burden.js'
import {groundStats} from './ground.js'

import {Line3,Vector3} from 'three'
import {R} from './solver.js'

export function clearance(f){
 const {q,t}=f.pose
 const hip=new Vector3(...q.slice(0,3))
 const nearest=new Line3(hip,t.chest).closestPointToPoint(f.ball,true,new Vector3())
 return nearest.distanceTo(f.ball)-R-.16
}
export function assess(model,result){
 const metrics=measure(model,result,{settled:result.settled})
 if(!metrics)return null
 const ground=groundStats(model,result)
 if(!ground)return null
 const {frames}=result
 const free=Math.min(...frames.map(clearance))
 if(free<0||frames.some(f=>f.pose.g.wrist.z<f.pose.t.origins[0].z))return null
 const avg=fn=>frames.reduce((a,f)=>a+fn(f),0)/frames.length
 const gap=avg(f=>f.ball.z-f.c.z)
 const lean=avg(f=>Math.abs(f.x[0]))*180/Math.PI
 const bend=avg(f=>f.pose.chains[0].bend)*180/Math.PI
 const score=metrics.total-metrics.sums[2]+ground.knee
 const potential=body*G*(frames.at(-1).pose.com.y-frames[0].pose.com.y)
 const restore=Math.max(0,-potential)
 return {result,metrics,potential,restore,score,gap,lean,bend,free,work:ground.positive,braking:-ground.negative,knee:ground.knee,peak:ground.peakMoment}
}
export function cadence(plan,period,lead){
 const start=plan.start.slice(),feet=start.slice(),steps=[]
 const first=plan.steps[0].side
 const origin=path(0,plan.dir,plan.mode)
 for(let i=0;;i++){
  const begin=.2+i*period,lift=begin+.31,land=begin+period-.32
  if(land>duration-.32)break
  const target=path(Math.min(duration,land+lead),plan.dir,plan.mode).sub(origin)
  const side=(first+i)%2,from=feet[side],to=from.clone()
  to.z=target.z
  to.x=target.x+(side?.108:-.108)
  const stride=to.distanceTo(from)
  if(stride<.125)continue
  if(stride>.735||Math.abs(to.z-feet[1-side].z)>.41||(to.x-feet[1-side].x)*(side?1:-1)<.12)return null
  steps.push({side,from,to,begin,lift,land,height:.05+.048*stride,load:.74,scores:null})
  feet[side]=to
 }
 return {...plan,steps,lead,period}
}
export function follow(model,base,finish=false){
 function solve(plan){
  if(!finish&&plan===base.plan)return assess(model,base)
  const result=evaluatePlan(model,plan,null,restStart(model),finish?FPS/2:0)
  const motion=finish?settle(model,result):result
  return motion&&assess(model,motion)
 }
 const candidates=[solve(base.plan)]
 if(base.plan.steps.length)for(const period of [1,1.1,1.18])for(const lead of [.35,.55,.75,.95]){
  const plan=cadence(base.plan,period,lead)
  if(!plan)continue
  try{
   const sample=solve(plan)
   if(sample)candidates.push(sample)
  }catch(error){
   if(!(error instanceof RangeError&&error.message.startsWith("Initial pressure")))throw error
  }
 }
 return candidates.filter(Boolean).sort((a,b)=>a.score-b.score)
}

export function strategies(model,base,finish=false){
 const results=follow(model,base,finish)
 const original=results.find(c=>c.result.plan===base.plan),effort=results[0]
 if(!effort||!original)throw new Error('No valid reference for front tracking')
 // Compare accumulated exertion and leg work in their own units.
 const work=c=>c.work+(finish?c.restore:0)
 const minWork=Math.min(...results.map(work))
 const regret=c=>Math.max(c.score/effort.score-1,(work(c)-minWork)/Math.max(minWork,1))
 const balanced=results.slice().sort((a,b)=>regret(a)-regret(b))[0]
 const upper=c=>c.metrics.sums[0]+c.metrics.sums[1]
 const relaxed=results.filter(c=>c.score<=balanced.score*1.05)
  .sort((a,b)=>upper(a)-upper(b))[0]
 return {original,effort,balanced,relaxed}
}
