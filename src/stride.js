import {ease,footAt,path,FPS,duration,restStart,evaluatePlan} from './walk.js'
import {assess,strategies} from './follow.js'
import {settle} from './finish.js'
import {smoothHeight} from './vertical.js'

// A double-support interval connects two swings. Roll across the support
// foot while the other foot is airborne, without a second push at landing.
export function support(plan,t){
 const feet=plan.start.slice()
 let r=.5,z=.038,phase='双脚支撑',current=null
 for(const [i,s] of plan.steps.entries()){
  if(t<s.begin)break
  current=s
  const next=plan.steps[i+1],stance=s.side
  const back=s.to.z<s.from.z
  const a=back?.131:-.027,b=back?-.027:.131
  if(t<s.lift){
   const v=(t-s.begin)/(s.lift-s.begin),u=ease(v)
   if(!i){
    const peak=.5+(.5-stance)*.4
    r=v<.33?.5+(peak-.5)*ease(v/.33):peak+(stance-peak)*ease((v-.33)/.67)
   }else r+=(stance-r)*u
   z+=(a-z)*u
   phase='转移负载'
   break
  }
  feet[s.side]=footAt(s,t)
  if(t<s.land){
   const u=(t-s.lift)/(s.land-s.lift)
   r=stance;z=a+(b-a)*(.65*u+.35*ease(u))
   phase=s.side?'左脚摆动':'右脚摆动'
   break
  }
  r=stance;z=b
  if(!next||next.begin>s.land+.01){
   const u=ease((t-s.land)/.36)
   r+=(.5-r)*u;z+=(.052-z)*u
   phase=u<1?'落地承重':'双脚支撑'
  }
 }
 const p=feet[1].clone().lerp(feet[0],r).setY(0)
 p.z+=z
 const center=path(Math.min(t+.32,duration),plan.dir,plan.mode).x+.22
 const initial=(2*r-1)*.032
 const shift=Math.max(-.041,Math.min(.041,center-p.x))
 p.x+=initial+(shift-initial)*ease((t-.55)/.65)
 return {adaptive:plan.adaptive,fastStart:plan.adaptive||plan.mode==='brisk',feet,p,r,phase,current,effort:true}
}

export function stride(plan,period,lead,width=.132,transfer=.32,extended=false){
 const fast=plan.mode==='brisk'
 const reach=extended?(fast?1.44:1.02):(fast?1.04:.76)
 const separation=extended?(fast?.76:.54):(fast?.55:.42)
 const feet=plan.start.slice(),steps=[]
 const origin=path(0,plan.dir,plan.mode)
 for(let i=0;plan.steps.length;i++){
  const begin=i===0?.10:.32+i*period,lift=.32+i*period+transfer,land=.32+(i+1)*period
  if(land>duration-.25)break
  const target=path(land,plan.dir,plan.mode).sub(origin)
  const side=(plan.steps[0].side+i)%2,from=feet[side],to=from.clone()
  to.z=target.z+lead*.26*Math.min(1,.36+.24*i)
  const sign=side?1:-1
  const mid=path(Math.min(duration,land+period*.5),plan.dir,plan.mode).x-origin.x
  to.x=sign*Math.max(sign*mid+width/2,sign*feet[1-side].x+.115)
  const length=to.distanceTo(from)
  if(length<.115)continue
  if(length>reach||Math.abs(to.z-feet[1-side].z)>separation||(to.x-feet[1-side].x)*(side?1:-1)<.105)return null
  steps.push({side,from,to,begin,lift,land,height:.025+.025*length})
  feet[side]=to
 }
 return {...plan,steps,period,lead,width,transfer,extended,support}
}

export function evaluateStride(model,plan){
 if(!plan)return null
 const trajectory=evaluatePlan(model,plan,null,restStart(model),FPS/2)
 const stopped=settle(model,trajectory)
 if(!stopped)return null
 return assess(model,smoothHeight(model,stopped))
}

export function gaitStats(result){
 const {frames,plan}=result
 const cruise=frames.slice(FPS,6*FPS+1)
 const range=values=>Math.max(...values)-Math.min(...values)
 const speed=cruise.slice(1).map((f,i)=>(f.c.z-cruise[i].c.z)*FPS)
 const lateral=cruise.map(f=>f.c.x-(f.ball.x+.22))
 const heights=cruise.map(f=>f.pose.com.y)
 const swing=Math.max(...frames.slice(1).flatMap((f,i)=>f.feet.map((p,j)=>p.distanceTo(frames[i].feet[j])*FPS)))
 return {hip:range(cruise.map(f=>f.pose.q[1])),swing,sway:range(lateral),bounce:range(heights),variation:range(speed)}
}

export function describe(c){
 const gait=gaitStats(c.result)
 const angles=c.result.frames.map(f=>f.pose.chains[0].bend)
 const armRate=Math.max(...angles.slice(1).map((v,i)=>Math.abs(v-angles[i])*FPS))
 return {...c,...gait,armRate}
}

export function strideChoices(model,base){
 const {options,...choices}=candidates(model,base)
 return choices
}
function candidates(model,base){
 const fast=base.plan.mode==="brisk"
 const reference=fast?null:describe(strategies(model,base,true).balanced)
 const options=[]
 if(base.plan.steps.length)for(const period of fast?[.5,.53,.56]:[.95,1.05,1.12]){
  for(const lead of fast?[.75,.95,1.15]:[.45,.85,1.1,1.3]){
   const plan=stride(base.plan,period,lead,.14,fast?.15:.26)
   if(!plan)continue
   try{
    const sample=evaluateStride(model,plan)
    if(sample)options.push(describe(sample))
   }catch(e){
    if(!(e instanceof RangeError&&e.message.startsWith('Initial pressure')))throw e
   }
  }
 }
 if(!options.length)return {reference,fluid:reference,compact:reference,long:reference}
 // Soft preferences expressed in the same units across all candidate plans.
 const cost=c=>c.score+(c.work+c.restore)/60+c.swing**2*.2+c.bounce*15+c.sway*5
 const best=xs=>xs.reduce((a,b)=>cost(a)<=cost(b)?a:b)
 const minimum=best(options)
 // Within a small cost band, favour lower sustained upper-body effort.
 const torso=c=>c.metrics.sums[0]+c.metrics.sums[1]
 const fluid=options.filter(c=>cost(c)<=cost(minimum)*1.015)
  .reduce((a,b)=>torso(a)<=torso(b)?a:b)
 const near=options.filter(c=>cost(c)<=cost(fluid)*1.1)
 const compact=near.reduce((a,b)=>torso(a)<=torso(b)?a:b)
 const long=best(options.filter(c=>c.result.plan.period===Math.max(...options.map(v=>v.result.plan.period))))
 return {reference:reference??fluid,fluid,compact,long,options}
}

import {planPressure} from './pressure.js'

// Lock the step sequence for the two contact experiments.
export function walkingChoices(model,base){
 const {reference,fluid,options,compact,long}=candidates(model,base)
 if(!options&&reference)return {reference,fluid,prototype:fluid,roll:fluid,vault:reference,compact,long}
 if(!options)throw new Error('无可行步序')
 const cache=new Map()
 function solve(c,n){
  if(!cache.has(c))cache.set(c,{})
  const entry=cache.get(c)
  if(!(n in entry)){
   const r=planPressure(model,c.result,n)
   const sample=!r.error&&assess(model,r)
   entry[n]=sample&&describe(sample)
  }
  return entry[n]
 }
 const ranked=[...(base.plan.mode==='brisk'?[compact]:[]),fluid,...options.slice().sort((a,b)=>a.score-b.score)]
 const prototype=ranked.find(c=>solve(c,40)&&solve(c,0))
 if(!prototype)throw new Error('没有通过足底复核的步序')
 const current=solve(prototype,40)
 let extended,arc
 function longer(){
  if(extended)return extended
  const fast=base.plan.mode==='brisk'
  if(fast||base.plan.mode==='cruise'){
   // Increase time between contacts at fixed target speed. Give slow
   // walking more time in double support, quick walking more swing time.
   for(const period of fast?[.645,.61]:[1.32,1.28]){
    const plan=stride(base.plan,period,1.55,.14,fast?.14:.42,true)
    const c=evaluateStride(model,plan)
    if(c&&(extended=solve(c,0))){
     arc=solve({result:{...c.result,plan:{...plan,vault:true}}},0)
     return extended
    }
   }
  }
  return solve(long,40)||current
 }
 return {prototype,reference:base.plan.mode==='brisk'?prototype:reference,
  fluid:current,roll:solve(prototype,0),
  get compact(){return solve(compact,40)||current},
  get vault(){const prior=longer();return arc||prior},
  get long(){return longer()}}
}
