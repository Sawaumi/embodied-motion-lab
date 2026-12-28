import {path,FPS,G,initial,restStart,evaluatePlan} from './walk.js'
import {settle} from './finish.js'
import {support,describe} from './stride.js'
import {planPressure} from './pressure.js'
import {assess} from './follow.js'

export function schedule(dir,speed,period,transfer,lead){
 const start=initial(),feet=start.slice(),steps=[]
 const origin=path(0,dir,speed)
 const predicted=t=>path(t,dir,speed).sub(origin)
 for(let i=0;i<24;i++){
  const begin=Math.max(.32,.93-period)+i*period,land=begin+period,lift=i?begin+transfer:.32+Math.max(.22,transfer)
  if(land>7.23)break
  const side=(i+(dir<0?0:1))%2,from=feet[side],to=from.clone()
  const target=predicted(land+period*.5)
  to.z=target.z+lead*Math.min(1,i/2)
  const sign=side?1:-1
  to.x=sign*Math.max(sign*target.x+.07,sign*feet[1-side].x+.105)
  const length=to.distanceTo(from)
  steps.push({side,from,to,begin:i?begin:.10,lift,land,height:.025+.025*length})
  feet[side]=to
 }
 return {adaptive:true,dir,mode:speed,start,steps,period,transfer,lead,support,extended:true}
}
export function trial(model,plan){
 let motion
 try{motion=evaluatePlan(model,plan,null,restStart(model),FPS/2)}
 catch(e){if(e.message.startsWith('Initial pressure'))return {error:'pin'};throw e}
 const flat=settle(model,motion)
 if(!flat)return {error:'settle'}
 const r=planPressure(model,{...flat,plan:{...plan,vault:true}},0)
 if(r.error)return r
 const a=assess(model,r)
 if(!a)return {error:'assess',i:Math.max(...r.frames.flatMap(f=>f.err))}
 return describe(a)
}

// Dimensionless proposal cost. Short steps demand frequent leg reversal,
// while long steps consume geometric reach and increase redirection.
export function adaptiveChoices(model,dir,speed){
 const L=model.lengths[1].reduce((a,b)=>a+b)
 const tau=Math.sqrt(L/G)
 const v=(path(5,dir,speed).z-path(2,dir,speed).z)/3
 return solvePeriods(model,dir,speed,L,tau,rankPeriods(L,v))
}
export function rankPeriods(L,v){
 const tau=Math.sqrt(L/G),periods=[]
 for(let tick=37;tick<=137;tick++){
  const period=tick/100,span=v*period/L
  if(span>=.94)break
  const proxy=(tau/period)**2+.14*span**2/(1-span**2)
  periods.push({period,proxy})
 }
 periods.sort((a,b)=>a.proxy-b.proxy)
 return periods
}
function solvePeriods(model,dir,speed,L,tau,periods){
 const tested=[],valid=[]
 for(const {period,proxy} of periods){
  if(tested.some(t=>Math.abs(t-period)<.04*period))continue
  tested.push(period)
  const transfer=Math.max(4/FPS,Math.min(.4*period,.1*period**2/tau))
  const plan=schedule(dir,speed,period,transfer,.14*L)
  const sample=trial(model,plan)
  if(!sample.error){
   // The full solve can overturn the proxy ranking. Work is scaled by
   // distance; the exertion score already integrates the whole trial.
   const distance=path(7.5,dir,speed).distanceTo(path(0,dir,speed))
   const cost=3*proxy+sample.score/40+sample.work/(70*G*distance)+3*sample.bounce+sample.swing**2/(100*G*L)
   valid.push({...sample,cost})
  }
  if(valid.length===3||tested.length===7)break
 }
 if(!valid.length)throw new Error('当前速度未找到通过接触检查的步序')
 valid.sort((a,b)=>a.cost-b.cost)
 const ordered=valid.slice().sort((a,b)=>a.result.plan.period-b.result.plan.period)
 return {auto:valid[0],shorter:ordered[0],longer:ordered.at(-1),valid}
}
