import {evaluatePlan,restStart,rebuild,ease,FPS,G,HEIGHT} from './walk.js'
import {measure,loadRange,staticHold} from './burden.js'

// Keep contact order and phase times. Only the final landing and load vary.
export function* endings(plan){
 yield plan
 const s=plan.steps.at(-1)
 if(!s)return
 const other=plan.steps.filter(v=>v.side!==s.side).at(-1)?.to??plan.start[1-s.side]
 for(const dz of [-.07,0,.07])for(const load of [.59,.74]){
  if(!dz&&load===s.load)continue
  const to=s.to.clone()
  to.z+=dz
  const stride=to.distanceTo(s.from)
  if(stride>.735||stride<.125||Math.abs(to.z-other.z)>.395)continue
  const last={...s,to,load,height:.05+.048*stride,scores:null}
  yield {...plan,steps:[...plan.steps.slice(0,-1),last]}
 }
}
export function compareEndings(model,base,options){
 const results=[]
 for(const plan of endings(base.plan)){
  const result=plan===base.plan?base:evaluatePlan(model,plan,null,restStart(model))
  const metrics=measure(model,result)
  if(!metrics)continue
  results.push({result,metrics,held:heldEnding(model,result,options)})
 }
 return results
}
export function heldEnding(model,result,options){
 const stopped=settle(model,result,options)
 const metrics=stopped&&measure(model,stopped,{...options,settled:true})
 return metrics?{result:stopped,metrics}:null
}
export function rank(results,holdSeconds,kneeWeight=1){
 if(!Number.isFinite(kneeWeight)||kneeWeight<=0)throw new RangeError('Invalid knee weight')
 if(!Number.isFinite(holdSeconds)||holdSeconds<0)throw new RangeError('Invalid hold duration')
 return results.map(r=>holdSeconds?r.held:r).filter(Boolean).map(r=>{
  const m=r.metrics,k=kneeWeight-1
  const cost=m.total+k*m.sums[2]+(holdSeconds?(m.terminal+k*m.staticKnee)*holdSeconds:0)
  return {...r,cost}
 })
  .filter(r=>Number.isFinite(r.cost)).sort((a,b)=>a.cost-b.cost)
}

// Settle in double support as the known target stops. Clone the
// edited suffix so changing the requested hold never mutates cached playback.
export function settle(model,result,{reserve=.005,maxRate=2.1}={}){
 if(!(reserve>=0&&reserve<.055&&maxRate>=0&&Number.isFinite(maxRate)))
  throw new RangeError('Invalid support limits')
 const {plan,frames:source}=result,last=source.at(-1),n=source.length-1
 const first=n-23
 if(source[first-1].t<(plan.steps.at(-1)?.land??0)+.32)return null
 if(source.slice(n-3).some(f=>f.ball.distanceTo(last.ball)>1e-9))return null
 const frames=source.slice()
 for(let i=first-1;i<=n;i++){
  const old=source[i],w=ease((i-first)/20)
  const c=old.c.clone().lerp(last.c,w)
  const x=old.x.map((a,j)=>a+w*(last.x[j]-a))
  frames[i]={...old,c,x,limit:old.limit+w*(last.limit-old.limit)}
 }
 rebuild(model,frames,first)
 const ranges=[]
 for(let i=first-1;i<=n;i++){
  const f=frames[i],c=f.c
  const acc=frames[i-1].c.clone().add(frames[Math.min(i+1,n)].c).addScaledVector(c,-2)
  f.p=c.clone().addScaledVector(acc,-HEIGHT*FPS*FPS/G)
  const range=loadRange(f,f.p,reserve)
  if(!range)return null
  ranges.push(range)
 }
 const start=first-1
 const loads=planLoads(ranges,frames[start-1].r,maxRate/FPS,
  range=>staticHold(model,last,range).load,
  (i,target)=>source[start+i].r+ease((i-1)/20)*(target-source[start+i].r))
 if(!loads)return null
 loads.forEach((r,i)=>frames[start+i].r=r)
 return {plan,frames,settled:true}
}

// Reachable loads form an interval. The final four samples share one value.
// Backtrack from the cheapest reachable hold, preserving the preferred curve
// wherever it can still reach the selected terminal load.
export function planLoads(ranges,initial,delta,choose,prefer){
 const stop=ranges.length-4,reachable=[]
 let lo=initial,hi=initial
 for(const [i,[a,b]] of ranges.entries()){
  const step=i>stop?0:delta
  lo=Math.max(a,lo-step)
  hi=Math.min(b,hi+step)
  if(lo>hi)return null
  reachable.push([lo,hi])
 }
 const target=choose([lo,hi])
 const values=ranges.map(()=>target)
 for(let i=stop-1;i>=0;i--){
  const [a,b]=reachable[i],next=values[i+1]
  values[i]=Math.max(a,next-delta,Math.min(b,next+delta,prefer(i,target)))
 }
 return values
}
