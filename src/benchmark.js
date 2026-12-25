import {Planner,H,metrics,path,target,PERIOD,names} from './solver.js'
export function stats(xs){
 const sorted=xs.slice().sort((a,b)=>a-b)
 return {avg:xs.reduce((a,b)=>a+b,0)/xs.length,p95:sorted[Math.ceil(.95*xs.length)-1],max:sorted.at(-1)}
}
export function* benchmark(model,track){
 // Alternate order to reduce warm-up bias. One planning tick per five display samples.
 const data=names.map(()=>[[],[],[],[]])
 const frames=Math.round(PERIOD/H)
 const planners=names.map((_,m)=>new Planner(model,m,target(path(track,-8*H))))
 for(let k=-8;k<frames;k++){
  const predict=t=>target(path(track,k*H+t))
  for(let j=0;j<3;j++){
   const m=(k+9+j)%3,p=planners[m],d=data[m]
   const targets=Array.from({length:5},(_,i)=>predict((i+1)*H/5))
   const start=performance.now();p.plan(predict);const split=performance.now()
   const samples=targets.map((g,i)=>p.sample((i+1)*H/5,g))
   const end=performance.now()
   if(k>=0){
    d[0].push(split-start); d[1].push((end-split)/5)
    for(const s of samples){
     const [hand,feet]=metrics(s)
     d[2].push(hand);d[3].push(feet)
    }
   }
   p.advance()
  }
  yield (k+9)/(frames+8)
 }
 return data.map(ds=>ds.map(stats))
}
