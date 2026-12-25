import * as T from 'three'
import {readFileSync} from 'node:fs'
import {makeModel,Planner,H,path,target,metrics,PERIOD} from '../src/solver.js'
import {benchmark} from '../src/benchmark.js'
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const b={}
for(const n of json.nodes)if(n.translation)b[n.name.replace('mixamorig:','')]=new T.Vector3(...n.translation).multiplyScalar(.01)
const model=makeModel(b)
for(const mode of [0,1,2]){
 const at=t=>target(path(3,t))
 const p=new Planner(model,mode,at(0))
 for(let k=0;k<72;k++){
  p.plan(dt=>at(k*H+dt))
  const x=p.sample(H,at(k*H+H)),e=metrics(x)
  if(k%12===0)console.log(mode,k,'hip',x.q.slice(0,3).map(v=>v.toFixed(2)),'lean',Math.round((x.q[3]+x.q[5])*57),'elbow',Math.round(x.chains[0].bend*57),'mm',e.map(x=>x.toFixed(3)))
  if(![...e,...x.q].every(Number.isFinite))throw Error('nonfinite')
  p.advance()
 }
}
for(const track of [1,2,3]){
 const run=benchmark(model,track)
 let v
 do{v=run.next()}while(!v.done)
 console.log('track',track,'mean plan ms, frame ms, hand mm, foot mm / peak')
 for(const row of v.value)if(!(row[2].max<1 && row[3].max<.02))throw Error("preset contact error")
 for(const row of v.value)console.log(row.map(a=>a.avg.toFixed(4)+'/'+a.max.toFixed(4)).join(' '))
}
for (let m=0;m<3;m++){
 const p=new Planner(model,m,target(path(3,0)))
 for(const x of [-.85,.34])for(const y of [.18,2.05])for(const z of [.28,1.24]){
  const g=target(new T.Vector3(x,y,z))
  for(let tick=0;tick<6;tick++){
   p.plan(()=>g)
   const sample=p.sample(H*.5,g)
   if(![...metrics(sample),...sample.state].every(Number.isFinite))throw Error('nonfinite at extreme')
   p.advance()
  }
 }
}
console.log('manual stress test OK')
