import * as T from 'three'
import {readFileSync} from 'node:fs'
import {makeModel,Planner,H,target,metrics,feet} from '../src/solver.js'
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const b={}
for(const n of json.nodes)if(n.translation)b[n.name.replace('mixamorig:','')]=new T.Vector3(...n.translation).multiplyScalar(.01)
const model=makeModel(b)
const ball=t=>target(new T.Vector3(-.27,1.22,.64+.24*t))
const p=new Planner(model,2,ball(0))
let previous=null, crossing=null
console.log('time  z   lean   elbow   hand_mm  foot_mm  com_x  com_z  front_margin_cm')
for(let k=0;k<30;k++){
 const t=(k+1)*H
 p.plan(dt=>ball(k*H+dt))
 const s=p.sample(H,ball(t)),q=s.q,hip=new T.Vector3(...q.slice(0,3))
 // Rough 2D balance diagnostic. Lump head and free arm into upper torso.
 const com=hip.clone().multiplyScalar(.17).addScaledVector(s.t.chest,.46)
 for(let i=0;i<3;i++){
  const [l1,l2]=model.lengths[i],{a,b}=s.chains[i],o=s.t.origins[i]
  const mid=o.clone().addScaledVector(a,l1)
  const end=mid.clone().addScaledVector(b,l2)
  com.addScaledVector(o.clone().lerp(mid,.45),i?.10:.03)
  com.addScaledVector(mid.clone().lerp(end,.50),i?.06:.02)
 }
 // Sole rectangles +-5 cm laterally and [-6,+16] cm forward of ankle.
 const [right,left]=feet
 const w=Math.max(0,Math.min(1,(com.x+.05-right.x)/(left.x-right.x)))
 const front=.16+right.z+(left.z-right.z)*w
 const margin=front-com.z
 if(!crossing && previous && previous.margin>.03 && margin<=.03)
  crossing=t-H+H*(previous.margin-.03)/(previous.margin-margin)
 previous={margin}
 if(k%3===2)console.log([t,ball(t).ball.z,(q[3]+q[5])*180/Math.PI,s.chains[0].bend*180/Math.PI,...metrics(s),com.x,com.z,100*(front-com.z)].map(x=>x.toFixed(3)).join(' '))
 p.advance()
}
if(crossing)console.log('3 cm crossing (s)',crossing.toFixed(3),'minus illustrative 0.55 s lead time',(crossing-.55).toFixed(3))
