import * as T from 'three'
import {readFileSync} from 'node:fs'
import {makeModel} from '../src/solver.js'
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const b={}
for(const n of json.nodes)if(n.translation)b[n.name.replace('mixamorig:','')]=new T.Vector3(...n.translation).multiplyScalar(.01)
const model=makeModel(b)
import {referencePlan} from './reference.js'
import {evaluatePlan} from '../src/walk.js'
const deg=180/Math.PI
console.log('case lift peak_t lean total_lean dz dx elbow upper_from_vertical err_mm max_reach cop_mm')
function run(name,edit,goal){
 const plan=referencePlan()
 const [a,b,c,d,e]=plan.steps
 edit?.(plan.steps)
 const {frames}=evaluatePlan(model,plan,goal)
 const win=frames.filter(f=>f.t>=d.lift&&f.t<=d.land)
 const peak=win.reduce((p,f)=>p.x[0]>f.x[0]?p:f)
 const max=(arr,fn)=>Math.max(...arr.map(fn))
 if(name==='base'){
  console.log(c,d)
  console.log(peak.t,peak.x,peak.c,peak.ball,peak.pose.t.origins[0],peak.pose.g.wrist,peak.feet)
 }
 console.log(name,...[d.lift,peak.t,peak.x[0]*deg,max(frames,f=>f.x[0]*deg),peak.ball.z-peak.c.z,peak.ball.x-peak.c.x,peak.pose.chains[0].bend*deg,Math.acos(-peak.pose.chains[0].a.y)*deg,max(frames,f=>Math.max(...f.err)*1000),max(win,f=>f.pose.t.origins[0].distanceTo(f.pose.g.wrist)),max(frames,f=>f.check.distanceTo(f.p)*1000)].map(v=>+v.toFixed(3)))
}
run('base')
run('prep-150',s=>{s[3].lift-=.15;s[3].land-=.15})
run('third-100',s=>{s[2].land-=.1;s[3].begin-=.1;s[3].lift-=.1;s[3].land-=.1})
run('third+7cm',s=>{s[2].to.z+=.07})
run('third+14cm',s=>{s[2].to.z+=.14})
run('closer',null,f=>f.ball.z-=.18)
run('carry',null,f=>f.ball.set(f.c.x-.24,1.20,f.c.z+.33))
run('third+fifth',s=>{s[2].to.z+=.07;s[4].to.z+=.07})
run('earlier sequence',s=>{s[2].land-=.1;for(const step of s.slice(3))for(const key of ['begin','lift','land'])step[key]-=.1})
run('both',s=>{s[2].to.z+=.07;s[4].to.z+=.07;s[2].land-=.1;for(const step of s.slice(3))for(const key of ['begin','lift','land'])step[key]-=.1})
run('grid',s=>{for(const i of [2,4,5])s[i].to.z+=.07;s[2].land-=.1;for(const step of s.slice(3))for(const key of ['begin','lift','land'])step[key]-=.1
 for(const step of s)step.height=.05+.048*step.from.distanceTo(step.to)
})
