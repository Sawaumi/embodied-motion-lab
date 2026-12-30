import assert from 'node:assert/strict'
import {Route} from '../src/route.js'
import {model,dt} from './xbot.js'

const fmt=a=>a.map(x=>x.toFixed(3)).join(' ')
// Sample a full cycle of stop requests. The destination estimate alone
// does not tell how far the body actually moved after the command.
function stop(v,phase,options){
 const c=new Route(model,options)
 c.walkAt(v)
 for(let i=0;i<712+phase;i++)c.update(dt)
 const origin=c.center.clone(),dir=c.motion.clone().normalize()
 const initial=c.speed
 c.beginStop()
 const planned=c.goal.clone().sub(origin).dot(dir)
 let distance,duration,regain=0,peak=0,maxShear=0,lean=1,hip=2,maxVz=0,reverse=0
 for(let i=0;i<1450;i++){
  const before=c.speed,prev=c.pose
  c.update(dt)
  const travelled=c.center.clone().sub(origin).dot(dir)
  if(c.speed>.2)regain+=Math.max(0,c.speed-before)
  if(c.speed<.1&&distance==null){distance=travelled;duration=(i+1)*dt}
  if(c.speed>initial*.4)lean=Math.min(lean,c.dynamics.chest[0])
  maxVz=Math.max(maxVz,Math.abs(prev.q[1]-c.pose.q[1])/dt)
  hip=Math.min(hip,c.pose.q[1])
  peak=Math.max(peak,travelled)
  reverse=Math.max(reverse,peak-travelled)
  const shear=c.planner.acc.length()
  maxShear=Math.max(maxShear,shear)
  assert(shear<=c.planner.config.mu*9.81*c.normal+1e-6)
  if(c.flight)assert(Math.abs(c.speed-before)<1e-7)
  if(!c.active&&c.speed<.01)break
 }
 assert(!c.active&&c.speed<.01)
 return {initial,planned,distance,duration,regain,reverse,maxShear,lean:lean*180/Math.PI,hip,maxVz}
}
for(const v of [1.25,1.75,2.6,3.5,4.4,5.5,6.5]){
 const rows=Array.from({length:8},(_,i)=>stop(v,i*4))
 const range=k=>fmt([Math.min(...rows.map(r=>r[k])),Math.max(...rows.map(r=>r[k]))])
 console.log(v,Object.keys(rows[0]).map(k=>k+'='+range(k)).join(' '))
 for(const r of rows){
  assert(r.regain<.035&&r.reverse<.015,`unexpected reacceleration ${JSON.stringify(r)}`)
  if(v===6.5)assert(r.distance>=4.5&&r.distance<=6.5&&r.lean<-.5&&r.hip<.96&&r.maxVz<1.4,`sprint stop ${JSON.stringify(r)}`)
 }
}

const normal=stop(6.5,4),slick=stop(6.5,4,{mu:.3}),weaker=stop(6.5,4,{force:215})
console.log('6.5 m/s, normal / slick / lower strength, m',fmt([normal.distance,slick.distance,weaker.distance]))
assert(slick.distance>normal.distance+1&&weaker.distance>normal.distance+1)
