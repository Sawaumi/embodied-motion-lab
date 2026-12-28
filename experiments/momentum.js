import assert from 'node:assert/strict'
import {stop,cruise,defaults} from '../src/momentum.js'
function close(a,b){assert(Math.abs(a-b)<1e-7,[a,b].join(' vs '))}
for(const params of [{},{force:240},{force:200},{mu:.28},{loss:0},{effort:4},{ankle:60}]){
 const c={...defaults,...params},K=v=>.5*c.mass*v*v
 for(const v of [0,.26,.8,1.25,1.5,1.75,2]){
  const plan=stop(v,c),q=cruise(v,c)
  const check=r=>{
   assert(r.maxForce<=Math.min(c.force,c.mu*c.mass*9.81)+1e-7)
   assert(r.ankle<=c.ankle+1e-7)
   assert(r.collision>=0&&r.negative>=-1e-7&&r.positive>=-1e-7)
   if(r.impulse!==undefined)close(r.impulse,c.mass*(r.v-r.incoming))
   if(!c.loss)close(r.collision,0)
  }
  if(plan){
   let u=v
   for(const r of [...plan.path,plan.end]){
    check(r)
    close(K(u)+r.positive-r.negative-r.collision,K(r.v))
    u=r.v
   }
   close(u,0)
  }
  if(q){
   check(q)
   close(q.start,q.v);close(q.foot/q.t,v)
   close(q.positive-q.negative,q.collision)
  }
  if(!Object.keys(params).length){
   assert(plan&&(!v||q))
   console.log(v,plan.path.length,plan.end.x,q?.foot)
  }
 }
}
assert.equal(stop(.26).path.length,0)
assert.equal(stop(0).path.length,0)
const stops=[310,240,200].map(force=>stop(1.75,{force}))
// A comfort penalty can select extra steps even with ample force.
// Lower force must still extend the stop, even if step counts tie.
assert(stops.every((p,i)=>p&&(!i||p.path.length>=stops[i-1].path.length&&p.end.x>stops[i-1].end.x)))
assert.equal(stop(2,{force:140}),null)
const lossless=stop(1.75,{loss:0})
console.log('no impact loss',lossless.path.length,lossless.end.x)
assert(lossless.path.every(s=>s.collision===0))
assert(lossless.end.x>stops[0].end.x)
