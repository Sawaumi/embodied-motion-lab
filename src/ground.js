import {ANKLE} from './walk.js'
import {G,FPS} from './walk.js'
import {body} from './burden.js'
import {verticalStats} from './vertical.js'

// Split the point-mass reaction along the two foot-to-CoM lines. A common
// pressure offset preserves the prescribed load ratio and resultant CoP.
export function reactions(model,f,s){
 const c=f.pose.com
 if(!(s.normal>0&&s.margin>=-1e-8&&c.y>0&&f.r>=0&&f.r<=1))return null
 const offset=s.p.clone().sub(f.feet[1].clone().lerp(f.feet[0],f.r))
 const legs=[]
 for(let j=0;j<2;j++){
  const share=j===0?f.r:1-f.r
  if(share===0){legs.push(null);continue}
  if(!f.reaction&&Math.abs(f.feet[j].y-ANKLE)>1e-6)return null
  const p=f.reaction?f.reaction[j]:f.feet[j].clone().add(offset).setY(0)
  if(!p)return null
  const force=c.clone().sub(p).multiplyScalar(body*share*s.normal/c.y)
  const knee=f.pose.t.origins[j+1].clone().addScaledVector(f.pose.chains[j+1].a,model.lengths[j+1][0])
  const moment=p.clone().sub(knee).cross(force).length()
  legs.push({p,force,moment,friction:Math.hypot(force.x,force.z)/force.y})
 }
 return legs
}

export function groundStats(model,result,stats=verticalStats(result)){
 if(!stats)return null
 const frames=result.frames
 let knee=0,peakMoment=0,positive=0,negative=0,friction=0
 const samples=[]
 for(const [i,f] of frames.entries()){
  const legs=reactions(model,f,stats.samples[i])
  if(!legs)return null
  const prev=(frames[i-1]??f).pose.com,next=(frames[i+1]??f).pose.com
  const velocity=next.clone().sub(prev).multiplyScalar(FPS/2)
  let cost=0
  for(const leg of legs){
   if(!leg)continue
   const power=leg.force.dot(velocity)
   positive+=Math.max(0,power)/FPS
   negative+=Math.min(0,power)/FPS
   cost+=(leg.moment/90)**2
   peakMoment=Math.max(peakMoment,leg.moment)
   friction=Math.max(friction,leg.friction)
  }
  if(i)knee+=cost/FPS
  samples.push({legs,verticalRatio:stats.samples[i].normal/G})
 }
 return {samples,knee,peakMoment,positive,negative,friction}
}
