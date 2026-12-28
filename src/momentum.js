// V5 sagittal experiment. SI units. Fixed COM height, one pressure point
// per stance. The impulse at exchange is a separate horizontal loss model.
export const defaults={mass:70,height:.99,mu:.62,force:310,ankle:96,loss:1,effort:1,braking:.25,leg:1,length:.89}
// Two extra degrees of excursion per leg, measured about vertical.
export const reachLimit=c=>2*c.length*Math.sin(Math.asin(.4)+2*Math.PI/180)
const g=9.81,abs=Math.abs
function limits(c){
 const normal=c.mass*g
 return {w:Math.sqrt(g/c.height),normal,peak:Math.min(c.force,c.mu*normal),
  toe:Math.min(.145,c.ankle/normal),heel:Math.min(.06,c.ankle/normal)}
}
// A reduced swing leg. Segment COM radii and radii of gyration are
// fractions of leg length, with a bent knee shortening the distal arm.
// They are model assumptions. Integrate positive and negative hip power
// separately, including the gravitational return towards vertical.
export function swingWork(travel,advance,duration,c=defaults){
 const L=c.length,m=c.mass
 const inertia=m*L*L*(.10*(.22**2+.16**2)+.046*(.60**2+.14**2)+.014*(.82**2+.08**2))
 const gravity=m*g*L*(.1*.22+.046*.60+.014*.82)
 // Knee flexion clears the floor. The moving shank and foot contribute
 // additional rotational energy about the knee. Separate joints can
 // simultaneously absorb and supply energy, so don't cancel their work.
 const shank=m*L*L*(.046*(.22**2+.14**2)+.014*(.5**2+.08**2))
 const flex=.58+.25*Math.min(1,travel/(1.5*L))
 const kneeEnergy=u=>.5*shank*(flex*Math.PI*Math.sin(2*Math.PI*u)/duration)**2
 const amplitude=(travel-advance)/(2*L)
 const N=24,h=duration/N
 let drive=0,brake=0,load=0,peak=0
 // Cubic foot path starts and ends at rest relative to the ground.
 function energy(u){
  const angle=-amplitude+(travel*u*u*(3-2*u)-advance*u)/L
  const speed=(6*travel*u*(1-u)-advance)/(duration*L)
  return .5*inertia*speed*speed+gravity*(1-Math.cos(angle))
 }
 let E=energy(0)
 for(let i=1;i<=N;i++){
  const next=energy(i/N),dE=next-E
  const dk=kneeEnergy(i/N)-kneeEnergy((i-1)/N)
  drive+=Math.max(0,dE)+Math.max(0,dk)
  brake+=Math.max(0,-dE)+Math.max(0,-dk)
  E=next
  const u=(i-.5)/N
  const angle=-amplitude+(travel*u*u*(3-2*u)-advance*u)/L
  const torque=inertia*6*travel*(1-2*u)/(L*duration**2)+gravity*Math.sin(angle)
  peak=Math.max(peak,abs(torque))
  const knee=shank*2*flex*Math.PI**2*Math.cos(2*Math.PI*u)/duration**2
  load+=h*((torque/95)**2+(knee/65)**2)
 }
 return {drive,brake,load,peak,inertia}
}
export function transferTime(t,c=defaults){
 return Math.min(.35,.4*t,Math.max(.062,.1*t*t/Math.sqrt(c.length/g)))
}
// Effective projection of horizontal velocity onto the incoming leg's
// tangent and back to horizontal. Not a full two-leg impact solution.
export const keep=(d,c)=>1-c.loss*d*d/(c.height*c.height+d*d)
export function step(s,p,foot,t,c){
 const {w,peak,normal,toe,heel}=limits(c)
 if(p<s.foot-heel-1e-8||p>s.foot+toe+1e-8||foot-s.foot>reachLimit(c)+1e-8||
    foot-s.foot<.1||t<.22||(foot-s.other)>5.25*t+1e-8)return null
 const a=Math.cosh(w*t),b=Math.sinh(w*t)
 const x=p+(s.x-p)*a+s.v*b/w
 const incoming=w*(s.x-p)*b+s.v*a
 const reach=foot-x
 if(incoming<0||reach<0||reach>.45||x-s.foot>.53)return null
 const f0=c.mass*w*w*(s.x-p),f1=c.mass*w*w*(x-p)
 const support=Math.max(abs(f0),abs(f1))
 const v=incoming*keep(reach,c)
 const impulse=c.mass*(v-incoming)
 // Reserve force headroom for a nominal 80 ms exchange.
 const maxForce=Math.max(support,abs(impulse)/.08)
 if(maxForce>peak+1e-7)return null
 const K=u=>.5*c.mass*u*u
 const bottom=f0<0&&f1>0?Math.max(0,K(s.v)-.5*c.mass*w*w*(s.x-p)**2):Math.min(K(s.v),K(incoming))
 const positive=K(incoming)-bottom,negative=K(s.v)-bottom,collision=K(incoming)-K(v)
 const ankle=normal*abs(p-s.foot)
 const swing=swingWork(foot-s.other,x-s.x,t-transferTime(t,c),c)
 const supportLoad=t*((support/c.force)**2+(ankle/c.ankle)**2)
 const swingCost=c.leg*((swing.drive+c.braking*swing.brake)/100+c.effort*swing.load)
 // Collision loss already changes the state. Replacing it costs positive
 // work in a periodic orbit. Don't bill it again as active braking.
 const shock=(maxForce/(c.mass*3))**4+(impulse/(c.mass*.18))**2+
  ((f0-(s.exitForce??0))/(c.mass*3))**2
 const cost=(c.comfort??0)*shock+c.effort*supportLoad+(positive+c.braking*negative)/100+swingCost+.12*t+.05
 return {exitForce:f1,shock,x,v,foot,other:s.foot,p,t,incoming,positive,negative,collision,ankle,maxForce,impulse,cost,swing,swingCost}
}
function capture(s,c){
 const {w,peak,normal,toe,heel}=limits(c),p=s.x+s.v/w
 const maxForce=c.mass*w*s.v
 if(p>s.foot+toe+1e-8||p<s.foot-heel-1e-8||maxForce>peak+1e-8)return null
 // Exact stable branch v(t)=v0 exp(-wt), with a 1 cm/s display threshold.
 const t=Math.max(0,Math.log(s.v/.01)/w),ankle=normal*abs(p-s.foot)
 const negative=.5*c.mass*s.v**2
 const cost=c.comfort*((maxForce/(c.mass*3))**4+((maxForce+(s.exitForce??0))/(c.mass*3))**2)+c.effort*((maxForce/c.force)**2/(2*w)+Math.min(.25,t)*(ankle/c.ankle)**2)+c.braking*negative/100+.12*t
 return {p,x:p,v:0,foot:s.foot,maxForce,ankle,negative,positive:0,collision:0,cost,t}
}
export function stop(v,options={},initial={}){
 const c={...defaults,comfort:.28,...options},{toe,heel,w}=limits(c)
 let nodes=[{s:{x:0,v,foot:0,other:0,...initial},path:[],cost:0}]
 const solutions=[]
 for(let n=0;n<=5&&nodes.length;n++){
  const next=new Map()
  for(const {s,path,cost} of nodes){
   const end=capture(s,c)
   if(end)solutions.push({path,end,cost:cost+end.cost})
   if(n===5||s.v<.015||(end&&n===0))continue
   for(const t of [.22,.26,.3,.36,.42,.5]){
    for(const offset of [-heel,0,toe*.5,toe]){
     const p=s.foot+offset
     const predicted=p+(s.x-p)*Math.cosh(w*t)+s.v*Math.sinh(w*t)/w
     for(const reach of [.06,.14,.22,.3,.36,.4,.45]){
      const q=step(s,p,predicted+reach,t,c)
      if(!q||q.v>v+.55)continue
      const key=[Math.round(q.v*20),reach,Math.round((q.foot-s.foot)*10)].join('/')
      if((next.get(key)?.cost??Infinity)>cost+q.cost)
       next.set(key,{s:q,path:[...path,q],cost:cost+q.cost})
     }
    }
   }
  }
  nodes=[...next.values()].sort((a,b)=>a.cost-b.cost+.55*(a.s.v-b.s.v)).slice(0,64)
  const best=solutions.reduce((m,r)=>Math.min(m,r.cost),Infinity)
  if(nodes.every(a=>a.cost>=best))break
 }
 return solutions.sort((a,b)=>a.cost-b.cost)[0]??null
}
// Solve a periodic orbit with the same speed after each collision.
export function cycles(speed,options={}){
 const c={...defaults,...options},{w}=limits(c)
 const choices=[]
 for(let tick=23;tick<=110;tick++){
  const t=tick/100,d=speed*t
  // Contact is measured from the ankle. The COM passes slightly ahead
  // of the ankle midpoint as pressure rolls towards the forefoot.
  const lead=Math.min(.055,d*.15),r=keep(d/2-lead,c)
  if(d<.12||d>reachLimit(c))continue
  const v=r*w*d/((1+r)*Math.tanh(w*t/2))
  const p=(v*Math.sinh(w*t)/w-d)/(Math.cosh(w*t)-1)-d/2+lead
  const q=step({x:-d/2+lead,v,foot:0,other:-d},p,d,t,c)
  if(q)choices.push({...q,start:v,perMetre:q.cost/d})
 }
 return choices.sort((a,b)=>a.perMetre-b.perMetre)
}

export function cruise(speed,options={}){
 return cycles(speed,options)[0]??null
}
