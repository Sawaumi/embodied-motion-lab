import {Vector3} from 'three'
import {swingWork} from './momentum.js'

const axis=a=>new Vector3(Math.sin(a),0,Math.cos(a))
const clamp=(x,a,b)=>Math.min(b,Math.max(a,x))
const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a))
const radius=.14

// The floor anchor is a point under the forefoot. The ankle is free to
// travel in an arc about it, including while the heel is raised.
export const forefoot=(p,yaw,r=radius)=>p.clone().addScaledVector(axis(yaw),r)

export function swivelFoot(s,u,feet,yaw,angles){
 const j=1-s.side
 angles[j]+=.24*16*u*u*(1-u)*(1-u)
 // A braking heel can still be taking the load when the other foot
 // leaves the floor. Let the toes come down before swivelling.
 if(s.steering&&angles[j]<0)s.steering.heelUntil=u
 const start=Math.max(.08,s.steering?.heelUntil??0)
 const v=clamp((u-start)/Math.max(.01,.88-start),0,1)
 yaw[j]=s.state.yaw[j]+s.pivot*v*v*(3-2*v)
 feet[j].copy(s.anchor).addScaledVector(axis(yaw[j]),-(s.radius??radius))
}

function step(state,side,heading,pivot,yaw,to,total,transfer,config){
 const other=1-side,from=state.feet[side],length=from.distanceTo(to)
 const anchor=forefoot(state.feet[other],state.yaw[other])
 const next={feet:state.feet.slice(),yaw:state.yaw.slice(),heading,next:other}
 next.yaw[other]+=pivot
 next.feet[other]=anchor.clone().addScaledVector(axis(next.yaw[other]),-radius)
 next.yaw[side]=yaw
 next.feet[side]=to
 const swing=total-transfer,work=swingWork(length,0,swing,config)
 return {state,next,side,from,to,span:0,length,total,transfer,swing,
  turn:true,brake:true,pivot,anchor,work}
}

// The older V7 stop experiment specifies the final support and bearing.
export function pivotAtRest(state,halt,config){
 const delta=wrap(halt.turn-state.heading)
 if(Math.abs(delta)<.01)return null
 const side=state.next,other=1-side,first=!state.finishing
 const heading=first?state.heading+.52*delta:halt.turn
 const pivot=first?clamp(delta*.35,-.85,.85):wrap(halt.turn-state.yaw[other])
 const yaw=first?heading+.20*delta:halt.turn
 const end=halt.end.clone().addScaledVector(axis(halt.turn+Math.PI/2),side?.105:-.105)
 const to=forefoot(end,halt.turn).addScaledVector(axis(yaw),-radius)
 const total=Math.max(.39,.13+state.feet[side].distanceTo(to)/4.5)
 const s=step(state,side,heading,pivot,yaw,to,total,.105,config)
 s.next.finishing=first
 return s
}

// Compare a swivel with ordinary stepping. The benefit is avoided turn
// time. Forward momentum, poor support and a long swing favour a step.
// Reevaluate after this landing, including any change of destination.
export function choosePivot(state,body,delta,goal,side=state.next){
 const {config}=body.planner
 const speed=body.motion.length()
 const gain=1/(1+(speed/.7)**2)
 const change=clamp(delta,-1.42*gain,1.42*gain)
 const heading=state.heading+change,other=1-side
 const pivot=clamp(wrap(heading-state.yaw[other]),-1.08,1.08)
 const anchor=forefoot(state.feet[other],state.yaw[other])
 const plant=anchor.clone().addScaledVector(axis(state.yaw[other]+pivot),-radius)
 const sideAxis=axis(heading+Math.PI/2),sign=side?1:-1
 const center=body.center.clone().addScaledVector(body.motion,.16)
 const toward=goal.clone().sub(center).clampLength(0,.085)
 const to=center.clone().add(toward).addScaledVector(axis(heading),-.038).addScaledVector(sideAxis,.105*sign)
 const gap=sign*to.clone().sub(plant).dot(sideAxis)
 if(gap<.16)to.addScaledVector(sideAxis,sign*(.16-gap))
 const length=state.feet[side].distanceTo(to)
 const effort=.34+speed**2+.65*length**2+1.2*plant.distanceToSquared(center)+.09*pivot**2
 const benefit=Math.abs(delta)-Math.abs(delta-change)-.52*Math.min(1,Math.abs(delta))
 if(benefit<=effort||plant.distanceTo(center)>.48||to.distanceTo(center)>.46||Math.abs(pivot)<.04)return null
 // An extended arm lengthens the lever. Give the trunk more time to
 // rotate when the hand has already started to reach.
 const total=Math.ceil(120*Math.max(.38,.12+length/2.5,.18+Math.abs(change)*(.22+.13*body.engage)))/120
 return step(state,side,heading,pivot,heading,to,total,.1,config)
}
