import {Vector3} from 'three'
import {profile,project,hull,margin} from './contact.js'
import {swingWork} from './momentum.js'

const up=new Vector3(0,1,0)
const axis=a=>new Vector3(Math.sin(a),0,Math.cos(a))
const omega=body=>Math.sqrt(9.81/body.vertical.y)

function worldPoint(body,j,shape,local){
 const p=local.clone()
 p.z+=shape.dz
 return p.applyAxisAngle(up,body.yaw[j]).add(body.feet[j]).setY(0)
}

// A plantar pressure request can only move within the contact patch.
export function solePoint(body,j,request){
 const shape=profile(j,body.angles[j])
 const local=request.clone().sub(body.feet[j]).setY(0).applyAxisAngle(up,-body.yaw[j])
 local.z-=shape.dz
 return worldPoint(body,j,shape,project(shape.patch,local))
}

// Damping from moving pressure toward the excess capture momentum.
// The unachievable part is not applied as a fictitious ankle moment.
export function balanceForce(body,aim,weight){
 const w=omega(body)
 body.pressureOffset.copy(body.motion).sub(aim).multiplyScalar(weight/w)
 const request=body.center.clone().add(body.pressureOffset)
 const force=new Vector3()
 for(const j of [0,1]){
  const shift=solePoint(body,j,body.center).sub(solePoint(body,j,request))
  force.addScaledVector(shift,(j?1-body.r:body.r)*w*w)
 }
 return force
}

export function capture(body){
 const point=body.center.clone().addScaledVector(body.motion,1/omega(body))
 const polygon=hull(body.feet.flatMap((_,j)=>{
  const shape=profile(j,body.angles[j])
  return shape.patch.map(p=>worldPoint(body,j,shape,p))
 }))
 return {point,margin:margin(polygon,point)}
}

// At the end of braking the feet need not be side by side. Test the
// whole support after both heels lower. A staggered stance can absorb
// the remaining momentum without asking for two cosmetic closing steps.
export function canSettle(body){
 const f=axis(body.heading),l=axis(body.heading+Math.PI/2)
 const patch=[]
 for(const j of [0,1]){
  const hip=body.goal.clone().addScaledVector(l,j?.09:-.09)
  const foot=body.feet[j].clone().sub(hip)
  const width=(j?1:-1)*foot.dot(l)+.09
  if(width<.028||width>.28*body.L||Math.abs(foot.dot(f)+.035)>.29*body.L||
    Math.cos(body.yaw[j]-body.heading)<.94)return false
  const sole=profile(j,0)
  for(const p of sole.patch)patch.push(worldPoint(body,j,sole,p))
 }
 const polygon=hull(patch)
 const balance=body.center.clone().addScaledVector(body.motion,1/omega(body))
 return margin(polygon,body.goal)>.012&&margin(polygon,balance)>-.008
}

// At rest compare the measured capture point with the available double
// support. A stronger impulse needs a new support, even with no new goal.
export function recoveryStep(body,balance){
 if(balance.margin>=-.012)return null
 const heading=body.heading,f=axis(heading),l=axis(heading+Math.PI/2)
 const side=body.motion.dot(l)
 const j=Math.abs(side)<.08?body.next:Number(side>0)
 const from=body.feet[j].clone()
 const to=balance.point.clone().addScaledVector(f,-.038).addScaledVector(l,j?.095:-.095)
 to.sub(body.center).clampLength(0,body.L*.62).add(body.center)
 const length=from.distanceTo(to)
 const total=Math.ceil(120*(.25+length/3.6))/120,transfer=.075,swing=total-transfer
 const span=to.clone().sub(body.feet[1-j]).dot(f)
 const c=body.planner.config,work=swingWork(length,Math.max(0,span),swing,c)
 return {side:j,from,to,total,swing,span,contact:total,transfer,work,flight:0,run:false,
  next:{heading,feet:body.feet.map((p,k)=>j===k?to:p.clone())},heading,
  startLoad:body.r,angle:body.angles[j],yaw:body.yaw[j],plantAngle:body.angles[1-j],
  watts:(work.drive+c.braking*work.brake)/total,adjust:true,catchStep:true,turn:0}
}
