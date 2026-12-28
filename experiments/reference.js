import {Vector3} from 'three'

// Right-front contact schedule from 4ca2377. Keep shared anchor identities:
// a landing edit also changes the start of the next swing of that foot.
export function referencePlan(ankle=.092){
 const start=[-.127,.127].map(x=>new Vector3(x,ankle,0)),feet=start.slice()
 const schedule=[
  [1,.053,.25,.25,.65,1.15],
  [0,-.187,.57,1.47,1.87,2.27],
  [1,-.007,.82,2.59,2.99,3.49],
  [0,-.307,1.21,3.81,4.21,4.61],
  [1,-.127,1.46,4.93,5.33,5.83],
  [0,-.427,1.64,6.15,6.55,6.95]
 ]
 const steps=schedule.map(([side,x,z,begin,lift,land])=>{
  const from=feet[side],to=new Vector3(x,ankle,z)
  feet[side]=to
  return {side,from,to,begin,lift,land,load:.74,height:.05+.048*from.distanceTo(to)}
 })
 return {dir:-1,start,steps}
}

export function adjustedPlan(ankle){
 const plan=referencePlan(ankle)
 for(const i of [2,4,5])plan.steps[i].to.z+=.07
 plan.steps[2].land-=.1
 for(const step of plan.steps.slice(3))for(const key of ['begin','lift','land'])step[key]-=.1
 for(const step of plan.steps)step.height=.05+.048*step.from.distanceTo(step.to)
 return plan
}
