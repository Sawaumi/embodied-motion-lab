import * as T from 'three'
const V=(...a)=>new T.Vector3(...a), Q=()=>new T.Quaternion()
const {sin,cos,atan2,sqrt,acos,hypot,PI}=Math, clamp=T.MathUtils.clamp
export const H=1/12,N=4, PERIOD=6, R=.08
export const names=['完整骨骼优化','双腿解析 IK','四肢混合解析 IK']
export function path(mode,t){
 const a=t*2*PI/PERIOD
 if(mode===1)return V(-.26,1.21+.08*sin(2*a),.725+.305*sin(a))
 if(mode===2)return V(-.27,1.045+.765*sin(a),.525+.08*cos(a))
 return V(-.29+.34*sin(a),1.16+.365*sin(2*a),.63+.16*cos(a))
}
// Wrist to sphere center, in the Xbot right hand's bind frame.
export const palmLength=.083
export function target(ball,pad=.017){
 const f=ball.clone().sub(V(-.16,1.32,0)).multiply(V(.62,.78,1)).normalize()
 const inwards=V(0,1,0).cross(f).normalize().applyAxisAngle(f,.65)
 const hand=Q().setFromRotationMatrix(new T.Matrix4().makeBasis(f.clone().negate(),inwards.clone().negate(),f.clone().cross(inwards)))
 const wrist=ball.clone().addScaledVector(f,-palmLength).addScaledVector(inwards,-R-pad)
 return {ball,wrist,hand}
}
export const feet=[V(-.152,.092,-.05),V(.152,.092,.05)]
const spine=['Spine','Spine1','Spine2'], roots=['RightArm','RightUpLeg','LeftUpLeg']
const links=[['RightForeArm','RightHand'],['RightLeg','RightFoot'],['LeftLeg','LeftFoot']]
const rotation=(x,y,z)=>Q().setFromEuler(new T.Euler(x,y,z,'YXZ'))
// The same forward model supplies joint locations to the renderer and the planner.
function trunk(q,b){
 const [x,y,z,h,r,a,t,s,c,l]=q
 const p=V(x,y,z), hip=rotation(h,r,q[13]??0), turn=rotation(a/3,t/3,s/3), clav=rotation(0,c,-l)
 const chest=p.clone(), rot=hip.clone()
 const turns=q.length>13?[.22,.34,.44].map(w=>rotation(a*w,t*w,s*w)):[turn,turn,turn]
 for(const [i,name] of spine.entries()){chest.add(b[name].clone().applyQuaternion(rot));rot.multiply(turns[i])}
 const shoulder=chest.clone().add(b.RightShoulder.clone().applyQuaternion(rot))
 shoulder.add(b.RightArm.clone().applyQuaternion(rot.clone().multiply(clav)))
 return {hip,turn,turns,rot,clav,chest,origins:[shoulder,...roots.slice(1).map(k=>b[k].clone().applyQuaternion(hip).add(p))]}
}
// A stereographic swing chart. Local +Z is forward for the arm and down for legs.
// Rotating the transported tangent gives an independent axial twist.
function swing(u,v){
 const k=2/(1+u*u+v*v)
 return V(u*k,v*k,k-1)
}
function tangent(d,r){
 const a=cos(r),b=sin(r),k=(a*d.x+b*d.y)/Math.max(1e-8,1+d.z)
 return V(a-k*d.x,b-k*d.y,-a*d.x-b*d.y)
}
function aimLocal(i,p){return i?V(p.x,p.z,-p.y):p.clone()}
function world(i,p){return i?V(p.x,-p.z,p.y):p}
const pole=[-2.18,1.79,1.35]
function desiredAxis(i,delta){
 const d=aimLocal(i,delta).normalize()
 return d.lengthSq()<.5?V(0,0,1):d
}
function inverse(i,delta,L,r){
 const [a,b]=L, d=desiredAxis(i,delta)
 const bend=clamp(acos(clamp((delta.lengthSq()-a*a-b*b)/(2*a*b),-1,1)),.032,i?2.48:2.58)
 const alpha=atan2(b*sin(bend),a+b*cos(bend))
 const normal=tangent(d,pole[i]+r)
 const upper=d.clone().multiplyScalar(cos(alpha)).addScaledVector(normal,sin(alpha))
 const perp=normal.multiplyScalar(cos(alpha)).addScaledVector(d,-sin(alpha))
 const angle=atan2(perp.dot(tangent(upper,pole[i]+PI/2)),perp.dot(tangent(upper,pole[i])))
 return [angle,upper.x/(1+upper.z),upper.y/(1+upper.z),bend]
}
// Direct chains have four independent variables: upper-bone twist, two swing
// coordinates, hinge flexion. No endpoint is used in forward kinematics.
function forward(i,z,L){
 const [r,u,v,bend]=z,d=swing(u,v), n=tangent(d,pole[i]+r)
 const a=world(i,d), b=world(i,d.clone().multiplyScalar(cos(bend)).addScaledVector(n,-sin(bend)))
 const end=a.clone().multiplyScalar(L[0]).addScaledVector(b,L[1])
 return {a,b,end,bend,z}
}
function swivel(i,chain){
 const d=desiredAxis(i,chain.end), a=aimLocal(i,chain.a)
 return atan2(a.dot(tangent(d,pole[i]+PI/2)),a.dot(tangent(d,pole[i])))
}
const rest=[0,1.021,.018,0,0,.04,0,0,.06,.04]
const lower=[-.155,.49,-.21,-.21,-.36,-.24,-.65,-.58,-.21,-.14]
const upper=[.15,1.03,.17,.74,.42,.68,.75,.58,.55,.41]
const scale=[.115,.285,.106,.47,.35,.54,.56,.44,.42,.32]
const analytic=(mode,i)=>mode===2||mode===1&&i>0
export const dimensions=[22,16,13]
const relative=(i,o,g)=>(i?feet[i-1]:g.wrist).clone().sub(o)
function decode(q,mode,model,g,project=false){
 const t=trunk(q,model.b), residual=[], state=[]
 for(let j=0;j<10;j++)state.push((q[j]-rest[j])/scale[j])
 const chains=[]
 let off=10
 for(let i=0;i<3;i++){
  const delta=relative(i,t.origins[i],g), L=model.lengths[i], ik=analytic(mode,i)
  let z=ik?inverse(i,delta,L,q[off]):q.slice(off,off+4)
  if(!ik && project)z=correct(i,z,L,delta)
  off+=ik?1:4
  const chain=forward(i,z,L);chains.push(chain)
  const e=chain.end.clone().sub(delta),w=i?205:102
  residual.push(w*e.x,w*e.y,w*e.z)
  const d=delta.length(), max=L[0]+L[1]
  residual.push(Math.max(0,d-max+.009)*(i?110:36))
  state.push(swivel(i,chain)*1.4,(chain.bend-(i?.35:1.06))/(i?1.55:1.32))
  for(const v of [chain.a,chain.b]){
   state.push(v.x*.50,(v.y+1)*.53,v.z*.51)
  }
 }
 // Shared postural preferences: distribute trunk motion, keep a support margin.
 residual.push(2*(q[3]-.85*q[5]),1.6*(q[4]-.45*q[6]),(q[2]+.14*sin(q[3]+q[5]))*7,
   14*Math.max(0,Math.abs(q[0])-.11),2.3*(q[9]-Math.max(0,g.ball.y-1.38)*.5))
 return {q,t,chains,state,residual,g}
}

// Dense Cholesky for a small positive definite damped normal matrix.
function solve(A,b,n){
 for(let i=0;i<n;i++){
  for(let j=0;j<=i;j++){
   let v=A[i*n+j]
   for(let k=0;k<j;k++)v-=A[i*n+k]*A[j*n+k]
   A[i*n+j]=i===j?sqrt(Math.max(1e-12,v)):v/A[j*n+j]
  }
  for(let j=0;j<i;j++)b[i]-=A[i*n+j]*b[j]
  b[i]/=A[i*n+i]
 }
 for(let i=n-1;i>=0;i--){
  for(let j=i+1;j<n;j++)b[i]-=A[j*n+i]*b[j]
  b[i]/=A[i*n+i]
 }
 return b
}
// Numerical per-frame contact projection only on non-eliminated chains.
// All anchors are independent once the sampled trunk is fixed.
function correct(i,z,L,goal){
 for(let it=0;it<4;it++){
  const p=forward(i,z,L).end,err=goal.clone().sub(p)
  if(err.lengthSq()<1e-10)break
  const J=[]
  for(let k=0;k<4;k++){
   const x=z.slice();x[k]+=.00001
   J.push(forward(i,x,L).end.sub(p).multiplyScalar(1e5))
  }
  const A=new Float64Array(16),b=new Float64Array(4)
  for(let j=0;j<4;j++){
   b[j]=J[j].dot(err)
   for(let k=0;k<=j;k++)A[j*4+k]=J[j].dot(J[k])+(k===j?.00013:0)
  }
  solve(A,b,4)
  const rate=Math.min(1,.22/Math.max(...b.map(Math.abs)))
  for(let j=0;j<4;j++)z[j]+=rate*b[j]
  z[3]=clamp(z[3],.032,i?2.48:2.58)
 }
 return z
}
export function makeModel(b){
 return {b,lengths:links.map(pair=>pair.map(k=>b[k].length()))}
}
function initial(model,mode,g){
 const q=rest.slice()
 q[1]=1.006;q[3]=.09;q[5]=.11;q[6]=.16;q[8]=.16
 const {origins}=trunk(q,model.b)
 for(let i=0;i<3;i++)q.push(...(analytic(mode,i)?[0]:inverse(i,relative(i,origins[i],g),model.lengths[i],0)))
 return q
}
function bounded(q,mode){
 for(let j=0;j<10;j++)q[j]=clamp(q[j],lower[j],upper[j])
 let off=10
 for(let i=0;i<3;i++){
  const ik=analytic(mode,i)
  q[off]=clamp(q[off],i?-.72:-1.55,i?.72:1.55)
  if(!ik){
   q[off+3]=clamp(q[off+3],.032,i?2.48:2.58)
   for(let j=1;j<=2;j++)q[off+j]=clamp(q[off+j],-1.95,1.95)
  }
  off+=ik?1:4
 }
 return q
}
const zeros=n=>new Float64Array(n)
const dot=(a,b)=>{let s=0;for(let j=0;j<a.length;j++)s+=a[j]*b[j];return s}
const bands=[[[1],1],[[1,-1],.44],[[1,-2,1],1.15]]
// Differentiate only each node's local FK. Temporal differences connect blocks
// of the joint normal equations, including derived limb terms in every mode.
function improve(nodes,history,mode,model,damping){
 const d=dimensions[mode], n=d*N,m=nodes[0].state.length
 const A=zeros(n*n),rhs=zeros(n), jac=[]
 for(let k=0;k<N;k++){
  const {q,state,residual,g}=nodes[k],cols=[]
  for(let j=0;j<d;j++){
   const x=q.slice();x[j]+=1e-5
   const p=decode(x,mode,model,g)
   const ds=p.state.map((v,i)=>(v-state[i])*1e5), dr=p.residual.map((v,i)=>(v-residual[i])*1e5)
   const idx=k*d+j
   rhs[idx]=-dot(dr,residual)
   for(let l=0;l<j;l++)A[idx*n+k*d+l]=dot(dr,cols[l].dr)
   A[idx*n+idx]=dot(dr,dr)+damping/(scale[j]||.7)**2
   cols.push({ds,dr})
  }
  jac.push(cols)
 }
 let score=0
 function energy(frames,derive){
  let value=0
  for(let k=0;k<N;k++){
   const r=frames[k].residual
   value+=dot(r,r)
   for(const [C,w] of bands){
    const y=zeros(m)
    for(let c=0;c<C.length;c++){
     const p=k-c>=0?frames[k-c].state:history[2+k-c]
     for(let v=0;v<m;v++)y[v]+=C[c]*p[v]
    }
    value+=w*dot(y,y)
    if(!derive)continue
    for(let a=0;a<C.length&&a<=k;a++)for(let j=0;j<d;j++){
     const row=(k-a)*d+j,J=jac[k-a][j].ds
     rhs[row]-=w*C[a]*dot(J,y)
     for(let b=a;b<C.length&&b<=k;b++)for(let l=0;l<(b===a?j+1:d);l++)
      A[row*n+(k-b)*d+l]+=w*C[a]*C[b]*dot(J,jac[k-b][l].ds)
    }
   }
  }
  return value
 }
 score=energy(nodes,true);solve(A,rhs,n)
 for(let step=1;step>=.0625;step*=.5){
  const next=nodes.map(({q,g},k)=>decode(bounded(q.map((x,j)=>x+step*rhs[k*d+j]),mode),mode,model,g))
  if(energy(next,false)<score)return next
 }
 return nodes
}

export class Planner{
 constructor(model,mode,g){
  this.model=model;this.mode=mode
  this.q=initial(model,mode,g)
  // Match the start target before building the first moving horizon.
  const still=()=>g
  for(let i=0;i<5;i++){this.plan(still);this.advance()}
 }
 plan(predict){
  const {model,mode,q}=this
  let nodes=Array.from({length:N},(_,k)=>decode((this.nodes?.[Math.min(N-1,k+1)].q||q).slice(),mode,model,predict((k+1)*H)))
  const cur=this.cur||decode(q,mode,model,predict(0))
  const history=[this.prev?.state||cur.state,cur.state]
  for(const damping of [2,.5,.12])nodes=improve(nodes,history,mode,model,damping)
  this.nodes=nodes
 }
 sample(t,g){
  const s=clamp(t/H,0,1),{q,nodes,mode,model}=this
  const x=q.map((a,j)=>{
   const b=nodes[0].q[j],m=(b-(this.prev?.q[j]??a))/2,n=(nodes[1].q[j]-a)/2
   return a+(b-a)*s*s*(3-2*s)+m*s*(1-s)**2-n*s*s*(1-s)
  })
  return decode(bounded(x,mode),mode,model,g,true)
 }
 advance(){
  this.prev=this.cur;this.cur=this.nodes[0];this.q=this.cur.q
 }
}
export function metrics(p){
 const err=p.chains.map((c,i)=>c.end.distanceTo(relative(i,p.t.origins[i],p.g))*1000)
 return [err[0],Math.max(err[1],err[2])]
}
export {trunk,inverse,forward,solve}
