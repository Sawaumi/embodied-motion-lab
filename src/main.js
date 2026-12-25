import * as T from 'three'
import {GLTFLoader} from '../build-tools/package/examples/jsm/loaders/GLTFLoader.js'
import {OrbitControls} from '../build-tools/package/examples/jsm/controls/OrbitControls.js'
const $=s=>document.querySelector(s), all=s=>[...document.querySelectorAll(s)]
const V=(...a)=>new T.Vector3(...a), Q=()=>new T.Quaternion(), clamp=T.MathUtils.clamp
const canvas=$('canvas'), renderer=new T.WebGLRenderer({canvas,antialias:true})
const scene=new T.Scene(), cam=new T.PerspectiveCamera(33,1,.015,70), orbit=new OrbitControls(cam,canvas)
scene.background=new T.Color(0x1c2939); scene.fog=new T.FogExp2(0x1c2939,.115)
orbit.enablePan=false; orbit.minDistance=1.5; orbit.maxDistance=8; orbit.maxPolarAngle=1.72
function resetView(){cam.position.set(-3.65,1.94,1.87); orbit.target.set(0,.91,.18); orbit.update()}
function resize(){
 const w=innerWidth,h=innerHeight,compact=w<=850
 renderer.setPixelRatio(Math.min(devicePixelRatio,1.8));renderer.setSize(w,h)
 cam.aspect=w/h;cam.fov=compact?Math.max(38,33*h/(h-180),23*h/w):34
 cam.setViewOffset(w,h,compact?0:Math.min(132,w*.135),compact?82:22,w,h);cam.updateProjectionMatrix()
}
resetView();resize();addEventListener('resize',resize)
scene.add(new T.HemisphereLight(0xe6f3ff,0x9da9c6,1.55))
function light(color,p,k){const l=new T.DirectionalLight(color,k);l.position.copy(p);scene.add(l)}
light(0xfff6ea,V(-3,5,3),2.15);light(0x87dcff,V(2,3,-3),3.4);light(0x6aaace,V(-3,0,-4),.7)
const mesh=(geo,mat)=>{const m=new T.Mesh(geo,mat);scene.add(m);return m}
const ground=mesh(new T.PlaneGeometry(100,100),new T.MeshBasicMaterial({color:0x111a25}));ground.rotation.x=-Math.PI/2
const grid=new T.GridHelper(60,240,0x496074,0x415365);grid.material.transparent=true;grid.material.opacity=.32;grid.position.y=.001;scene.add(grid)
function ring(r,width,color,opacity){
 const m=mesh(new T.RingGeometry(r-width,r,144),new T.MeshBasicMaterial({color,transparent:true,opacity,depthWrite:false,side:T.DoubleSide}))
 m.rotation.x=-Math.PI/2;m.position.y=.004;return m
}
ring(.85,.003,0x92aec3,.42);ring(.80,.0015,0x8bafcf,.32)
const ticks=[]
for(let i=0;i<120;i++){
 const a=i*Math.PI/60
 for(let r of [.85,i%10?.862:.895])ticks.push(Math.cos(a)*r,.005,Math.sin(a)*r)
}
scene.add(new T.LineSegments(new T.BufferGeometry().setAttribute('position',new T.Float32BufferAttribute(ticks,3)),new T.LineBasicMaterial({color:0x587989})))
function shadow(x,z,w,h){
 const c=document.createElement('canvas');c.width=c.height=128;const ctx=c.getContext('2d'),g=ctx.createRadialGradient(64,64,0,64,64,64)
 g.addColorStop(0,'#000e');g.addColorStop(1,'#0000');ctx.fillStyle=g;ctx.fillRect(0,0,128,128)
 const s=mesh(new T.PlaneGeometry(w,h),new T.MeshBasicMaterial({map:new T.CanvasTexture(c),transparent:true,depthWrite:false}));s.rotation.x=-Math.PI/2;s.position.set(x,.006,z)
}
shadow(0,0,1.5,1.05)
const R=.080, ball=mesh(new T.SphereGeometry(R,48,32),new T.MeshStandardMaterial({color:0xff660e,roughness:.26,emissive:0xff4000,emissiveIntensity:.46}))
const halo=ring(.107,.0023,0xffb469,.84),spot=ring(.073,.004,0xff9140,.85)
const drop=new T.Line(new T.BufferGeometry().setFromPoints([V(),V()]),new T.LineDashedMaterial({color:0xffad6a,dashSize:.025,gapSize:.022,transparent:true,opacity:.6}));scene.add(drop)
const glow=new T.PointLight(0xff8031,.07,.45);scene.add(glow)
const rig={}, origin={}, feet={},sides=['Right','Left'], pos=b=>b.getWorldPosition(V()), rot=b=>b.getWorldQuaternion(Q())
function orient(b,q){b.quaternion.copy(rot(b.parent).invert().multiply(q))}
function aim(b,axis,dir){orient(b,Q().setFromUnitVectors(axis,dir.clone().normalize()))}
const glb=Uint8Array.from(atob($('#data').textContent),c=>c.charCodeAt(0))
new GLTFLoader().parse(glb.buffer,'',({scene:model})=>{
 scene.add(model)
 model.traverse(b=>{
  if(b.isBone){const key=b.name.replace('mixamorig','');rig[key]=b;origin[key]=b.position.clone()}
  if(b.isMesh){const dark=b.name.includes('Joint');b.material=new T.MeshStandardMaterial({color:dark?0x344252:0xbac9d6,metalness:dark?.52:.24,roughness:dark?.29:.39})}
 })
 model.updateMatrixWorld(true)
 for(const side of sides){
  const sign=side==='Right'?-1:1
  feet[side]=V(sign*.156,.092,sign*.053)
  shadow(sign*.156,sign*.053+.043,.25,.47)
 }
 const helper=new T.SkeletonHelper(model);helper.material.depthTest=false;helper.material.transparent=true;helper.material.opacity=.88;helper.renderOrder=8;helper.visible=false;scene.add(helper)
 $('#bones').onclick=()=>{helper.visible=!helper.visible;$('#bones').classList.toggle('active',helper.visible)}
 $('#loading').remove();init()
},e=>$('#loading').textContent=e.message)

// Two-link solve, with a preferred bend plane. Preserve segment lengths.
function chain(a,b,c,target,pole){
 const root=pos(a),delta=target.clone().sub(root),axis=delta.clone().normalize()
 const l1=b.position.length()*.01,l2=c.position.length()*.01
 const d=clamp(delta.length(),Math.abs(l1-l2)+.001,l1+l2-.00015)
 const along=(d*d+l1*l1-l2*l2)/(2*d)
 const perp=pole.addScaledVector(axis,-pole.dot(axis)).normalize()
 const upper=axis.clone().multiplyScalar(along).addScaledVector(perp,Math.sqrt(Math.max(0,l1*l1-along*along)))
 const lower=axis.multiplyScalar(d).sub(upper)
 aim(a,b.position.clone().normalize(),upper)
 aim(b,c.position.clone().normalize(),lower)
 return T.MathUtils.radToDeg(upper.angleTo(lower))
}

const start=V(-.28,1.27,.69),goal=start.clone(),vel=V(),prev=start.clone(),follow=start.clone()
let mode=0,play=false,time=0,predict=true
const inputs=all('input'),axes=['x','y','z'],values=all('.val')
function sync(){
 inputs.forEach((el,i)=>{
 el.value=Math.round(goal[axes[i]]*100)
 el.style.setProperty('--v',100*(+el.value-el.min)/(el.max-el.min)+'%')
 el.previousElementSibling.textContent=el.value+' cm'
 })
}
function setMode(m,playing=m!==0){
 mode=m;play=playing
 all('[data-mode]').forEach((el,i)=>el.classList.toggle('active',i===m))
 $('#play').innerHTML='<svg viewBox="0 0 24 24" style="fill:currentColor">'+(play?'<path d="M7 5h3v14H7zM14 5h3v14h-3z"/>':'<path d="M7 4v16l12-8z"/>')+'</svg>'
 $('#play').setAttribute('aria-label',play?'暂停':'播放')
}
function trajectory(t){
 if(mode===1)return V(-.27,1.22,.76+.36*Math.sin(t*1.24))
 if(mode===2)return V(-.27,1.07+.84*Math.sin(t),.53+.08*Math.cos(t))
 return V(-.26+.43*Math.sin(t),1.19+.39*Math.sin(2*t),.69+.16*Math.cos(t))
}
function init(){
 setMode(0);sync()
 inputs.forEach((el,i)=>el.oninput=()=>{setMode(0);goal[axes[i]]=el.value/100;sync()})
 all('[data-mode]').forEach((el,i)=>el.onclick=()=>{time=0;setMode(i)})
 $('#play').onclick=()=>setMode(mode||1,!play)
 $('#reset').onclick=()=>{setMode(0);time=0;goal.copy(start);resetView();sync()}
 $('#predict').onclick=()=>{predict=!predict;$('#predict').classList.toggle('on',predict);$('#predict').setAttribute('aria-pressed',predict)}
 const ray=new T.Raycaster(),plane=new T.Plane(),offset=V()
 let drag=null
 function cast(e){ray.setFromCamera(new T.Vector2(e.clientX/innerWidth*2-1,1-e.clientY/innerHeight*2),cam)}
 canvas.addEventListener('pointerdown',e=>{
 cast(e)
 if(ray.ray.distanceToPoint(goal)>.14 ||drag!==null)return
 orbit.enabled=false;drag=e.pointerId;canvas.setPointerCapture(drag);setMode(0)
 plane.setFromNormalAndCoplanarPoint(cam.getWorldDirection(V()),goal)
 offset.copy(goal).sub(ray.ray.intersectPlane(plane,V()))
 },true)
 canvas.addEventListener('pointermove',e=>{
 cast(e);canvas.style.cursor=drag!==null?'grabbing':ray.ray.distanceToPoint(goal)<.14?'grab':'default'
 if(drag!==e.pointerId)return
 const p=ray.ray.intersectPlane(plane,V());if(!p)return
 goal.copy(p).add(offset).clamp(V(-.85,.16,.26),V(.34,2.05,1.28));sync()
 })
 function release(e){if(drag===e.pointerId){orbit.enabled=true;drag=null}}
 for(const name of ['pointerup','pointercancel','lostpointercapture'])canvas.addEventListener(name,release)
 renderer.setAnimationLoop(frame)
}
// Reduced pose coordinates: forward bend, yaw, squat, side bend, shoulder reach.
const desired=[.1,.1,.04,0,.12],body=desired.slice(),spines=['Spine','Spine1','Spine2']
function trunk([lean,yaw,squat,side,reach]){
 const hip=rig.Hips
 hip.position.set(-side*6,102.6-squat*100,2-squat*23-lean*4)
 hip.rotation.set(lean*.38,yaw*.19,0,'YXZ')
 for(let i=0;i<3;i++)rig[spines[i]].rotation.set(lean*.62/3,yaw*.81/3,side/3,'YXZ')
 rig.RightShoulder.rotation.set(0,reach,-Math.max(0,follow.y-1.41)*.52)
 rig.LeftShoulder.rotation.set(0,0,-.10)
 return pos(rig.RightArm)
}
const future=V(),palmOffset=V(),wrist=V(),handQ=Q()
function handFrame(){
 const f=follow.clone().sub(V(-.16,1.32,0));f.x*=.62;f.y*=.78;f.normalize()
 const inward=V(0,1,0).cross(f).normalize().applyAxisAngle(f,.65)
 const up=f.clone().cross(inward)
 palmOffset.copy(f).multiplyScalar(.083).addScaledVector(inward,R+.017)
 handQ.setFromRotationMatrix(new T.Matrix4().makeBasis(f.negate(),inward.negate(),up))
 wrist.copy(follow).sub(palmOffset)
}
function cost(q){
 const [lean,yaw,squat,side,reach]=q,shoulder=trunk(q)
 const d=shoulder.distanceTo(wrist)
 // Soft elbow comfort, hard reach gap, and a short horizon with extra shoulder travel.
 const gap=Math.max(0,d-.5608), next=Math.max(0,shoulder.distanceTo(future)-.588)
 const hip=pos(rig.Hips)
 let legs=0
 for(const s of sides) legs+=Math.max(0,pos(rig[s+'UpLeg']).distanceTo(feet[s])-.888)**2
 return 1.5*lean**2+1.25*yaw**2+6*squat**2+2.4*side**2+.65*reach**2
 + 122*Math.max(0,d-.495)**2 + 120*Math.max(0,.235-d)**2 + 4100*gap**2
 + (predict?390*next**2:0)+ 10000*legs + 10*Math.max(0,Math.abs(hip.z+.22*Math.sin(lean))-.15)**2
}
const limits=[[-.14,1.18],[-.48,.77],[0,.53],[-.44,.6],[-.08,.48]]
function optimize(){
 let best=cost(desired)
 for(let step of [.12,.06,.03,.015,.0075,.00375]){
 for(let i of [2,0,1,3,4]){
 const x=desired[i];let pick=x
 for(const sign of [-1,1]){
 desired[i]=clamp(x+step*sign*(i===2?.55:1),...limits[i])
 const c=cost(desired);if(c<best){best=c;pick=desired[i]}
 }
 desired[i]=pick
 }
 }
}
let last=0, elapsed=1
function frame(ms){
 const dt=last?Math.min(.05,(ms-last)*.001):.016;last=ms;elapsed+=dt
 if(play){time+=dt;goal.copy(trajectory(time));sync()}
 vel.lerp(goal.clone().sub(prev).divideScalar(Math.max(.001,dt)).clampLength(0,1.6),1-Math.exp(-dt*14));prev.copy(goal)
 follow.lerp(goal,1-Math.exp(-dt*21))
 handFrame()
 future.copy(wrist).add(play?trajectory(time+.2).sub(goal):vel.clone().multiplyScalar(.2))
 if(elapsed>.032){optimize();elapsed=0}
 for(let i=0;i<body.length;i++)body[i]+=(desired[i]-body[i])*(1-Math.exp(-dt*11))
 trunk(body)
 // Keep both ankle targets reachable, including during interpolation.
 for(const s of sides){
  const upper=pos(rig[s+'UpLeg']).sub(feet[s])
  const maxHeight=Math.sqrt(Math.max(0,.888**2-upper.x**2-upper.z**2))
  rig.Hips.position.y-=100*Math.max(0,upper.y-maxHeight)
 }
 for(const s of sides){
 const sign=s==='Right'?-1:1
 chain(rig[s+'UpLeg'],rig[s+'Leg'],rig[s+'Foot'],feet[s],V(sign*.23,0,1))
 orient(rig[s+'Foot'],Q().setFromAxisAngle(V(0,1,0),sign*.14))
 }
 const gaze=follow.clone().sub(pos(rig.Head))
 orient(rig.Head,Q().setFromEuler(new T.Euler(clamp(-Math.atan2(gaze.y,Math.hypot(gaze.x,gaze.z)),-.55,.81),clamp(Math.atan2(gaze.x,gaze.z),-.92,.92),body[3]*.18,'YXZ')))
 const elbow=chain(rig.RightArm,rig.RightForeArm,rig.RightHand,wrist,V(-.72,-1,-.38))
 orient(rig.RightHand,handQ)
 const rest=pos(rig.LeftArm).add(V(.14,-.51,.13+body[0]*.1))
 chain(rig.LeftArm,rig.LeftForeArm,rig.LeftHand,rest,V(.36,-.12,-1))
 orient(rig.LeftHand,Q().setFromEuler(new T.Euler(-.38,0,-1.5,'ZXY')))
 for(const s of sides)for(const finger of ['Index','Middle','Ring','Pinky']){
 for(let i=1;i<=3;i++)rig[s+'Hand'+finger+i].rotation.z=(s==='Right'?[0,.17,.37,.39]:[0,-.2,-.33,-.28])[i]
 }
 // Contact proxy in the local hand frame.
 const palm=V(-.083,-.017,0).applyQuaternion(rot(rig.RightHand)).add(pos(rig.RightHand))
 const gap=Math.max(0,palm.distanceTo(goal)-R)
 const settling=body.some((v,i)=>Math.abs(v-desired[i])>.035)
 const status=$('#status');status.textContent=gap<.009?'已触及':settling||goal.distanceTo(follow)>.009?'跟随中':'超出范围'
 status.classList.toggle('warn',status.textContent==='超出范围')
 values[0].textContent=(gap*100).toFixed(1)+' cm';values[1].textContent=Math.round(elbow)+'°';values[2].textContent=Math.round(T.MathUtils.radToDeg(body[0]))+'°'
 ball.position.copy(goal);glow.position.copy(goal);halo.position.copy(goal);halo.quaternion.copy(cam.quaternion);spot.position.set(goal.x,.007,goal.z)
 drop.geometry.setFromPoints([goal,spot.position]);drop.computeLineDistances();drop.frustumCulled=false
 renderer.render(scene,cam)
}
