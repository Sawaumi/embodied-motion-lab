import {makeModel,R} from './solver.js'
import {generate,duration,FPS,path} from './walk.js'
import * as T from 'three'
import {GLTFLoader} from '../build-tools/package/examples/jsm/loaders/GLTFLoader.js'
import {OrbitControls} from '../build-tools/package/examples/jsm/controls/OrbitControls.js'
const $=s=>document.querySelector(s), all=s=>[...document.querySelectorAll(s)]
const V=(...a)=>new T.Vector3(...a), Q=()=>new T.Quaternion(), clamp=T.MathUtils.clamp
const canvas=$('canvas'), renderer=new T.WebGLRenderer({canvas,antialias:true})
const scene=new T.Scene(), cam=new T.PerspectiveCamera(33,1,.015,70), orbit=new OrbitControls(cam,canvas)
scene.background=new T.Color(0x1c2939); scene.fog=new T.FogExp2(0x1c2939,.115)
orbit.enablePan=false; orbit.minDistance=1.5; orbit.maxDistance=8; orbit.maxPolarAngle=1.72

let angle=0
function resetView(){
 orbit.target.set(0,.94,.24)
 cam.position.copy(orbit.target).add([V(-4.1,1.04,2.04),V(-4.5,.38,0),V(0,.7,4.5),V(-.01,4.5,.1)][angle])
 orbit.update()
}
function resize(){
 const w=canvas.clientWidth,h=canvas.clientHeight
 renderer.setPixelRatio(Math.min(devicePixelRatio,2));renderer.setSize(w,h,false)
 cam.fov=2*Math.atan(Math.max(1.08/Math.max(125,h-(h<450?82:116)),1.02/w)*h/4.58)*180/Math.PI
 cam.aspect=w/h;cam.updateProjectionMatrix()
}
resetView();resize();new ResizeObserver(resize).observe(canvas)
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
function shadow(x,z,w,h){
 const c=document.createElement('canvas');c.width=c.height=128;const ctx=c.getContext('2d'),g=ctx.createRadialGradient(64,64,0,64,64,64)
 g.addColorStop(0,'#000e');g.addColorStop(1,'#0000');ctx.fillStyle=g;ctx.fillRect(0,0,128,128)
 const s=mesh(new T.PlaneGeometry(w,h),new T.MeshBasicMaterial({map:new T.CanvasTexture(c),transparent:true,depthWrite:false}));s.rotation.x=-Math.PI/2;s.position.set(x,.006,z);return s
}
const ball=mesh(new T.SphereGeometry(R,48,32),new T.MeshStandardMaterial({color:0xff660e,roughness:.26,emissive:0xff4000,emissiveIntensity:.46}))
const halo=ring(.107,.0023,0xffb469,.84),spot=ring(.073,.004,0xff9140,.85)
const drop=new T.Line(new T.BufferGeometry().setFromPoints([V(),V()]),new T.LineDashedMaterial({color:0xffad6a,dashSize:.025,gapSize:.022,transparent:true,opacity:.6}));scene.add(drop)
const glow=new T.PointLight(0xff8031,.07,.45);scene.add(glow)
const rig={}, origin={},sides=['Right','Left'], pos=b=>b.getWorldPosition(V()), rot=b=>b.getWorldQuaternion(Q())
function orient(b,q){b.quaternion.copy(rot(b.parent).invert().multiply(q))}
function aim(b,axis,dir){orient(b,Q().setFromUnitVectors(axis,dir.clone().normalize()))}
let helper
const glb=Uint8Array.from(atob($('#data').textContent),c=>c.charCodeAt(0))
new GLTFLoader().parse(glb.buffer,'',({scene:model})=>{
 scene.add(model)
 model.traverse(b=>{
  if(b.isBone){const key=b.name.replace('mixamorig','');rig[key]=b;origin[key]=b.position.clone().multiplyScalar(.01)}
  if(b.isMesh){const dark=b.name.includes('Joint');b.material=new T.MeshStandardMaterial({color:dark?0x344252:0xbac9d6,metalness:dark?.52:.24,roughness:dark?.29:.39})}
 })
 model.updateMatrixWorld(true)
 helper=new T.SkeletonHelper(model);helper.material.depthTest=false;helper.material.transparent=true;helper.material.opacity=.88;helper.renderOrder=8;helper.visible=false;scene.add(helper)
 $('#bones').onclick=()=>{helper.visible=!helper.visible;$('#bones').classList.toggle('active',helper.visible)}
 model.updateMatrixWorld(true);init();$('#loading').remove()
},e=>$('#loading').textContent=e.message)

function apply(p){
 const {t,q,chains,g}=p
 rig.Hips.position.set(q[0]*100,q[1]*100,q[2]*100)
 rig.Hips.quaternion.copy(t.hip)
 for(const k of ['Spine','Spine1','Spine2'])rig[k].quaternion.copy(t.turn)
 rig.RightShoulder.quaternion.copy(t.clav);rig.LeftShoulder.rotation.z=-.12
 for(const [i,[a,b,c]] of [['RightArm','RightForeArm','RightHand'],['RightUpLeg','RightLeg','RightFoot'],['LeftUpLeg','LeftLeg','LeftFoot']].entries()){
  aim(rig[a],origin[b].clone().normalize(),chains[i].a)
  aim(rig[b],origin[c].clone().normalize(),chains[i].b)
  orient(rig[c],i?Q():g.hand)
 }
 const gaze=g.ball.clone().sub(pos(rig.Head))
 orient(rig.Head,Q().setFromEuler(new T.Euler(clamp(-Math.atan2(gaze.y,Math.hypot(gaze.x,gaze.z)),-.55,.81),clamp(Math.atan2(gaze.x,gaze.z),-.92,.92),q[7]*.18,'YXZ')))

 aim(rig.LeftArm,origin.LeftForeArm.clone().normalize(),p.freeChain.a)
 aim(rig.LeftForeArm,origin.LeftHand.clone().normalize(),p.freeChain.b)
 orient(rig.LeftHand,Q().setFromEuler(new T.Euler(-.38,0,-1.5,'ZXY')))
 for(const s of sides)for(const finger of ['Index','Middle','Ring','Pinky'])
  for(let i=1;i<=3;i++)rig[s+'Hand'+finger+i].rotation.z=(s==='Right'?[0,.17,.37,.39]:[0,-.2,-.33,-.28])[i]
}
const mint='#5af3cd',yellow='#ffda6b',colors=['#ffa5cd','#84baff']
const disk=shadow(0,0,1.4,1.04),shadows=sides.map(()=>shadow(0,0,.27,.5))
function line(points,color,dash=false){
 const props={color,transparent:true,opacity:.83,dashSize:.025,gapSize:.017,depthTest:false}
 const obj=new T.Line(new T.BufferGeometry().setFromPoints(points),dash?new T.LineDashedMaterial(props):new T.LineBasicMaterial(props))
 obj.frustumCulled=false;obj.renderOrder=4;scene.add(obj);obj.computeLineDistances()
 return obj
}
function rect(p){return [[-1,-1],[-1,1],[1,1],[1,-1],[-1,-1]].map(([x,z])=>V(p.x+x*.055,.013,p.z+.05+z*.114))}
function marker(geo,color){
 const m=mesh(geo,new T.MeshBasicMaterial({color,depthTest:false,transparent:true}));m.renderOrder=6;return m
}
const mass=marker(new T.SphereGeometry(.028,20,16),mint),projection=ring(.043,.01,mint,1)
projection.material.depthTest=false;projection.renderOrder=5
const pressure=marker(new T.OctahedronGeometry(.036),yellow)
const plumb=line([V(),V()],mint,true),gap=line([V(),V()],yellow),landing=line(rect(V()),'white',true)
const traces=[mint,yellow].map(color=>line(Array.from({length:39},()=>V()),color))
const pads=colors.map(color=>{const p=mesh(new T.PlaneGeometry(.114,.235),new T.MeshBasicMaterial({color,transparent:true,depthWrite:false}));p.rotation.x=-Math.PI/2;return p})
const future=line(Array.from({length:61},()=>V()),'#ffac62',true)
let plan,frames,model,show=true,playing=true,speed=1,time=0,last=0
const cache=new Map(),label=s=>s.side?'左脚':'右脚'
function select(dir){
 if(!cache.has(dir))cache.set(dir,generate(model,dir))
 ;({plan,frames}=cache.get(dir))
 all('[data-dir]').forEach(b=>b.classList.toggle('active',+b.dataset.dir===dir))
 $('#marks').innerHTML=plan.steps.map(s=>'<i style="background:'+colors[s.side]+';left:'+100*s.lift/duration+'%;width:'+100*(s.land-s.lift)/duration+'%"></i>').join('')
 future.geometry.setFromPoints(Array.from({length:61},(_,i)=>path(i*duration/60,dir)));future.computeLineDistances()
 time=last=0;play(true)
}
function play(run){playing=run;$('#play').textContent=run?'暂停':'播放'}
function seek(t){time=clamp(t,0,duration);play(false)}
function init(){
 model=makeModel(origin);select(0)
 all('[data-dir]').forEach(b=>b.onclick=()=>select(+b.dataset.dir))
 $('#play').onclick=()=>{if(time>=duration)time=0;play(!playing)}
 $('#reset').onclick=()=>{time=0;play(true)}
 $('#next').onclick=()=>seek(Math.ceil((plan.steps.find(s=>s.lift>time+.01)??plan.steps[0]).lift*FPS)/FPS)
 $('#seek').oninput=e=>seek(e.target.value/FPS)
 $('#speed').onclick=e=>{speed=speed===1?.5:speed===.5?.25:1;e.target.textContent=speed+'×'}
 $('#view').onclick=()=>{angle=(angle+1)%4;resetView()}
 $('#show').onclick=e=>{show=!show;e.target.classList.toggle('active',show)}
 addEventListener('keydown',e=>{
  if(e.code==='Space'){e.preventDefault();$('#play').click()}
  if(['ArrowLeft','ArrowRight'].includes(e.code)){e.preventDefault();seek(time+(e.code==='ArrowRight'?1:-1)/FPS)}
 })
 renderer.setAnimationLoop(frame)
}
function draw(id){
 const el=$(id),w=el.clientWidth,h=el.clientHeight,c=el.getContext('2d')
 if(el.width!==w*2||el.height!==h*2){el.width=w*2;el.height=h*2}
 c.setTransform(2,0,0,2,0,0);c.clearRect(0,0,w,h)
 return {w,h,c}
}
function overhead(f,i,s){
 const {w,h,c}=draw('#map'),k=Math.min(w/.84,h/1.12)
 const X=x=>w/2-(x-f.c.x)*k,Y=z=>h*.59-(z-f.c.z)*k
 function path2(points,color,width=1){
  c.beginPath();c.strokeStyle=color;c.lineWidth=width
  for(const p of points)c.lineTo(X(p.x),Y(p.z))
  c.stroke()
 }
 for(let j=-10;j<=18;j++){
  const v=j*.2
  path2([V(v,0,-1),V(v,0,3)],'#1d2e3c')
  path2([V(-1,0,v),V(1,0,v)],'#1d2e3c')
 }
 c.font='11px sans-serif';c.fillStyle='#9eafbe';c.fillText('↑ 前',8,16)
 for(const [j,p] of f.feet.entries()){
  const load=j?1-f.r:f.r
  c.globalAlpha=.18+.65*load;c.fillStyle=colors[j];c.fillRect(X(p.x+.055),Y(p.z+.164),.11*k,.228*k)
  c.globalAlpha=1;path2(rect(p),colors[j])
  c.fillStyle=colors[j];c.textAlign='center';c.fillText(j?'左':'右',X(p.x),Y(p.z-.064)+13)
 }
 c.textAlign='left'
 if(f.t<s.land){c.setLineDash([4,3]);path2(rect(s.to),'white',1.5);c.setLineDash([])}
 const history=frames.slice(max0(i-38),i+1)
 path2(history.map(v=>v.check),yellow+'88',1.5);path2(history.map(v=>v.pose.com),mint+'99',1.5)
 path2([f.c,f.check],'#d1dcdf')
 c.fillStyle=mint;c.beginPath();c.arc(X(f.c.x),Y(f.c.z),5,0,Math.PI*2);c.fill()
 c.save();c.translate(X(f.check.x),Y(f.check.z));c.rotate(.7854);c.fillStyle=yellow;c.fillRect(-4,-4,8,8);c.restore()
}
const max0=x=>Math.max(0,x)
function plot(i){
 const {w,h,c}=draw('#chart')
 if(!w)return
 for(let j=0;j<2;j++){
  c.strokeStyle=colors[j];c.beginPath();c.lineWidth=1.6
  frames.forEach(({r},k)=>c.lineTo(k*w/(frames.length-1),3+(j?r:1-r)*(h-6)))
  c.stroke()
 }
 c.fillStyle='white';c.fillRect(i*w/(frames.length-1),0,1.5,h)
}
let shown
function ui(f,i,s){
 $('#seek').value=i;$('#stamp').textContent=f.t.toFixed(2)+' / 7.50 s'
 $('#phase').textContent=f.phase
 const r=Math.round(f.r*100)
 $('#l').textContent=100-r+'%';$('#r').textContent=r+'%';$('#left').style.width=100-f.r*100+'%'
 $('#contact').textContent=(f.err[0]<.002?'右腕到位':'偏差 '+Math.round(f.err[0]*1000)+' mm')+' · 前倾 '+Math.round(f.x[0]*57.296)+'°'
 if(shown!==s){
  shown=s
  $('#step').textContent=label(s)+'向前 '+Math.round((s.to.z-s.from.z)*100)+' cm'
  $('#count').textContent='第 '+(plan.steps.indexOf(s)+1)+' / '+plan.steps.length+' 步'
  const dx=s.to.x-s.from.x
  $('#detail').innerHTML='离地 '+s.lift.toFixed(2)+' s　落地 '+s.land.toFixed(2)+' s<br>横移'+(Math.abs(dx)<.005?' 0':dx>0?' 向左 '+Math.round(dx*100):' 向右 '+Math.round(-dx*100))+' cm　抬脚 '+Math.round(s.height*100)+' cm'
  $('#rank').innerHTML=[0,2,1].map(j=>'<div class="'+(j===s.side+1?'won':'')+'">'+['原地','右步','左步'][j]+'<b>'+s.scores[j].toFixed(3)+'</b></div>').join('')
 }
 overhead(f,i,s);plot(i)
}
function frame(ms){
 if(playing&&last)time+=Math.min(.08,(ms-last)*.001)*speed
 if(time>=duration){time=duration;play(false)}
 last=ms
 const i=Math.round(time*FPS),f=frames[i],s=plan.steps.find(v=>v.land+.32>f.t)||plan.steps.at(-1)
 apply(f.pose)
 const focus=V(f.ball.x+.22,.94,f.ball.z-.32)
 cam.position.add(focus.clone().sub(orbit.target));orbit.target.copy(focus);orbit.update()
 ball.position.copy(f.ball);glow.position.copy(f.ball);halo.position.copy(f.ball);halo.quaternion.copy(cam.quaternion)
 spot.position.set(f.ball.x,.008,f.ball.z)
 drop.geometry.setFromPoints([f.ball,spot.position]);drop.computeLineDistances();drop.frustumCulled=false
 disk.position.set(f.c.x,.006,f.c.z)
 f.feet.forEach((p,j)=>{
  shadows[j].position.set(p.x,.007,p.z+.05);shadows[j].material.opacity=1-7*(p.y-.092)
  pads[j].position.set(p.x,.009,p.z+.05);pads[j].material.opacity=.72*(j?1-f.r:f.r)
 })
 mass.position.copy(f.pose.com);projection.position.copy(f.c);projection.position.y=.018
 pressure.position.copy(f.check);pressure.position.y=.024
 plumb.geometry.setFromPoints([mass.position,projection.position]);plumb.computeLineDistances()
 gap.geometry.setFromPoints([projection.position,pressure.position])
 landing.geometry.setFromPoints(rect(s.to));landing.visible=show&&f.t<s.land
 traces.forEach((o,j)=>o.geometry.setFromPoints(Array.from({length:39},(_,k)=>{
  const a=frames[max0(i-k)];return (j?a.check:a.c).clone().setY(.012)
 })))
 for(const o of [mass,projection,pressure,plumb,gap,...traces,...pads,drop,spot,halo,future])o.visible=show
 ui(f,i,s);renderer.render(scene,cam)
}



