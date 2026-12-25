import {makeModel,Planner,H,N,path,PERIOD,R,names,dimensions,feet as anchors,target} from './solver.js'
import {benchmark} from './benchmark.js'
import * as T from 'three'
import {GLTFLoader} from '../build-tools/package/examples/jsm/loaders/GLTFLoader.js'
import {OrbitControls} from '../build-tools/package/examples/jsm/controls/OrbitControls.js'
const $=s=>document.querySelector(s), all=s=>[...document.querySelectorAll(s)]
const V=(...a)=>new T.Vector3(...a), Q=()=>new T.Quaternion(), clamp=T.MathUtils.clamp
const canvas=$('canvas'), renderer=new T.WebGLRenderer({canvas,antialias:true})
const scene=new T.Scene(), cam=new T.PerspectiveCamera(33,1,.015,70), orbit=new OrbitControls(cam,canvas)
scene.background=new T.Color(0x1c2939); scene.fog=new T.FogExp2(0x1c2939,.115)
orbit.enablePan=false; orbit.minDistance=1.5; orbit.maxDistance=8; orbit.maxPolarAngle=1.72
let compare=false,compact=false,view
function resetView(){cam.position.set(-3.69,1.82,1.88);orbit.target.set(0,.93,.23);orbit.update()}
function resize(){
 const w=innerWidth,h=innerHeight
 compact=w<=890
 renderer.setPixelRatio(Math.min(devicePixelRatio,1.75));renderer.setSize(w,h)
 const top=compact?(h<=550?75:108):80,bottom=compact?(h<=550?90:243):110
 const worldW=compare?w/3:compact?w:w-314
 const worldH=h-top-(compare?112:bottom)
 view={w,h,worldH,worldW,top}
 cam.clearViewOffset()
 cam.fov=2*Math.atan(Math.max(1.13/Math.max(150,worldH),.98/worldW)*h/4.05)*180/Math.PI
 cam.aspect=(compare?worldW:w)/h
 if(compare)cam.setViewOffset(worldW,h,0,(h-worldH)/2-top,worldW,h)
 else cam.setViewOffset(w,h,(w-worldW)/2,(h-worldH)/2-top,w,h)
 cam.updateProjectionMatrix()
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
const ball=mesh(new T.SphereGeometry(R,48,32),new T.MeshStandardMaterial({color:0xff660e,roughness:.26,emissive:0xff4000,emissiveIntensity:.46}))
const halo=ring(.107,.0023,0xffb469,.84),spot=ring(.073,.004,0xff9140,.85)
const drop=new T.Line(new T.BufferGeometry().setFromPoints([V(),V()]),new T.LineDashedMaterial({color:0xffad6a,dashSize:.025,gapSize:.022,transparent:true,opacity:.6}));scene.add(drop)
const glow=new T.PointLight(0xff8031,.07,.45);scene.add(glow)
const rig={}, origin={}, feet={},sides=['Right','Left'], pos=b=>b.getWorldPosition(V()), rot=b=>b.getWorldQuaternion(Q())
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
 for(const side of sides){
  const sign=side==='Right'?-1:1
  feet[side]=V(sign*.152,.092,sign*.05)
  shadow(sign*.152,sign*.05+.043,.25,.47)
 }
 helper=new T.SkeletonHelper(model);helper.material.depthTest=false;helper.material.transparent=true;helper.material.opacity=.88;helper.renderOrder=8;helper.visible=false;scene.add(helper)
 $('#bones').onclick=()=>{helper.visible=!helper.visible;$('#bones').classList.toggle('active',helper.visible)}
 model.updateMatrixWorld(true);init();$('#loading').remove()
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

const start=V(-.28,1.27,.69),goal=start.clone(),velocity=V(),previous=start.clone()
let track=0,active=2,playing=false,time=0,speed=1,model,players=[],last=0,acc=0,dirty=true,showPath=true
const inputs=all('.xyz input'),axes=['x','y','z'],modes=all('.mode'),cards=all('.card')
const trackNames=['手动','远近','高低','八字']
const samples=names.map(()=>({plan:[],execution:[]}))
function record(a,t){a.push(t);if(a.length>32)a.shift()}
function mean(a){return a.length?a.reduce((s,x)=>s+x)/a.length:0}
function sync(){
 inputs.forEach((el,i)=>{
  el.value=Math.round(goal[axes[i]]*100)
  el.style.setProperty('--v',100*(+el.value-el.min)/(el.max-el.min)+'%')
  el.previousElementSibling.textContent=el.value+' cm'
 })
 $('#seek').value=time;$('#seek').style.setProperty('--v',100*time/PERIOD+'%')
 $('#stamp').textContent=time.toFixed(2)+' / 6 s'
}
const trace=new T.Line(new T.BufferGeometry(),new T.LineDashedMaterial({color:0xffab62,transparent:true,opacity:.54,dashSize:.018,gapSize:.021,depthWrite:false}))
scene.add(trace)
const dots=Array.from({length:N},()=>mesh(new T.SphereGeometry(.012,12,8),new T.MeshBasicMaterial({color:0xffca96})))
function redrawPath(){
 trace.visible=!!track&&showPath
 if(!trace.visible)return
 trace.geometry.dispose()
 trace.geometry=new T.BufferGeometry().setFromPoints(Array.from({length:161},(_,i)=>path(track,i*PERIOD/160)))
 trace.computeLineDistances()
}
function playback(run){
 playing=run
 $('#play').innerHTML='<svg viewBox="0 0 24 24" style="fill:currentColor">'+(playing?'<path d="M7 5h3v14H7zM14 5h3v14h-3z"/>':'<path d="M7 4v16l12-8z"/>')+'</svg>'
 $('#play').setAttribute('aria-label',playing?'暂停':'播放')
}
function select(m,run=m!==0){
 track=m;time=0;velocity.set(0,0,0)
 if(m)goal.copy(path(m,0))
 previous.copy(goal)
 if(m)restart()
 all('[data-track]').forEach((el,i)=>el.classList.toggle('active',i===m))
 $('#seek').disabled=!m
 redrawPath();playback(run);sync();dirty=true
}
function manual(){
 if(track)select(0)
 dirty=true;sync()
}
function choose(i){
 if(!compare && i!==active)players[i]=null
 active=i
 modes.forEach((el,m)=>{el.classList.toggle('active',i===m);el.setAttribute('aria-pressed',i===m)})
 cards.forEach((el,m)=>el.classList.toggle('selected',i===m))
 $('#dof').textContent=dimensions[i]+' × 4'
 dirty=true
}
function multi(flag){
 if(flag)restart()
 compare=flag;document.body.classList.toggle('compare',flag);$('#compare').classList.toggle('active',flag)
 $('#compareText').textContent=flag?'单视图':'并排'
 resize();dirty=true
}
function restart(){
 players=[];acc=0
 samples.forEach(s=>{s.plan.length=s.execution.length=0})
 velocity.set(0,0,0);previous.copy(goal);dirty=true
}
function init(){
 model=makeModel(origin)
 select(0);choose(2)
 inputs.forEach((el,i)=>el.oninput=()=>{goal[axes[i]]=el.value/100;manual()})
 all('[data-track]').forEach((el,i)=>el.onclick=()=>select(i))
 modes.forEach((el,i)=>el.onclick=()=>choose(i))
 cards.forEach((el,i)=>el.onclick=()=>{choose(i);multi(false)})
 $('#play').onclick=()=>track?playback(!playing):select(1)
 $('#compare').onclick=()=>multi(!compare)
 $('#reset').onclick=()=>{goal.copy(start);select(0);resetView();restart()}
 $('#trail').onclick=()=>{showPath=!showPath;$('#trail').classList.toggle('active',showPath);redrawPath()}
 $('#speed').onclick=()=>{speed=speed===1?.5:speed===.5?.25:1;$('#speed').textContent=speed+'×'}
 $('#seek').oninput=e=>{playback(false);time=+e.target.value;goal.copy(path(track,time));sync();restart()}
 $('#measure').onclick=measure
 $('#done').onclick=()=>$('#results').close()
 $('#again').onclick=measure
 $('#results').onclose=()=>{last=0;playback(resume)}
 addEventListener('keydown',e=>{
  if($('#results').open||e.target.tagName==='INPUT')return
  if(e.code==='Space'){e.preventDefault();$('#play').click()}
  if('123'.includes(e.key)&&e.key.length===1){choose(+e.key-1);multi(false)}
 })
 const ray=new T.Raycaster(),plane=new T.Plane(),offset=V()
 let drag=null,pane=0
 function cast(e){ray.setFromCamera(new T.Vector2((e.clientX/(compare?innerWidth/3:innerWidth)-pane)*2-1,1-e.clientY/innerHeight*2),cam)}
 canvas.addEventListener('pointerdown',e=>{
  if(drag!==null)return
  pane=compare?Math.min(2,Math.floor(e.clientX*3/innerWidth)):0
  cast(e);if(ray.ray.distanceToPoint(goal)>.135)return
  orbit.enabled=false;drag=e.pointerId;canvas.setPointerCapture(drag)
  if(track)select(0)
  plane.setFromNormalAndCoplanarPoint(cam.getWorldDirection(V()),goal)
  offset.copy(goal).sub(ray.ray.intersectPlane(plane,V()))
 },true)
 canvas.addEventListener('pointermove',e=>{
  if(drag===null)pane=compare?Math.floor(e.clientX*3/innerWidth):0
  cast(e);canvas.style.cursor=drag!==null?'grabbing':ray.ray.distanceToPoint(goal)<.135?'grab':'default'
  if(drag!==e.pointerId)return
  const p=ray.ray.intersectPlane(plane,V());if(!p)return
  goal.copy(p).add(offset).clamp(V(-.85,.18,.28),V(.34,2.05,1.24));manual()
 })
 for(const name of ['pointerup','pointercancel','lostpointercapture'])canvas.addEventListener(name,e=>{if(drag===e.pointerId){orbit.enabled=true;drag=null}})
 renderer.setAnimationLoop(frame)
}
function apply(p){
 const {t,q,chains,g}=p
 rig.Hips.position.set(q[0]*100,q[1]*100,q[2]*100)
 rig.Hips.quaternion.copy(t.hip)
 for(const k of ['Spine','Spine1','Spine2'])rig[k].quaternion.copy(t.turn)
 rig.RightShoulder.quaternion.copy(t.clav);rig.LeftShoulder.rotation.z=-.12
 for(const [i,[a,b,c]] of [['RightArm','RightForeArm','RightHand'],['RightUpLeg','RightLeg','RightFoot'],['LeftUpLeg','LeftLeg','LeftFoot']].entries()){
  aim(rig[a],origin[b].clone().normalize(),chains[i].a)
  aim(rig[b],origin[c].clone().normalize(),chains[i].b)
  orient(rig[c],i?Q().setFromAxisAngle(V(0,1,0),i===1?-.14:.14):g.hand)
 }
 const gaze=goal.clone().sub(pos(rig.Head))
 orient(rig.Head,Q().setFromEuler(new T.Euler(clamp(-Math.atan2(gaze.y,Math.hypot(gaze.x,gaze.z)),-.55,.81),clamp(Math.atan2(gaze.x,gaze.z),-.92,.92),q[7]*.18,'YXZ')))
 const rest=pos(rig.LeftArm).add(V(.155,-.505,.13+(q[3]+q[5])*.1))
 chain(rig.LeftArm,rig.LeftForeArm,rig.LeftHand,rest,V(.36,-.12,-1))
 orient(rig.LeftHand,Q().setFromEuler(new T.Euler(-.38,0,-1.5,'ZXY')))
 for(const s of sides)for(const finger of ['Index','Middle','Ring','Pinky'])
  for(let i=1;i<=3;i++)rig[s+'Hand'+finger+i].rotation.z=(s==='Right'?[0,.17,.37,.39]:[0,-.2,-.33,-.28])[i]
 const hand=pos(rig.RightHand).distanceTo(g.wrist)*1000
 const foot=Math.max(...sides.map((s,i)=>pos(rig[s+'Foot']).distanceTo(anchors[i])))*1000
 return [hand,foot]
}
let nextRead=0
function mm(n){return n<.01?'<0.01':n.toFixed(n>=10?1:2)}
function frame(ms){
 if($('#results').open)return
 const dt=last?Math.min(.09,(ms-last)*.001):.016;last=ms
 const run=playing?dt*speed:track?0:dt
 if(playing){time=(time+run)%PERIOD;goal.copy(path(track,time));sync()}
 velocity.lerp(goal.clone().sub(previous).divideScalar(Math.max(.001,dt)).clampLength(0,1.1),1-Math.exp(-dt*18))
 previous.copy(goal)
 const predict=t=>target(playing?path(track,time-acc+t):goal.clone().addScaledVector(velocity,track?0:Math.min(t,.16)))
 ball.position.copy(goal);glow.position.copy(goal);halo.position.copy(goal);halo.quaternion.copy(cam.quaternion);spot.position.set(goal.x,.007,goal.z)
 drop.geometry.setFromPoints([goal,spot.position]);drop.computeLineDistances();drop.frustumCulled=false
 dots.forEach((dot,i)=>{dot.visible=!!track&&showPath;dot.position.copy(path(track,time+H*(i+1)))})
 acc+=run
 const tick=acc>=H
 if(tick)acc%=H
 const ids=compare?[0,1,2]:[active],g=target(goal)
 const {w,h,worldW}=view
 renderer.setScissorTest(compare)
 for(const m of ids){
  let p=players[m]
  if(!p)players[m]=p=new Planner(model,m,g)
  const data=samples[m]
  if(tick||dirty){
   if(tick)p.advance()
   const before=performance.now();p.plan(predict);record(data.plan,performance.now()-before)
  }
  const begin=performance.now(),pose=p.sample(acc,g)
  record(data.execution,performance.now()-begin)
  const [hand,foot]=apply(pose)
  if(ms>=nextRead||dirty){
   const cost=mean(data.plan).toFixed(2)
   if(m===active){
    $('#status').textContent=hand<2?'接触':hand<20?'跟随':'未触及'
    $('#status').classList.toggle('warn',hand>=2)
    const txt=[cost+' ms',mean(data.execution).toFixed(3)+' ms',mm(hand)+' mm',mm(foot)+' mm',Math.round(pose.chains[0].bend*57.2958)+'°',Math.round((pose.q[3]+pose.q[5])*57.2958)+'°']
    all('.val').forEach((v,i)=>v.textContent=txt[i])
   }
   if(compare){
    cards[m].querySelector('strong').textContent=cost+' ms'
    cards[m].querySelector('small').textContent='手 '+mm(hand)+' mm　脚 '+mm(foot)+' mm'
   }
  }
  if(compare){
   renderer.setViewport(m*worldW,0,worldW,h);renderer.setScissor(m*worldW,0,worldW,h)
  }else renderer.setViewport(0,0,w,h)
  renderer.render(scene,cam)
 }
 if(ms>=nextRead)nextRead=ms+140
 dirty=false
}
let resume=false,runId=0
async function measure(){
 const dialog=$('#results'),trackId=track||3,token=++runId
 if(!dialog.open){resume=playing;playback(false);dialog.showModal()}
 $('#again').disabled=true
 $('#report').innerHTML=''
 $('#benchmarkTitle').textContent=trackNames[trackId]+'轨迹 · 6 秒固定回放'
 const run=benchmark(model,trackId)
 let r
 do{
  await new Promise(requestAnimationFrame)
  if(token!==runId)return
  if(!dialog.open){$('#again').disabled=false;return}
  const until=performance.now()+23
  do{r=run.next()}while(!r.done&&performance.now()<until)
  if(!r.done)$('#report').textContent='正在对比三种模式　'+Math.round(r.value*100)+'%'
 }while(!r.done)
 const rows=r.value,max=Math.max(...rows.map(r=>r[0].avg))
 $('#report').innerHTML='<table><thead><tr><th>求解模式</th><th>规划均值</th><th>规划 P95</th><th>单帧执行</th><th>手部峰值</th><th>脚部峰值</th></tr></thead><tbody>'+rows.map(([plan,exec,hand,foot],i)=>'<tr><td>'+names[i]+'<div class="bar" style="width:'+100*plan.avg/max+'%"></div></td><td>'+plan.avg.toFixed(2)+'</td><td>'+plan.p95.toFixed(2)+'</td><td>'+exec.avg.toFixed(3)+'</td><td>'+mm(hand.max).replace('<','&lt;')+'</td><td>'+mm(foot.max).replace('<','&lt;')+'</td></tr>').join('')+'</tbody></table>'
 $('#again').disabled=false
}
