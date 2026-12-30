import {mountChase} from './live.js'
import {toeBend,footLength} from './contact.js'
import {ANKLE} from './walk.js'
import {adaptiveChoices} from './adaptive.js'
import {walkingChoices} from './stride.js'
const continuous=typeof CONTINUOUS!=='undefined'&&CONTINUOUS
import {strategies} from './follow.js'
import {smoothHeight,verticalStats} from './vertical.js'
import {compareEndings,rank} from './finish.js'
import {measure} from './burden.js'
import {makeModel,R,inverse,forward} from './solver.js'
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
 if(!w||!h)return
 // A modest supersample on low-DPI displays. Avoid driving a large
 // viewport beyond the native pixel count to keep frame time predictable.
 const ratio=Math.min(devicePixelRatio,2)
 const extra=continuous?Math.min(1.5,Math.sqrt(2100000/Math.max(1,w*h))):1
 renderer.setPixelRatio(Math.max(ratio,extra));renderer.setSize(w,h,false)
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
  // The hips travel in skeleton space, outside the cached bind-pose sphere.
  if(b.isSkinnedMesh)b.frustumCulled=false
  if(b.isMesh){const dark=b.name.includes('Joint');b.material=new T.MeshStandardMaterial({color:dark?0x344252:0xbac9d6,metalness:dark?.52:.24,roughness:dark?.29:.39})}
 })
 model.updateMatrixWorld(true)
 helper=new T.SkeletonHelper(model);helper.material.depthTest=false;helper.material.transparent=true;helper.material.opacity=.88;helper.renderOrder=8;helper.visible=false;scene.add(helper)
 $('#bones').onclick=()=>{helper.visible=!helper.visible;$('#bones').classList.toggle('active',helper.visible)}
 model.updateMatrixWorld(true)
 const pursuit=typeof PURSUIT!=='undefined'&&PURSUIT
 if(pursuit||continuous&&['#live','#v5'].includes(globalThis.location?.hash)){
  mountChase({v10:typeof TURNING!=='undefined'&&TURNING,v9:typeof ROUTE!=='undefined'&&ROUTE,v8:typeof GRASP!=='undefined'&&GRASP,v7:typeof WHOLE!=='undefined'&&WHOLE,v6:typeof EMBODIED!=='undefined'&&EMBODIED,pursuit,T,scene,model,rig,ground,grid,body:makeModel(origin),cam,orbit,renderer,canvas,ball,glow,halo,spot,drop,apply,placeAnkle,disk,shadows,pads,landing,mass,projection,pressure,plumb,gap,traces,future})
 }else init()
 $('#loading')?.remove()
},e=>$('#loading').textContent=e.message)

// Preserve axial rotation by aligning both the long axis and hinge.
// Xbot binds its legs along -Y and its arms along +/-X.
function hinge(a,b,c,chain,hand){
 const basis=(axis,normal)=>{
  const x=axis.clone().normalize(),z=x.clone().cross(normal).normalize()
  return Q().setFromRotationMatrix(new T.Matrix4().makeBasis(x,z.clone().cross(x),z))
 }
 const n=chain.a.clone().cross(chain.b).normalize()
 const bind=hand?V(0,a==='RightArm'?1:-1,0):V(1,0,0)
 const joint=(child,axis)=>basis(axis,n).multiply(basis(origin[child],bind).invert())
 orient(rig[a],joint(b,chain.a))
 const lower=joint(c,chain.b)
 if(hand){
  const rel=hand.clone().multiply(lower.clone().invert())
  const twist=2*Math.atan2(V(rel.x,rel.y,rel.z).dot(chain.b)*Math.sign(rel.w),Math.abs(rel.w))
  lower.premultiply(Q().setFromAxisAngle(chain.b,.55*clamp(twist,-1.4,1.4)))
 }
 orient(rig[b],lower)
}
// Reconstruct the interpolated leg with the same hip anchor and bone
// lengths. Skin contact is nonlinear in ankle pitch and toe bend.
function placeAnkle(j,L,ankle,yaw,pitch,bend,pole=0){
 const side=sides[j],a=side+'UpLeg',b=side+'Leg',c=side+'Foot'
 const delta=ankle.sub(pos(rig[a]))
 const chain=forward(j+1,inverse(j+1,delta,L,pole),L)
 hinge(a,b,c,chain)
 orient(rig[c],Q().setFromEuler(new T.Euler(pitch,yaw,0,'YXZ')))
 rig[side+'ToeBase'].rotation.x=bend
}
function apply(p){
 const {t,q,chains,g}=p
 rig.Hips.position.set(q[0]*100,q[1]*100,q[2]*100)
 rig.Hips.quaternion.copy(t.hip)
 for(const [i,k] of ['Spine','Spine1','Spine2'].entries())rig[k].quaternion.copy(t.turns?.[i]??t.turn)
 rig.RightShoulder.quaternion.copy(t.clav)
 if(t.leftClav)rig.LeftShoulder.quaternion.copy(t.leftClav)
 else rig.LeftShoulder.rotation.set(0,0,-.12)
 for(const [i,[a,b,c]] of [['RightArm','RightForeArm','RightHand'],['RightUpLeg','RightLeg','RightFoot'],['LeftUpLeg','LeftLeg','LeftFoot']].entries()){
  if(p.gaze)hinge(a,b,c,chains[i],i?null:g.hand)
  else{
   aim(rig[a],origin[b].clone().normalize(),chains[i].a)
   aim(rig[b],origin[c].clone().normalize(),chains[i].b)
  }
  orient(rig[c],i?Q().setFromEuler(new T.Euler(p.angles?.[i-1]??0,p.footYaw?.[i-1]??0,0,'YXZ')):g.hand)
 }
 for(const [j,side] of sides.entries())rig[side+'ToeBase'].rotation.x=p.toes?.[j]??toeBend(p.angles?.[j]??0)
 if(p.gaze){
  const [yaw,pitch,roll]=p.gaze
  const look=Q().setFromEuler(new T.Euler(pitch,yaw,roll,'YXZ'))
  rig.Neck.quaternion.copy(Q().slerp(t.rot.clone().invert().multiply(look),.40))
  orient(rig.Head,look)
  hinge('LeftArm','LeftForeArm','LeftHand',p.freeChain,p.freeChain.hand)
 }else{
  const gaze=g.ball.clone().sub(pos(rig.Head))
  orient(rig.Head,Q().setFromEuler(new T.Euler(clamp(-Math.atan2(gaze.y,Math.hypot(gaze.x,gaze.z)),-.55,.81),clamp(Math.atan2(gaze.x,gaze.z),-.92,.92),q[7]*.18,'YXZ')))

  aim(rig.LeftArm,origin.LeftForeArm.clone().normalize(),p.freeChain.a)
  aim(rig.LeftForeArm,origin.LeftHand.clone().normalize(),p.freeChain.b)
 }
 orient(rig.LeftHand,p.freeChain.hand??Q().setFromEuler(new T.Euler(-.38,0,-1.5,'ZXY')))
 // Xbot phalanx curl calibrated against the skinned 8 cm sphere contact.
 const {open=0,grip=0,relax=0}=p
 rig.RightHandThumb1.rotation.z=-.5*open+.20*grip+.13*relax
 rig.LeftHandThumb1.rotation.z=-.13*relax
 for(const finger of ['Index','Middle','Ring','Pinky']){
  const curl=grip*(finger==='Middle'?1.07:finger==='Index' ? .97 : 1)
  for(let i=1;i<=3;i++){
   const loose=[0,.32,.43,.21][i]*relax*(finger==='Index'?.84:finger==='Pinky'?1.1:1)
   rig['LeftHand'+finger+i].rotation.z=[0,-.2,-.33,-.28][i]-loose
   rig['RightHand'+finger+i].rotation.z=
    [0,.17,.37,.39][i]*(1-open)+[0,.06,.12,.1][i]*open+[0,.29,.34,.23][i]*curl+loose
  }
 }
}
const mint='#5af3cd',yellow='#ffda6b',colors=['#ffa5cd','#84baff']
const disk=shadow(0,0,1.4,1.04),shadows=sides.map(()=>shadow(0,0,.27,.5))
function line(points,color,dash=false){
 const props={color,transparent:true,opacity:.83,depthTest:false}
 const obj=new T.Line(new T.BufferGeometry().setFromPoints(points),dash?new T.LineDashedMaterial({...props,dashSize:.025,gapSize:.017}):new T.LineBasicMaterial(props))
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
const rates={cruise:.26,brisk:.80,rapid:1.75}
let compared,ranking,vertical,choices,selected,endTime=duration
function selectPolicy(base){
 let mode=$('#policy').value||'legacy'
 const active=mode!=='legacy'
 $('#finishPanel').hidden=!active||continuous
 $('#summary').hidden=!active
 $('#holdPanel').hidden=active
 $('#heightPanel').hidden=active
 if(!active)return null
 if(continuous){
  const motion=base.plan.mode,rate=rates[motion]
  const adaptive=k=>k==='auto'||k==='alternative'
  if(!rate&&adaptive(mode))mode='roll'
  if(motion==='rapid'&&!adaptive(mode))mode='auto'
  if(motion==='brisk'&&mode==='reference')mode='prototype'
  if(!rate&&mode==='vault')mode='long'
  let current,compare,heading
  if(adaptive(mode)){
   const data=base.adaptive??=adaptiveChoices(model,base.plan.dir,rate)
   if(data.valid.length<2)mode='auto'
   const alt=data.auto===data.shorter?data.longer:data.shorter
   current=mode==='auto'?data.auto:alt
   compare=mode==='auto'?alt:data.auto
   heading=mode==='auto'?'备选':'自动'
   if(compare===current){compare=null;heading='—'}
  }else{
   if(choices?.source!==base)choices=Object.assign(walkingChoices(model,base),{source:base})
   current=choices[mode]
   if(mode==='vault'&&!current.result.plan.vault)mode='long'
   compare=current.result.plan.vault?choices.long:choices.prototype
   heading=current.result.plan.vault?'原大步':'平足'
  }
  for(const o of all('#policy option')){
   o.disabled=adaptive(o.value)?(!rate||o.value==='alternative'&&base.adaptive?.valid.length<2):
    motion==='rapid'||o.value==='reference'&&motion==='brisk'||o.value==='vault'&&!rate
  }
  $('#policy').value=mode
  const stat=(title,fn,n=1)=>'<div class="row"><span>'+title+'</span><span>'+(compare?fn(compare).toFixed(n):'—')+'</span><span>'+fn(current).toFixed(n)+'</span></div>'
  $('#summary').innerHTML='<div class="row"><span>指标</span><span>'+heading+'</span><span>当前</span></div>'+
   (adaptive(mode)?stat('单步 cm',c=>rate*c.result.plan.period*100)+stat('步频 步/分',c=>60/c.result.plan.period,0)+stat('双支撑 ms',c=>1000*c.result.plan.transfer,0):'')+
   stat('脚峰速 m/s',c=>c.swing,2)+stat('侧摆 cm',c=>100*c.sway)+stat('质心起伏 cm',c=>100*c.bounce)+stat('胯起伏 cm',c=>100*c.hip)+
   stat('肘屈角 °',c=>c.bend)+stat('前倾 °',c=>c.lean)+stat('球前距 cm',c=>c.gap*100)+
   stat('出力评分',c=>c.score,2)+stat('支撑正功 J',c=>c.work)+stat('步数',c=>c.result.plan.steps.length,0)
  return current
 }
 const finish=$('#finish').value==='rest'
 if(choices?.original.result.plan!==base.plan||!!choices.original.result.settled!==finish)
  choices=strategies(model,base,finish)
 const current=choices[mode]
 const row=(name,a,b)=>'<div class="row"><span>'+name+'</span><span>'+a+'</span><span>'+b+'</span></div>'
 const values=(label,get,n=1)=>row(label,get(choices.original).toFixed(n),get(current).toFixed(n))
 $('#summary').innerHTML=row('全程','原步序','当前')+
  values('出力评分',c=>c.score,2)+values('支撑正功 J',c=>c.work)+
  (finish?values('回升下限 J',c=>c.restore)+values('合计 J',c=>c.restore+c.work):'')+
  values('平均前倾 °',c=>c.lean)+values('球前距 cm',c=>c.gap*100)+
  values('膝峰值 N·m',c=>c.peak)+values('步数',c=>c.result.plan.steps.length,0)
 return current
}
const heightCache=new WeakMap()
function heightPair(result){
 if(!heightCache.has(result)){
  const base=verticalStats(result),smooth=smoothHeight(model,result)
  const metrics=measure(model,smooth,{settled:result.settled})
  const after=metrics&&verticalStats(smooth)
  heightCache.set(result,{base,smooth,after,metrics})
 }
 return heightCache.get(result)
}
function select(dir){
 const mode=$('#motion').value,key=mode+dir
 if(!cache.has(key)){
  const source=mode==='rapid'?{plan:{dir,mode,steps:[]}}:generate(model,dir,mode==='brisk'?'cruise':mode)
  if(mode==='brisk')source.plan.mode=mode
  cache.set(key,source)
 }
 const base=cache.get(key),hold=$('#hold').value||'base'
 ranking=null
 selected=selectPolicy(base)
 if(!selected&&hold!=='base'){
  if(compared?.base!==base)compared={base,results:compareEndings(model,base)}
  ranking=rank(compared.results,Number(hold))
 }
 const winner=ranking?.[0]
 const chosen=selected?.result??winner?.result??base
 vertical=continuous?{}:heightPair(chosen)
 const active=!selected&&$('#heightMode').value==='smooth'&&!!vertical.after
 if(!vertical.after)$('#heightMode').value='base'
 $('#heightMode').disabled=!vertical.after
 $('#jumpPeak').disabled=!vertical.base
 ;({plan,frames}=active?vertical.smooth:chosen)
 const m=selected?.metrics??(active?vertical.metrics:(winner?.metrics??measure(model,base)))
 const dz=Math.round(100*((plan.steps.at(-1)?.to.z??0)-(base.plan.steps.at(-1)?.to.z??0)))
 $('#effort').textContent=!m?'未通过接触或支撑检查':ranking&&!winner?'没有可保持的候选，显示原步序':
  '运动 '+m.total.toFixed(3)+' · 静止每秒 '+(Number.isFinite(m.terminal)?m.terminal.toFixed(3):'不可行')+(winner?' · 合计 '+(m.total+(Number(hold)?Number(hold)*m.terminal:0)).toFixed(3)+'。末步相对原方案 '+(dz>0?'+':'')+dz+' cm':'。选择时长比较末步方案')
 endTime=frames.at(-1).t
 $('#seek').max=frames.length-1
 $('#next').disabled=!plan.steps.length
 shown=null
 all('[data-dir]').forEach(b=>b.classList.toggle('active',+b.dataset.dir===dir))
 $('#marks').innerHTML=plan.steps.map(s=>'<i style="background:'+colors[s.side]+';left:'+100*s.lift/endTime+'%;width:'+100*(s.land-s.lift)/endTime+'%"></i>').join('')
 future.geometry.setFromPoints(Array.from({length:61},(_,i)=>path(i*duration/60,dir,plan.mode)));future.computeLineDistances()
 time=last=0;play(true)
}
function play(run){playing=run;$('#play').textContent=run?'暂停':'播放'}
function seek(t){time=clamp(t,0,endTime);play(false)}
function init(){
 model=makeModel(origin)
 const review=globalThis.location?.hash==='#review'
 const demo=globalThis.location?.hash
 if(continuous){
  if($('#live'))$('#live').onclick=()=>{location.hash='live';location.reload()}
  $('#policy').value='auto'
  $('#motion').value='rapid'
 }
 else if(demo==='#follow'||demo==='#rest')$('#policy').value='balanced'
 if(demo==='#rest')$('#finish').value='rest'
 if(review)$('#hold').value='1'
 select(review?-1:0)
 if(review)seek(5.8)
 if(demo==='#follow')seek(3.4)
 if(demo==='#rest')seek(7.7)
 if(!continuous&&globalThis.location?.hash==='#height'){
  seek(vertical.base.peak/FPS)
  $('#heightPanel').scrollIntoView({block:'nearest'})
 }
 $('#motion').onchange=()=>{
  if(continuous&&rates[$('#motion').value])$('#policy').value='auto'
  select(plan.dir)
 }
 $('#jumpPeak').onclick=()=>seek(vertical.base.peak/FPS)
 $('#finish').onchange=$('#policy').onchange=$('#heightMode').onchange=$('#hold').onchange=()=>{
  const t=time,run=playing
  select(plan.dir);time=Math.min(t,endTime);play(run&&time<endTime)
 }
 all('[data-dir]').forEach(b=>b.onclick=()=>select(+b.dataset.dir))
 $('#play').onclick=()=>{if(time>=endTime)time=0;play(!playing)}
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
  if(f.patches){
   const patch=f.patches[j]
   if(patch){
    path2([...patch,patch[0]],colors[j],1.5)
    c.globalAlpha=.18+.65*load;c.fillStyle=colors[j];c.fill();c.globalAlpha=1
   }
  }else{
  c.globalAlpha=.18+.65*load;c.fillStyle=colors[j];c.fillRect(X(p.x+.055),Y(p.z+.164),.11*k,.228*k)
  c.globalAlpha=1;path2(rect(p),colors[j])
  }
  c.fillStyle=colors[j];c.textAlign='center';c.fillText(j?'左':'右',X(p.x),Y(p.z-.064)+13)
 }
 c.textAlign='left'
 if(s&&f.t<s.land){c.setLineDash([4,3]);path2(rect(s.to),'white',1.5);c.setLineDash([])}
 const history=frames.slice(max0(i-38),i+1)
 path2(history.map(v=>v.actualPressure??v.check),yellow+'88',1.5);path2(history.map(v=>v.pose.com),mint+'99',1.5)
 path2([f.c,(f.actualPressure??f.check)],'#d1dcdf')
 c.fillStyle=mint;c.beginPath();c.arc(X(f.c.x),Y(f.c.z),5,0,Math.PI*2);c.fill()
 c.save();c.translate(X((f.actualPressure??f.check).x),Y((f.actualPressure??f.check).z));c.rotate(.7854);c.fillStyle=yellow;c.fillRect(-4,-4,8,8);c.restore()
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
function drawHeight(i){
 const {w,h,c}=draw('#verticalChart')
 const {base,after}=vertical
 if(!base){$('#verticalReadout').textContent='变高支撑越界';return}
 const scale=(h/2-2)/Math.max(.1,...base.accel.map(Math.abs),...(after?.accel??[]).map(Math.abs))
 c.fillStyle='#384550';c.fillRect(0,h/2,w,1)
 for(const [stats,color] of [[base,'#9aa8b7'],[after,mint]]){
  if(!stats)continue
  c.beginPath();c.strokeStyle=color
  stats.accel.forEach((a,j)=>c.lineTo(w*j/(frames.length-1),h/2-a*scale))
  c.stroke()
 }
 c.fillStyle='white';c.fillRect(i*w/(frames.length-1),0,1.5,h)
 const selected=$('#heightMode').value==='smooth'?after:base
 $('#verticalReadout').textContent=after?'当前 '+selected.accel[i].toFixed(2)+' m/s²':'平滑方案未通过复核'
}
function ui(f,i,s){
 if(!selected)drawHeight(i)
 $('#seek').value=i;$('#stamp').textContent=f.t.toFixed(2)+' / '+endTime.toFixed(2)+' s'
 const rolling=f.angles?.findIndex((a,j)=>f.patches[j]&&Math.abs(a)>.01)
 $('#phase').textContent=rolling>=0?(rolling?'左':'右')+(f.angles[rolling]>0?'前掌':'脚跟')+'接触':f.phase
 if(plan.vault&&f.t>=plan.steps[0].lift&&f.t<plan.steps.at(-1).land){
  const both=f.patches.every(Boolean)
  const dz=f.pose.com.z-f.actualPressure.z
  $('#phase').textContent=both?'前脚接重':Math.abs(dz)<.025?'越过支点':dz<0?'支撑上升':rolling>=0?'后脚提踵':'向前下落'
 }
 const r=Math.round(f.r*100)
 $('#l').textContent=100-r+'%';$('#r').textContent=r+'%';$('#left').style.width=100-f.r*100+'%'
 $('#contact').textContent=(f.err[0]<.002?'右腕到位':'偏差 '+Math.round(f.err[0]*1000)+' mm')+' · 前倾 '+Math.round(f.x[0]*57.296)+'°'+(f.angles?' · 前掌弯曲 '+Math.round(Math.abs(toeBend(Math.max(...f.angles)))*57.296)+'°':'')
 if(!s&&shown!==s){
  shown=s
  $('#step').textContent='双脚固定'
  $('#count').textContent='0 步'
  $('#detail').textContent='目标在可达范围内，保持原地支撑。'
  $('#rankTitle').textContent='无需迈步'
  $('#rank').replaceChildren()
 }else if(shown!==s){
  shown=s
  $('#step').textContent=label(s)+(s.to.z<s.from.z?'向后 ':'向前 ')+Math.round(Math.abs(s.to.z-s.from.z)*100)+' cm'
  $('#count').textContent='第 '+(plan.steps.indexOf(s)+1)+' / '+plan.steps.length+' 步'
  const dx=s.to.x-s.from.x
  $('#detail').innerHTML='离地 '+s.lift.toFixed(2)+' s　落地 '+s.land.toFixed(2)+' s<br>横移'+(Math.abs(dx)<.005?' 0':dx>0?' 向左 '+Math.round(dx*100):' 向右 '+Math.round(-dx*100))+' cm　抬脚 '+Math.round(s.height*100)+' cm'
  if(continuous){
   const prev=plan.steps.slice(0,plan.steps.indexOf(s)).reverse().find(v=>v.side!==s.side)
   const span=Math.abs(s.to.z-(prev?.to??plan.start[1-s.side]).z)
   const travel=Math.abs(s.to.z-s.from.z)
   $('#step').textContent=label(s)+(s.to.z<s.from.z?'后退':'前进')+' · 单步 '+Math.round(span*100)+' cm'
   $('#detail').innerHTML+=' <br>同脚移动 '+Math.round(travel*100)+' cm · '+(travel/footLength).toFixed(1)+' 脚长'
  }
  if(selected){
   $('#rankTitle').textContent='当前方案 · 平均肘屈角 '+selected.bend.toFixed(1)+'°'
   $('#rank').innerHTML='<div>手臂<b>'+selected.metrics.sums[0].toFixed(2)+'</b></div><div>躯干<b>'+selected.metrics.sums[1].toFixed(2)+'</b></div><div>膝部<b>'+selected.knee.toFixed(2)+'</b></div>'
  }else{
  const final=ranking?.length&&s===plan.steps.at(-1)
  $('#rankTitle').textContent=final?'末步候选 · 平滑前评分':'决策时的候选代价'
  $('#rank').innerHTML=final?ranking.slice(0,3).map(({result,cost},i)=>{
   const step=result.plan.steps.at(-1)
   return '<div class="'+(i?'':'won')+'">'+Math.round((step.to.z-step.from.z)*100)+' cm · '+Math.round(step.load*100)+'%<b>'+cost.toFixed(3)+'</b></div>'
  }).join(''):[0,2,1].map(j=>'<div class="'+(j===s.side+1?'won':'')+'">'+['原地','右步','左步'][j]+'<b>'+s.scores[j].toFixed(3)+'</b></div>').join('')
  }
 }
 overhead(f,i,s);plot(i)
}
function frame(ms){
 if(playing&&last)time+=Math.min(.08,(ms-last)*.001)*speed
 if(time>=endTime){time=endTime;play(false)}
 last=ms
 const i=Math.round(time*FPS),f=frames[i]
 const s=plan.steps.find(v=>v.land+(plan.support?0:.32)>f.t)||plan.steps.at(-1)
 apply(f.pose)
 const focus=V(f.ball.x+.22,.94,f.ball.z-.32)
 cam.position.add(focus.clone().sub(orbit.target));orbit.target.copy(focus);orbit.update()
 ball.position.copy(f.ball);glow.position.copy(f.ball);halo.position.copy(f.ball);halo.quaternion.copy(cam.quaternion)
 spot.position.set(f.ball.x,.008,f.ball.z)
 drop.geometry.setFromPoints([f.ball,spot.position]);drop.computeLineDistances();drop.frustumCulled=false
 disk.position.set(f.c.x,.006,f.c.z)
 f.feet.forEach((p,j)=>{
  shadows[j].position.set(p.x,.007,p.z+.05);shadows[j].material.opacity=1-7*(p.y-ANKLE)
  const q=f.reaction?.[j]
  pads[j].scale.setScalar(f.reaction ? .13 : 1)
  pads[j].position.set(q?.x??p.x,.009,q?.z??(p.z+.05));pads[j].material.opacity=.72*(j?1-f.r:f.r)
 })
 mass.position.copy(f.pose.com);projection.position.copy(f.c);projection.position.y=.018
 pressure.position.copy((f.actualPressure??f.check));pressure.position.y=.024
 plumb.geometry.setFromPoints([mass.position,projection.position]);plumb.computeLineDistances()
 gap.geometry.setFromPoints([projection.position,pressure.position])
 if(s)landing.geometry.setFromPoints(rect(s.to))
 landing.visible=show&&!!s&&f.t<s.land
 traces.forEach((o,j)=>o.geometry.setFromPoints(Array.from({length:39},(_,k)=>{
  const a=frames[max0(i-k)];return (j?(a.actualPressure??a.check):a.c).clone().setY(.012)
 })))
 for(const o of [mass,projection,pressure,plumb,gap,...traces,...pads,drop,spot,halo,future])o.visible=show
 ui(f,i,s);renderer.render(scene,cam)
}



