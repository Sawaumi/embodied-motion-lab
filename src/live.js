import {footFrame,toeBend} from './contact.js'
import {graspTrace} from './grasp-trace.js'
import {turnPanel} from './turn-ui.js'
import {routePanel} from './route-ui.js'
import {Route} from './route.js'
import {mountMomentum} from './momentum-ui.js'
import {Whole} from './whole.js'
import {Embodied} from './embodied.js'
import {Pursuit} from './controller.js'
import {Chase} from './chase.js'

export function mountChase(env){
 const {v6,v7,v8,v9,v10}=env
 const {pursuit,T,scene,model,rig,ground,grid,body,cam,orbit,renderer,canvas,ball,glow,halo,spot,drop,apply,placeAnkle,disk,shadows,pads,landing,mass,projection,pressure,plumb,gap,traces,future}=env
 const V=(...a)=>new T.Vector3(...a),$=s=>document.querySelector(s)
 halo.material.depthTest=false;halo.renderOrder=9
 if(location.hash==='#v5'){mountMomentum(pursuit);return}
 const root=new T.Group()
 scene.add(root);root.add(model)
 const bones=$('#bones')
 $('main').classList.add('live')
 $('header').innerHTML=`<div><small>MOTION LAB　/　LIVE</small><h1>自由追球</h1><span id="phase"></span></div>
 <div class="actions"><button id="momentum">V5 停步实验</button><button id="back">步态实验</button><button id="view">换视角</button><button id="show" class="active">支撑</button></div>`
 $('.actions').append(bones)
 $('#tools').innerHTML=`<div class="metrics">
 <span><span id="metricLabel">手球间距</span><b id="miss"></b></span><span>身体速度<b id="pace"></b></span>
 <span>前后步长<b id="stride"></b></span><span>双支撑<b id="double"></b></span><span>左 / 右屈膝<b id="knees"></b></span><span>左 / 右计划承重<b id="loads"></b></span></div>
 <div class="bar"><div id="left"></div></div>
 <div class="controls"><button id="pause">暂停</button><button id="home">重置</button><button id="brisk">侧面快走</button><button id="rate">1×</button>
 <label id="altControl">球高<input id="alt" type="range" min=".78" max="1.91" value="1.26" step=".01"><output id="height"></output></label></div>
 <div id="tip">拖橙球自由移动，靠边持续牵引 · 点地面指定目标 · 拖空白转视角 · WASD 移球，Shift 加速</div>`
 $('#momentum').onclick=()=>{location.hash='v5';location.reload()}
 if(!pursuit)$('#back').onclick=()=>{location.hash='';location.reload()}
 const ratio=pursuit?Number(new URLSearchParams(location.search).get('braking')??.25):.25
 const braking=Number.isFinite(ratio)&&ratio>=0&&ratio<=1?ratio:.25
 let runSpeed=1.75,pullOffset=0,demo=null,event=null,redirectAt
 if(pursuit){
  document.title='追球与制动 · 动作实验室 05'
  $('main').classList.add('pursuit')
  $('header small').textContent='MOTION LAB　/　05'
  $('header h1').textContent='追球与制动'
  $('#momentum').textContent='出力与停步'
  $('header h1').insertAdjacentHTML('afterend','<div id="trialResult" hidden></div>')
  if(v6){
   document.title='预测与平衡 · 动作实验室 06'
   $('header small').textContent='MOTION LAB　/　06'
   $('header h1').textContent='预测与平衡'
   $('#momentum').textContent='V5 对照'
   $('#momentum').onclick=()=>location.href='v5.html#live'
   $('#back').textContent='轻推'
   $('#back').insertAdjacentHTML('afterend','<button id="pushHard">重推</button>')
   const push=speed=>{
    if(!v7&&(c.active||c.speed>.02))return
    c.stopTrial=null
    c.motion.addScaledVector(V(Math.sin(c.heading),0,Math.cos(c.heading)),speed)
    if(paused)toggle()
   }
   $('#back').onclick=()=>push(.15)
   $('#pushHard').onclick=()=>push(.85)
   $('header h1').insertAdjacentHTML('afterend','<div id="balanceReadout"></div>')
   if(v7){
    document.title='出力与转身 · 动作实验室 07'
    $('header small').textContent='MOTION LAB　/　07'
    $('header h1').textContent='出力与转身'
    $('#momentum').textContent='V6 对照'
    $('#momentum').onclick=()=>location.href='v6.html#live'
    $('main').classList.add('whole')
    $('#balanceReadout').title='持续 325 W · 峰值 690 W · 储备 750 J（模型参数）'
   }
  }else $('#back').remove()
  $('#tools .metrics').innerHTML=`
   <span><span id="metricLabel">手球间距</span><b id="miss"></b></span><span>身体速度<b id="pace"></b></span>
   <span>单步 / 步频<b id="stride"></b></span><span><span id="workLabel">摆腿估算正功 / 负功</span><b id="energy"></b></span>
   <span>左 / 右屈膝<b id="knees"></b></span>`
  $('#tip').innerHTML=`<div class="trial"><label><span id="speedLabel">球速</span><input type="range" id="runSpeed" min=".25" max="2" value="1.75" step=".05"><output id="requested">1.75 m/s</output></label><button id="pull">拉远 0.8 m</button><span id="moveHint">拖球或 WASD 自由移动 · Shift 加速</span></div>`
  $('#runSpeed').oninput=e=>{
   runSpeed=+e.target.value
   if(c.grasp&&!v9)c.grasp.pace=runSpeed
   if(v10)panel.pace(c,runSpeed)
   else if(c.gaits)pace()
   $('#requested').textContent=runSpeed.toFixed(2)+' m/s'
  }
  $('#pull').onclick=()=>{
   if(v9){direct(panel.distance);return}
   c.stopTrial=null
   if(c.grasp){
    placeAhead(4.5)
    if(paused)toggle()
    return
   }
   if(task==='walk'){
    auto(false)
    c.ball.copy(c.center).setY(1.26).addScaledVector(V(Math.sin(c.heading),0,Math.cos(c.heading)),3)
    return
   }
   if(brisk)pullOffset+=.8
   c.ball.x+=.8*Math.sin(brisk?0:c.heading)
   c.ball.z+=.8*Math.cos(brisk?0:c.heading)
  }
 }
 let task=v10?'walk':v8?'grasp':'touch',comfort=1,objectHeight=1.26
 if(v7){
  $('#tip').insertAdjacentHTML('beforebegin','<div class="tasks"><button id="walkTask">自由步行</button><button id="touchTask" class="active">接近触球</button><span id="taskHint"></span></div>')
  $('#altControl').insertAdjacentHTML('afterend','<label id="comfortControl">上身稳定<input id="comfort" type="range" min=".25" max="2" step=".05" value="1"><output id="comfortValue">1.00×</output></label>')
  $('#comfort').oninput=e=>{
   comfort=+e.target.value
   c.comfort=comfort
   $('#comfortValue').textContent=comfort.toFixed(2)+'×'
  }
  $('#walkTask').onclick=()=>selectTask('walk')
  $('#touchTask').onclick=()=>selectTask('touch')
  $('header h1').textContent='步行与触球'
  document.title='步行与触球 · 动作实验室 07'
 }
 if(v8){
  document.title='走近与抓取 · 动作实验室 08'
  $('header small').textContent='MOTION LAB　/　08'
  $('header h1').textContent='走近与抓取'
  $('#momentum').textContent='V7 对照'
  $('#momentum').onclick=()=>location.href='v7.html'
  $('#touchTask').classList.toggle('active',false)
  $('#touchTask').insertAdjacentHTML('afterend','<button id="graspTask" class="active">抓到身旁</button>')
  $('#graspTask').onclick=()=>selectTask('grasp')
  $('header h1').insertAdjacentHTML('afterend','<div id="graspResult"></div>')
 }
 const trace=v8&&!v9?graspTrace($('header'),$):null
 const panel=v10?turnPanel($,env,reset,()=>{if(paused)toggle()}):v9?routePanel($,speed=>{
  runSpeed=speed
  $('#runSpeed').value=speed
  $('#requested').textContent=speed.toFixed(2)+' m/s'
  pace()
 },example):null
 function pace(){
  demo=event=null
  auto(true)
  c.walkAt(runSpeed)
  if(paused)toggle()
 }
 function selectTask(kind){
  if(task===kind)return
  const keepTarget=v9&&task!=='walk'&&kind!=='walk'&&!c.grasp?.held
  task=kind
  if(v9){
   if(keepTarget){
    // Changing the intent for an unheld object does not move that object.
    aim(c.ball)
    panel.task(c)
    if(paused)toggle()
   }else direct(panel.distance)
   return
  }
  if(v8)$('#graspTask').classList.toggle('active',kind==='grasp')
  $('#walkTask').classList.toggle('active',kind==='walk')
  $('#touchTask').classList.toggle('active',kind==='touch')
  reset()
 }
 let edgeX=0,edgeY=0,brisk=false,rate=1
 function auto(on){
  brisk=on
  if(!on&&c)c.paceCommand=null
  $('#brisk').textContent=task==='grasp'?'近处抓取':task==='walk'?(on?'停步':'连续步行'):on?'停球':pursuit?'侧面追球':'侧面快走'
  if(v9&&task==='walk'&&!on)$('#brisk').textContent='连续前进'
  $('#brisk').classList.toggle('active',on)
 }
 let prev,acc=0,advance=0,c,view=v8?2:0,paused=false,show=true,drag=null,tap=null
 const keys=new Set(),up=V(0,1,0)
 const ray=new T.Raycaster(),plane=new T.Plane(),offset=V()
 const focus=V(),views=[V(-3.6,3.55,4.4),V(-4.75,1.3,0),V(0,6,.02),V(0,2.3,5)]
 if(v6)views.splice(1,0,V(4.75,1.3,.45))
 if(v10){
  views.unshift(V(4.14,1.65,1.65))
  view=0
 }
 function setView(){
  orbit.target.copy(focus)
  cam.position.copy(focus).add(views[view])
  fitGoal(c.center,c.ball)
  orbit.update()
 }
 // Frame both ends of the approach, keeping user orbit and dolly intact.
 function fitGoal(center,object,dt){
  if(!v8)return
  if(c.gaits){
   panel.frame(cam,canvas)
   return
  }
  const width=2*Math.tan(cam.fov*Math.PI/360)*cam.aspect*4.75
  const span=object.clone().sub(center).setY(0).length()
  const zoom=c.grasp?Math.min(.88,width/(span*1.27+1.28)):1
  cam.zoom+=(zoom-cam.zoom)*(dt==null?1:1-Math.exp(-dt*6))
  cam.updateProjectionMatrix()
 }
 function toggle(){
  paused=!paused
  $('#pause').textContent=paused?'继续':'暂停'
 }
 function placeAhead(distance){
  const f=V(Math.sin(c.heading),0,Math.cos(c.heading))
  aim(c.center.clone().addScaledVector(f,distance).add(V(-.23*f.z,0,.23*f.x)))
  c.ball.y=objectHeight
 }
 // Examples supply only initial conditions and external events. Ordinary
 // task and goal changes keep the current body, momentum and commitment.
 function targetAhead(distance){
  const f=V(Math.sin(c.heading),0,Math.cos(c.heading))
  const point=c.center.clone().addScaledVector(f,distance)
  if(task!=='walk')point.add(V(-.23*f.z,objectHeight,.23*f.x))
  return point
 }
 function direct(distance){
  event=demo=null
  auto(false)
  if(task==='walk')c.navigate(targetAhead(distance))
  else c.approach(targetAhead(distance),task)
  panel.task(c)
  if(paused)toggle()
 }
 function example(id){
  demo=id
  task=id==='sprintStop'?'walk':'grasp'
  if(task==='grasp'){
   panel.setDistance(id==='nearGrab'?.5:id==='quickGrab'?4.5:18)
   objectHeight=1.26
  }else runSpeed=6.5
  reset()
 }
 function reset(){
  auto(false)
  prev=null;acc=0;advance=0;pullOffset=0
  c=v9?new Route(body,{braking,comfort,task,urgency:panel.urgency}):
   v7?new Whole(body,{braking,task,comfort,pace:runSpeed}):v6?new Embodied(body,{braking}):pursuit?new Pursuit(body,{braking}):new Chase(body)
  if(v9){
   event=demo
   redirectAt=c.center.z+panel.distance*.40
   panel.reset(c,cam,runSpeed)
   if(v10)panel.start(c)
   else if(event==='sprintStop'){
    auto(true);c.walkAt(runSpeed)
   }else if(task==='walk')c.navigate(targetAhead(panel.distance))
   else c.approach(targetAhead(panel.distance),task)
  }else if(v7){
   const walk=task==='walk'
   if(walk){c.ball.copy(c.center).setY(1.26);c.last.copy(c.ball)}
   $('#altControl').hidden=walk
   $('#comfortControl').hidden=!walk
   $('#moveHint').textContent=walk?'WASD 移动终点 · Shift 加速':'拖球或 WASD 移球 · Shift 加速'
   $('#speedLabel').textContent=walk?'步速':'球速'
   $('#pull').textContent=walk?'前进 3 m':'拉远 0.8 m'
   $('#taskHint').textContent=walk?'点地面指定终点 · 双臂自然摆动':'点地面或拖球 · 触及后自动松手'
   $('#metricLabel').textContent=walk?'距终点':'手球间距'
   if(v8){
    $('#graspResult').hidden=!c.grasp
    $('#runSpeed').min=c.grasp ? .45 : .25
    if(c.grasp){
     runSpeed=Math.max(.45,runSpeed)
     $('#runSpeed').value=runSpeed
     $('#requested').textContent=runSpeed.toFixed(2)+' m/s'
     placeAhead(4.5)
     $('#speedLabel').textContent='期望步速'
     $('#pull').textContent='前方 4.5 m'
     $('#taskHint').textContent='点地面换目标 · 拖球可打断接近'
     $('#moveHint').textContent='WASD 移球 · Shift 加速'
     $('#metricLabel').textContent='抓取间距'
    }
   }
  }
  c.update(1/120)
  keys.clear()
  focus.set(0,.65,.25)
  if(c.gaits)focus.set(0,.95,.18)
  else if(c.grasp)focus.lerp(c.ball,.5).setY(.59)
  setView()
  $('#alt').value=v9||c.grasp?objectHeight:c.ball.y
  if(paused)toggle()
 }
 orbit.maxPolarAngle=1.46
 orbit.maxDistance=14
 reset()
 $('#home').onclick=reset
 $('#brisk').onclick=()=>{
  if(v10){panel.command(c,'forward');return}
  if(v9)demo=event=null
  if(c.grasp&&!v9){
   placeAhead(.47)
   if(paused)toggle()
   return
  }
  if(brisk){
   auto(false)
   if(pursuit)c.beginStop()
   if(c.gaits&&paused)toggle()
   return
  }
  if(c.gaits){pace();return}
  view=1;reset();auto(true)
 }
 $('#rate').onclick=e=>{
  rate=rate===1?.5:rate===.5?.25:1
  e.target.textContent=rate+'×'
 }
 $('#pause').onclick=toggle
 if(v9){
  $('#nextFrame').onclick=()=>{
   if(!paused)toggle()
   tick(1/120);tick(1/120)
   // Advance the camera by the same simulation time as the rig.
   advance+=1/60
  }
 }
 $('#view').onclick=()=>{view=(view+1)%views.length;setView()}
 $('#show').onclick=e=>{show=!show;e.target.classList.toggle('active',show)}
 $('#alt').oninput=e=>{
  if(v9){
   objectHeight=+e.target.value
   if(c.grasp?.held||c.touched)direct(panel.distance)
   else aim(c.ball)
   return
  }
  if(c.grasp){
   objectHeight=+e.target.value
   if(c.grasp.held)placeAhead(4.5)
  }
  c.ball.y=+e.target.value
 }
 function cast(e){
  const r=canvas.getBoundingClientRect()
  ray.setFromCamera(new T.Vector2(2*(e.clientX-r.left)/r.width-1,1-2*(e.clientY-r.top)/r.height),cam)
 }
 function aim(p){
  if(v9){
   event=demo=null
   auto(false)
   const offset=p.clone().sub(c.center).setY(0).clampLength(0,60)
   const point=offset.add(c.center)
   if(v10)panel.visit(c,point)
   else if(task==='walk')c.navigate(point)
   else c.approach(point.setY(objectHeight),task)
   return
  }
  if(c.grasp?.held){
   c.grasp.release()
   c.ball.y=objectHeight
  }
  if(pursuit)c.stopTrial=null
  if(brisk)auto(false)
  const delta=p.clone().sub(c.center).setY(0).clampLength(0,c.gaits?60:c.grasp?8:4.5)
  c.ball.x=c.center.x+delta.x;c.ball.z=c.center.z+delta.z
 }
 canvas.addEventListener('pointerdown',e=>{
  if(e.button!==0||drag!==null)return
  cast(e)
  if(task==='walk'||ray.ray.distanceToPoint(c.ball)>.16){
   tap={id:e.pointerId,x:e.clientX,y:e.clientY}
   return
  }
  tap=null;drag=e.pointerId;orbit.enabled=false
  canvas.setPointerCapture(drag)
  plane.set(up,-c.ball.y)
  const hit=ray.ray.intersectPlane(plane,V())
  offset.copy(hit?c.ball.clone().sub(hit):V())
  e.stopImmediatePropagation()
 },true)
 canvas.addEventListener('pointermove',e=>{
  cast(e)
  canvas.style.cursor=drag!==null?'grabbing':ray.ray.distanceToPoint(c.ball)<.16?'grab':'default'
  if(tap&&Math.hypot(e.clientX-tap.x,e.clientY-tap.y)>5)tap=null
  if(drag!==e.pointerId)return
  const rect=canvas.getBoundingClientRect()
  const edge=v=>Math.sign(v)*Math.max(0,(Math.abs(v)-.78)/.22)
  edgeX=edge(2*(e.clientX-rect.left)/rect.width-1)
  edgeY=edge(1-2*(e.clientY-rect.top)/rect.height)
  const hit=ray.ray.intersectPlane(plane,V())
  if(hit)aim(hit.add(offset))
 })
 function release(e){
  if(tap?.id===e.pointerId&&e.type==='pointerup'){
   cast(e)
   const hit=ray.ray.intersectPlane(new T.Plane(up,0),V())
   if(hit)aim(hit)
  }
  tap=null
  if(drag===e.pointerId){drag=null;edgeX=edgeY=0;orbit.enabled=true}
 }
 for(const name of ['pointerup','pointercancel','lostpointercapture'])canvas.addEventListener(name,release,true)
 addEventListener('keydown',e=>{
  if(e.ctrlKey||e.metaKey||e.altKey)return
  if(e.code==='Space'&&e.target.tagName!=='BUTTON'){
   e.preventDefault();if(!e.repeat)toggle()
  }
  keys.add(e.code)
 })
 addEventListener('keyup',e=>keys.delete(e.code))
 addEventListener('blur',()=>{keys.clear();tap=null;drag=null;edgeX=edgeY=0;orbit.enabled=true})
 function tick(dt){
  const dx=Number(keys.has('KeyD'))-Number(keys.has('KeyA')),dz=Number(keys.has('KeyW'))-Number(keys.has('KeyS'))
  if(drag!==null&&(edgeX||edgeY)){
   const ahead=cam.getWorldDirection(V()).setY(0).normalize()
   const scroll=ahead.clone().cross(up).multiplyScalar(edgeX).addScaledVector(ahead,edgeY).clampLength(0,1).multiplyScalar(dt*1.7)
   const old=c.ball.clone()
   aim(c.ball.clone().add(scroll))
   const delta=c.ball.clone().sub(old)
   focus.add(delta);cam.position.add(delta);orbit.target.add(delta)
  }
  if(dx||dz){
   const ahead=cam.getWorldDirection(V()).setY(0).normalize()
   const v=ahead.clone().cross(up).multiplyScalar(dx).addScaledVector(ahead,dz).normalize()
   const point=v9&&task==='walk'?c.goal:c.ball
   aim(point.clone().addScaledVector(v,dt*(keys.has('ShiftLeft')||keys.has('ShiftRight')?1.75:.8)))
  }
  if(event==='sprintStop'&&c.speed>=runSpeed*.995){
   event=null
   auto(false)
   c.beginStop()
  }
  if(event==='turnGrab'&&c.center.z>=redirectAt){
   event=null
   c.approach(targetAhead(-9))
  }
  if(v10)panel.tick(c)
  else if(brisk&&task==='walk')c.walkAt(runSpeed)
  else if(brisk)c.ball.z+=dt*runSpeed
  prev={pose:c.pose,center:c.center.clone(),heading:c.heading,ball:c.last.clone(),feet:c.gaits?c.feet.map(p=>p.clone()):c.feet,load:c.load,normal:c.normal,share:c.r}
  if(c.grasp)c.grasp.dragging=drag!==null
  c.update(dt)
  if(c.gaits)panel.record(c)
 }
 let last=0
 // Cache local bone transforms per solver tick. Never feed a rendered
 // intermediate pose back into the physical state or the IK solver.
 const bonesList=Object.values(rig),samples=new Map()
 function sample(pose){
  if(!samples.has(pose)){
   apply(pose)
   samples.set(pose,bonesList.map(b=>b.quaternion.clone()))
   if(samples.size>2)samples.delete(samples.keys().next().value)
  }
  return samples.get(pose)
 }
 const display=V(),target=V(),tracking=V()
 const path=(o,a,b)=>{o.geometry.setFromPoints([a,b]);o.frustumCulled=false}
 const y=V(0,.02,0)
 for(const o of [future,...traces])o.visible=false
 renderer.setAnimationLoop(ms=>{
  const dt=last?Math.min(.1,(ms-last)/1000):0
  last=ms
  if(!paused){
   acc+=dt*rate
   while(acc>=1/120){tick(1/120);acc-=1/120}
  }
  const alpha=prev?Math.min(1,acc*120):1
  const before=prev??c
  display.lerpVectors(before.center,c.center,alpha)
  const relocated=v9&&!c.grasp?.held&&before.ball.distanceToSquared(c.ball)>.08**2
  ball.position.lerpVectors(before.ball,c.ball,relocated||drag!==null||paused&&!brisk?1:alpha)
  if(drag===null&&!tap&&(!paused||advance)){
   // The repeatable sagittal experiment tracks only the prescribed
   // world-space target. Pelvic oscillation stays visible in the body.
   if(c.gaits){
    target.copy(display).setY(.95).addScaledVector(c.motion,.16)
    focus.lerp(target,1-Math.exp(-(advance||dt*rate)*10))
   }else if(brisk&&task==='walk'){
    target.copy(display).setY(.67).addScaledVector(c.velocity,.12)
    focus.lerp(target,1-Math.exp(-dt*rate*8))
   }else if(brisk&&pursuit){
    // Filter the ball offset after a pull without copying the pelvis'
    // oscillations into the sagittal camera.
    target.copy(ball.position);target.x+=.18;target.z-=.22
    pullOffset*=Math.exp(-dt*rate*5)
    target.z-=pullOffset+.18
    focus.copy(target.setY(.67))
   }else if(brisk){
    target.copy(ball.position);target.x+=.18;target.z-=.22
    focus.copy(target.setY(.67))
   }else{
    target.copy(display).lerp(ball.position,c.grasp ? .5 : .36).setY(c.grasp ? .59 : .67)
    focus.lerp(target,1-Math.exp(-dt*rate*6))
   }
   cam.position.add(focus.clone().sub(orbit.target));orbit.target.copy(focus)
  }
  if((!paused||advance||c.gaits)&&drag===null)fitGoal(display,ball.position,advance||dt*rate)
  advance=0
  orbit.update()
  // Solve orientations in the body frame before applying world heading.
  root.position.setScalar(0);root.rotation.y=0
  const a=sample(before.pose),b=sample(c.pose)
  bonesList.forEach((bone,i)=>bone.quaternion.slerpQuaternions(a[i],b[i],alpha))
  rig.Hips.position.fromArray(before.pose.q).lerp(tracking.fromArray(c.pose.q),alpha).multiplyScalar(100)
  const heading=before.heading+(c.heading-before.heading)*alpha
  if(c.gaits){
   const mix=(a,b)=>a+(b-a)*alpha
   for(let j=0;j<2;j++){
    const a=before.pose,b=c.pose
    const pitch=mix(a.angles[j],b.angles[j])
    const bend=mix(a.toes?.[j]??toeBend(a.angles[j]),b.toes?.[j]??toeBend(b.angles[j]))
    const yaw=mix(a.footYaw[j],b.footYaw[j])
    const shape=footFrame(j,pitch,bend)
    const ankle=V().lerpVectors(before.feet[j],c.feet[j],alpha).sub(display).applyAxisAngle(up,-heading)
    ankle.add(V(Math.sin(yaw)*shape.dz,shape.h,Math.cos(yaw)*shape.dz))
    placeAnkle(j,body.lengths[j+1],ankle,yaw,pitch,bend,mix(a.q[11+j],b.q[11+j]))
   }
  }
  root.position.copy(display);root.rotation.y=heading
  // Preserve the contact on interpolated display frames, including pause.
  if(c.grasp?.held&&before.pose.offset){
   ball.position.copy(c.pose.offset).applyQuaternion(rig.RightHand.getWorldQuaternion(new T.Quaternion()))
    .add(rig.RightHand.getWorldPosition(V()))
  }
  // Keep an effectively infinite reference floor for long pursuit runs.
  for(const axis of ['x','z'])ground.position[axis]=grid.position[axis]=Math.round(display[axis]/10)*10
  trace?.(c,show,cam,canvas)
  if(v7){
   for(const obj of [ball,halo,glow,drop])obj.visible=task!=='walk'||!!c.grasp?.held
   if(c.grasp?.held)halo.visible=drop.visible=false
   spot.visible=v10?c.paceCommand==null&&!c.stop&&c.goal.distanceTo(c.center)>.12:v9?(task==='walk'?!brisk&&!c.stop:!c.grasp?.held):task==='touch'||!brisk
   $('#pull').disabled=!v9&&task==='walk'&&brisk
  }
  glow.position.copy(ball.position);halo.position.copy(ball.position);halo.quaternion.copy(cam.quaternion)
  spot.position.copy(v9&&task==='walk'?c.goal:ball.position).setY(.008)
  path(drop,ball.position,spot.position);drop.computeLineDistances()
  disk.position.copy(display).setY(.006)
  for(let j=0;j<2;j++){
   const p=tracking.lerpVectors(before.feet[j],c.feet[j],alpha),r=j?1-c.r:c.r
   shadows[j].position.copy(p).setY(.007);shadows[j].material.opacity=Math.max(.12,1-8*p.y)
   pads[j].position.copy(p).add(V(.05*Math.sin(c.yaw[j]),0,.05*Math.cos(c.yaw[j]))).setY(.009)
   pads[j].rotation.set(-Math.PI/2,c.yaw[j],0,'YXZ')
   pads[j].material.opacity=.7*r
  }
  mass.position.copy(display).setY(before.pose.com.y*(1-alpha)+c.pose.com.y*alpha)
  projection.position.copy(display).add(y)
  // Interpolate pressure only during continuous contact. After flight
  // or an immediate transfer, show the new support under the landing foot.
  const newSupport=c.gaits&&(before.normal<.01||Math.abs(before.share-c.r)>.5)
  pressure.position.lerpVectors(before.load,c.load,newSupport?1:alpha).add(y)
  path(plumb,mass.position,projection.position);plumb.computeLineDistances()
  path(gap,projection.position,pressure.position)
  const s=c.active
  if(s){
   const p=landing.geometry.attributes.position
   for(const [i,[x,z]] of [[-1,-1],[-1,1],[1,1],[1,-1],[-1,-1]].entries()){
    const v=V(x*.055,.015,.05+z*.114).applyAxisAngle(up,s.next.yaw?.[s.side]??s.next.heading).add(s.to)
    p.setXYZ(i,v.x,v.y,v.z)
   }
   p.needsUpdate=true;landing.computeLineDistances()
  }
  landing.visible=show&&!!s
  for(const o of [mass,projection,pressure,plumb,gap,...pads])o.visible=show
  if(c.normal<.01)for(const o of [pressure,gap,...pads])o.visible=false
  $('#knees').textContent=[2,1].map(i=>Math.round(c.pose.chains[i].bend*180/Math.PI)+'°').join(' / ')
  $('#pace').textContent=c.speed.toFixed(2)+' m/s'
  $('#height').textContent=(c.grasp?objectHeight:c.ball.y).toFixed(2)+' m'
  if(v6)$('#pushHard').disabled=$('#back').disabled=!!c.active||c.speed>.02
  if(pursuit)$('#stride').textContent=s?Math.round(Math.abs(s.span)*100)+' cm / '+Math.round(60/s.total)+' 步/分':'—'
  if(v9){
   panel.draw(c,paused,show,cam,canvas)
   renderer.render(scene,cam)
   return
  }
  $('#phase').textContent=(paused?'已暂停':c.phase)+'　·　'+c.count+' 步'
  $('#miss').textContent=c.miss<.025?'已触及':Math.round(c.miss*100)+' cm'
  if(pursuit){
   if(v6){
    const margin=c.decision?.margin??0
    $('#balanceReadout').textContent=(margin>0?'需补步 · 超出 '+Math.round(margin*100)+' cm':'前向余量 '+Math.round(-margin*100)+' cm')+
     '　左肩 '+c.arm.torque.toFixed(1)+' Nm · 肘 '+Math.round(c.arm.q[1]*57.3)+'° · 腕 '+Math.round(c.arm.q[2]*57.3)+'°'
   }
   if(v7){
    const r=c.reserve
    if(task==='walk'){
     const dist=display.clone().sub(c.ball).setY(0).length()
     $('#miss').textContent=brisk?'连续':dist<.12?'已到达':dist.toFixed(2)+' m'
    }else if(c.grasp){
     const g=c.grasp
     const intent=g.done?'持稳':g.held?'抓牢 · 收至身旁':c.engage>.08?'预伸手':c.speed<.1?'准备接近':'接近'
     $('#phase').textContent=intent+' · '+$('#phase').textContent
     $('#miss').textContent=g.held?'已抓住':c.miss<.1?Math.ceil(c.miss*1000)+' mm':c.miss.toFixed(2)+' m'
     $('#graspResult').textContent=g.held?
      '抓取时 '+g.contact.speed.toFixed(2)+' m/s　·　抓后前移 '+Math.round(c.center.clone().sub(g.contact.center).dot(g.direction)*100)+' cm':
      '伸手权重 '+Math.round(c.engage*100)+'%　·　目标高度 '+c.ball.y.toFixed(2)+' m'
    }else{
     if(c.touched)$('#miss').textContent=Math.round(c.miss*100)+' cm'
     const intent=c.touched?(c.engage>.08?'已触及 · 收手':'已触及 · 放松'):c.engage>.1?'伸手':'接近'
     $('#phase').textContent=intent+' · '+$('#phase').textContent
    }
    $('#balanceReadout').textContent=(r.watts>r.steady?'爆发':'持续')+' '+Math.round(r.watts)+' W · 储备 '+Math.round(100*r.left/r.capacity)+'% · 左肩 '+c.arm.torque.toFixed(1)+' Nm'
   }
   const stats=c.stopTrial,result=$('#trialResult')
   // A render can precede the first fixed step after beginStop().
   result.hidden=stats?.peak===undefined
   if(!result.hidden){
    const loss=v7?'':'碰撞损失 '+stats.collision.toFixed(1)+' J · '
    const report=`<b>${stats.done?'已停稳':stats.brakeTime?'回位中':'制动中'} · ${stats.brakeTime?("制动 "+stats.brakeSteps+" 步 / 回位 "+(stats.steps-stats.brakeSteps)+" 步"):"落脚 "+stats.steps+" 次"}</b><br>最远前移 ${stats.furthest.toFixed(2)} m · 净位移 ${stats.distance.toFixed(2)} m<br>水平力峰值 ${Math.round(stats.peak)} N · 初始动能 ${stats.initial.toFixed(1)} J<br>水平正功 ${stats.positive.toFixed(1)} J · 负功 −${stats.negative.toFixed(1)} J<br>${loss}加加速度峰值 ${stats.jerk.toFixed(1)} m/s³`
    if(result.innerHTML!==report)result.innerHTML=report
   }
   $('#energy').textContent=s?.work?s.work.drive.toFixed(1)+' / −'+s.work.brake.toFixed(1)+' J':'—'
   $('#left').style.width=(100-100*c.r)+'%'
  }else{
  $('#stride').textContent=s?Math.round(Math.abs(s.span)*100)+' cm':'—'
  $('#double').textContent=s?Math.round(s.transfer*1000)+' ms':'—'
  const right=Math.round(100*c.r)
  $('#loads').textContent=(100-right)+' / '+right+' %'
  $('#left').style.width=100-right+'%'
  }
  renderer.render(scene,cam)
 })
}
