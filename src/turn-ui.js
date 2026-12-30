import {topSpeed} from './gait.js'
import {drift} from './turn.js'

const pi=Math.PI,deg=a=>Math.round(180*a/pi)
const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a))
const demos={shuttle:'往返掉头',corner:'直角转弯',place:'原地转身',flank:'侧身急停',halt:'正面急停'}
const actions={leftTurn:'左转 90°',reverse:'掉头',rightTurn:'右转 90°',sideStop:'侧身停',stopNow:'急停'}
const buttons=group=>Object.entries(group).map(([key,label])=>'<button id="'+key+'">'+label+'</button>').join('')

// Examples only issue changes of objective. The same commands are
// available during any step. Measurements always use actual contacts.
export function turnPanel($,{T,scene,ground,grid},restart,resume){
 const axis=a=>new T.Vector3(Math.sin(a),0,Math.cos(a))
 $('main').classList.add('route','turn')
 document.title='急停与转身 · 动作实验室 10'
 $('header small').textContent='MOTION LAB　/　10'
 $('header h1').textContent='急停与转身'
 $('#momentum').textContent='V9 对照'
 $('#momentum').onclick=()=>location.href='v9.html'
 $('#home').textContent='重来'
 $('#pause').insertAdjacentHTML('afterend','<button id="nextFrame" title="暂停并前进 1/60 秒">单帧</button>')
 $('#runSpeed').max=topSpeed
 $('#speedLabel').textContent='目标速度'
 $('#brisk').title='沿当前朝向持续行进'
 $('#altControl').hidden=$('#comfortControl').hidden=$('#graspResult').hidden=true
 $('.metrics').innerHTML=`
  <span>当前速度<b id="pace"></b></span>
  <span title="相对发令时的实时朝向">实时转角<b id="bearing"></b></span>
  <span id="contacts" title="行进中计至转过目标角度九成的首次落脚，原地转身和急停计至站稳">落脚次数<b id="footfalls"></b></span>
  <span id="duration" title="转向计到完成九成转角后首次落脚，急停和原地转身计至站稳">用时<b id="elapsed"></b></span>
  <span>制动距离<b id="stopping"></b></span>
  <span class="extra">左 / 右屈膝<b id="knees"></b></span>
  <span hidden><b id="stride"></b></span>`
 $('.tasks').innerHTML='<span>演示</span>'+buttons(demos)+'<button id="repeat" class="active" title="到达后继续演示">循环</button>'
 $('#tip').insertAdjacentHTML('afterend','<div id="turnActions"><span>即时</span>'+buttons(actions)+'</div>')
 $('#turnActions').append($('#brisk'))
 $('.controls').append($('.trial'))
 $('#pull').hidden=true
 $('header').insertAdjacentHTML('beforeend',`<div id="dial">
  <canvas id="rose" width="188" height="188" aria-label="头部、胸廓和骨盆的相对朝向"></canvas>
  <div><span>头部</span><span>胸廓</span><span>骨盆</span></div>
 </div>`)
 const rose=$('#rose').getContext('2d')
 setFloor(T,ground,grid)
 const trail=footprints(T,scene)
 const initial=new URLSearchParams(location.search).get('demo')
 let current,mode=Object.hasOwn(demos,initial)?initial:'shuttle',loop=true
 let demo=true,pace,origin,standSince,event,goalCue,frameSize,reference,returnPoint
 const distance=()=>Math.max(4,pace*1.3+2*current.gaits.stopDistance(pace))
 const buffer=()=>Math.max(1.05,current.gaits.stopDistance(pace)+.42)
 function issue(c,action,point=null){
  const stopped=!c.active&&c.speed<.05
  const turn=action==='leftTurn'?pi/2:action==='rightTurn'?-pi/2:pi
  const facing=c.heading+turn
  reference=c.heading
  if(action==='forward'){
   c.walkAt(pace)
   event=null
   return
  }
  if(action==='stopNow'||action==='sideStop')c.beginStop({side:action==='sideStop'})
  else if(!point&&(action==='onSpot'||stopped))c.beginStop({facing})
  else{
   // Give a right-angle exit room to absorb the remaining forward
   // momentum. A point selected on the ground always stays fixed.
   const corner=action==='leftTurn'||action==='rightTurn'
   const base=corner?drift(c):c.center.clone()
   c.navigate(point??base.addScaledVector(axis(facing),distance()),{pace})
  }
  const d=c.goal.clone().sub(c.center)
  const target=c.stop?c.facing??c.heading:action==='point'?Math.atan2(d.x,d.z):facing
  event={time:c.time,origin:c.center.clone(),target,stop:!!c.stop,stationary:stopped,contacts:0,action}
  standSince=null
 }
 function launch(c){
  origin=c.center.clone()
  standSince=null
  goalCue=true
  if(mode==='place')standSince=c.time
  else c.walkAt(pace)
 }
 const panel={
  urgency:42,
  reset(c,cam,speed){
   current=c
   reference=c.heading
   demo=true
   event=null
   pace=speed
   $('#runSpeed').value=pace
   $('#requested').textContent=pace.toFixed(2)+' m/s'
   cam.clearViewOffset()
   frameSize=null
   trail.clear()
  },
  start:launch,
  pace(c,value){
   pace=value
   if(demo&&mode==='shuttle'&&!goalCue){
    // Recompute the opposite endpoint if the requested length changes.
    const back=returnPoint.clone().sub(c.goal).normalize()
    returnPoint.copy(c.goal).addScaledVector(back,distance()+buffer())
   }
   if(c.paceCommand!=null)c.walkAt(pace)
   else if(!c.stop&&c.active)c.paceLimit=c.cruise=pace
  },
  command(c,action){
   demo=false
   issue(c,action)
   resume()
  },
  visit(c,point){
   demo=false
   issue(c,'point',point)
  },
  tick(c){
   if(!demo)return
   if(goalCue){
    if(mode==='place'){
     if(c.time-standSince<.33)return
    }else{
     const travel=c.center.distanceTo(origin)
     const affordable=Math.min(c.cruise??pace,pace)
     // After repeated sprints the requested pace may be unattainable.
     // The end of the run-up still requires a decision.
     if(travel<Math.max(1.9,.8*pace)||c.speed<.96*affordable&&travel<distance())return
     if(mode==='shuttle')returnPoint=c.center.clone().addScaledVector(axis(c.heading),buffer())
    }
    const action={shuttle:'reverse',corner:'leftTurn',place:'onSpot',flank:'sideStop',halt:'stopNow'}[mode]
    issue(c,action)
    goalCue=false
   }else if(loop){
    // Alternate fixed goals so small exit errors cannot rotate the
    // running lane from one length to the next.
    if(mode==='shuttle'&&event.done&&c.speed>.05&&
      c.center.distanceTo(c.goal)<Math.min(buffer(),.42*event.origin.distanceTo(c.goal))){
     const next=returnPoint
     returnPoint=c.goal.clone()
     issue(c,'reverse',next)
    }else if(!c.active&&!c.stop&&c.speed<.02){
     standSince??=c.time
     if(c.time-standSince>.9)launch(c)
    }
   }
  },
  record(c){
   const s=c.active,touch=s&&c.elapsed>=s.total-1e-7
   if(touch)trail.add(c,s.side)
   if(!event||event.done)return
   if(touch)event.contacts++
   const request=wrap(event.target-reference)
   const turned=c.heading-reference
   const progress=Math.abs(request)>pi-.10?Math.abs(turned):turned*Math.sign(request)
   const ready=touch&&progress>=.90*Math.abs(request)
   event.done=(!event.stop&&ready)||(!s&&!c.stop&&c.speed<.02)
   event.elapsed=c.time-event.time
   event.distance=c.center.distanceTo(event.origin)
  },
  frame(cam,canvas){
   const w=canvas.clientWidth,h=canvas.clientHeight
   if(!w||!h)return
   const top=$('header').clientHeight+(w<720?20:8),bottom=$('#tools').clientHeight+25
   const key=[w,h,top,bottom,cam.fov].join('/')
   if(key===frameSize)return
   frameSize=key
   const scale=Math.min(w/2.21,Math.max(95,h-top-bottom)/2.06)
   cam.zoom=2*4.75*Math.tan(cam.fov*pi/360)*scale/h
   cam.setViewOffset(w,h,0,(bottom-top)*.5,w,h)
  },
  draw(c,paused,show){
   const s=c.active
   const phase=c.flight?'腾空':s?.steering?(s.side?'右前掌转向':'左前掌转向'):
    c.stop&&!c.stop.inPlace&&c.speed>.15?'制动中':s?c.phase:c.stop?'回稳':'双脚站稳'
   const status=demo?demos[mode]:c.paceCommand!=null?'连续行进':actions[event?.action]??'前往落点'
   $('#phase').textContent=(paused?'暂停 · ':'')+status+' · '+phase
   $('#balanceReadout').textContent='点地面改终点 · 拖动换视角'
   const result=event?.done
   $('#bearing').textContent=event?deg(Math.abs(c.heading-reference))+'°':'—'
   $('#footfalls').textContent=event?event.contacts+' 次':'—'
   $('#elapsed').textContent=event?(event.elapsed??0).toFixed(2)+' s':'—'
   $('#stopping').textContent=event?.stop&&!event.stationary&&event.action!=='onSpot'?(event.distance??0).toFixed(2)+' m':'—'
   $('#contacts').classList.toggle('complete',!!result)
   $('#brisk').textContent='连续走'
   $('#brisk').classList.toggle('active',!demo&&c.paceCommand!=null)
   $('#left').style.width=100*(1-c.r)+'%'
   $('.bar').classList.toggle('air',c.normal<.01)
   for(const id of Object.keys(demos))$('#'+id).classList.toggle('active',demo&&mode===id)
   $('#repeat').classList.toggle('active',loop)
   $('#dial').hidden=!show
   if(show)drawDial(rose,c,reference)
   trail.draw(c,show)
  }
 }
 for(const id of Object.keys(demos))$('#'+id).onclick=()=>{mode=id;restart()}
 for(const id of Object.keys(actions))$('#'+id).onclick=()=>panel.command(current,id)
 $('#repeat').onclick=()=>{loop=!loop}
 return panel
}

// Heading relative to the direction at the cue. This plot is independent
// of camera orbit and includes solved pelvis and chest counter-rotation.
function drawDial(ctx,c,reference){
 ctx.setTransform(2,0,0,2,94,94)
 ctx.clearRect(-47,-47,94,94)
 ctx.strokeStyle='#425a6b';ctx.lineWidth=1
 ctx.beginPath();ctx.arc(0,0,38,0,Math.PI*2);ctx.stroke()
 ctx.beginPath();ctx.moveTo(0,-35);ctx.lineTo(0,-43);ctx.stroke()
 const line=(a,length,color)=>{
  const angle=a+c.heading-reference
  ctx.beginPath();ctx.moveTo(0,0);ctx.lineTo(-length*Math.sin(angle),-length*Math.cos(angle))
  ctx.lineWidth=3;ctx.lineCap='round';ctx.strokeStyle=color;ctx.stroke()
 }
 line(c.pose.gaze[0],38,'#5af3cd')
 line(c.dynamics.chest[1],29,'#ffba77')
 line(c.pose.q[4],19,'#95b7ff')
 ctx.fillStyle='#ecf4ff';ctx.beginPath();ctx.arc(0,0,3,0,Math.PI*2);ctx.fill()
}

// A metre grid fixed to the world keeps a planted foot readable while
// the camera follows the character. Fine ticks are 25 cm apart.
function setFloor(T,ground,grid){
 const canvas=document.createElement('canvas')
 canvas.width=canvas.height=256
 const ctx=canvas.getContext('2d')
 ctx.fillStyle='#111c27';ctx.fillRect(0,0,256,256)
 for(let i=0;i<256;i+=64){
  ctx.fillStyle=i?'#203344':'#304558'
  ctx.fillRect(i,0,i?1:2,256)
  ctx.fillRect(0,i,256,i?1:2)
 }
 ctx.fillStyle='#466075'
 for(const x of [0,256])for(const y of [0,256]){
  ctx.fillRect(x-8,y-1,16,2)
  ctx.fillRect(x-1,y-8,2,16)
 }
 const texture=new T.CanvasTexture(canvas)
 texture.wrapS=texture.wrapT=T.RepeatWrapping
 texture.repeat.set(100,100)
 texture.anisotropy=4
 texture.colorSpace=T.SRGBColorSpace
 ground.material.map=texture
 ground.material.color.setHex(0xffffff)
 grid.visible=false
}

function footprints(T,scene){
 const shape=new T.Shape()
 shape.moveTo(-.039,-.018)
 shape.bezierCurveTo(-.065,.22,.071,.22,.040,-.018)
 shape.quadraticCurveTo(0,-.073,-.039,-.018)
 const sole=new T.ShapeGeometry(shape)
 sole.rotateX(Math.PI/2)
 const steps=Array.from({length:7},()=>{
  const item=new T.Mesh(sole,new T.MeshBasicMaterial({transparent:true,side:T.DoubleSide,depthWrite:false}))
  item.visible=false
  scene.add(item)
  return item
 })
 let n=0
 return {
  add(c,j){
   const step=steps[n++%steps.length]
   step.position.copy(c.feet[j]).setY(.004)
   step.rotation.y=c.yaw[j]
   step.material.color.setHex(j?0x86baff:0xffa5cd)
   step.at=c.time
  },
  clear(){
   for(const item of steps)item.at=null
   n=0
  },
  draw(c,show){
   for(const item of steps){
    item.visible=show&&item.at!=null&&c.time-item.at<3
    if(item.visible)item.material.opacity=.22*(1-(c.time-item.at)/3)
   }
  }
 }
}
