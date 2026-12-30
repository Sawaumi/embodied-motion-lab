import {topSpeed} from './gait.js'
// Labels describe the observed motion. Only speed, destination and time
// preference travel back into the solver, never a named gait.
const paces=[['慢走',.8],['常速',1.25],['快走',1.75],['慢跑',2.6],['快跑',4.4],['冲刺',topSpeed]]
const gait=(s,v)=>!s?'站立':s.run?(v<3.35?'慢跑':v<5.6?'快跑':'冲刺'):(v<1?'慢走':v<1.52?'步行':'快走')
const score=x=>x>99?'99+':x.toFixed(2)
export function routePanel($,setSpeed,example){
 document.title='走跑与抓取 · 动作实验室 09'
 $('header small').textContent='MOTION LAB　/　09'
 $('header h1').textContent='走跑与抓取'
 $('#momentum').textContent='V8 对照'
 $('#momentum').onclick=()=>location.href='v8.html'
 $('#pause').insertAdjacentHTML('afterend','<button id="nextFrame" title="暂停并前进 1/60 秒">单帧</button>')
 $('#walkTask').textContent='走跑'
 $('main').classList.add('route')
 $('.tasks').insertAdjacentHTML('afterend',`<div id="routeGoal">
  <label>前方<input id="distance" type="range" min=".5" max="50" value="18" step=".5"><output id="meters">18 m</output></label>
  <label title="时间越紧，决策越愿意用额外的能量换取速度">时间权重<input id="urgency" type="range" min="0" max="130" step="1" value="42"><output id="price">42</output></label>
 </div>
 <div id="examples" role="group" aria-label="独立演示">
  <span title="从站立重开，保留时间权重">重开演示</span><button id="nearGrab">原地抓</button><button id="quickGrab">4.5 m 快走抓</button>
  <button id="farGrab">18 m 跑抓</button><button id="sprintStop">冲刺急停</button>
  <button id="turnGrab">背后换球</button>
 </div>`)
 $('#moveHint').insertAdjacentHTML('afterend',`<div id="routePaces">${paces.map(([name,speed],i)=>
  `<button id="pace${i}" title="设置期望速度 ${speed} m/s">${name}</button>`).join('')}</div>`)
 $('#routeGoal').append($('#pull'))
 $('.trial').append($('#brisk'))
 $('#examples').append($('#back'),$('#pushHard'))
 $('#back').title='向前轻推当前角色，观察脚底移压'
 $('#pushHard').title='向前重推当前角色，观察补步'
 $('#runSpeed').max=topSpeed
 $('#workLabel').textContent='双支撑 / 腾空'
 $('#speedLabel').textContent='目标速度'
 for(const id of ['nearGrab','quickGrab','farGrab','sprintStop','turnGrab']){
  $('#'+id).onclick=()=>example(id)
  $('#'+id).title='重新开始此演示，保留时间权重'
 }
 $('header').insertAdjacentHTML('beforeend',`<div id="routeTrace">
  <div><span>速度 m/s</span><span>步行</span><span>跑步</span><span>腾空</span><span id="heldKey">抓住</span></div>
  <canvas id="routeChart" width="536" height="158" aria-label="速度、腾空和抓住时刻"></canvas>
 </div>`)
 $('main').insertAdjacentHTML('beforeend','<div id="ballHint" hidden></div>')
 const ctx=$('#routeChart').getContext('2d')
 const samples=[]
 let current,peak,start,ended,dirty,frameSize
 const panel={
  distance:18,urgency:42,
  setDistance(d){
   panel.distance=d
   $('#distance').value=d
   $('#meters').textContent=d+' m'
  },
  task(body){
   const walk=body.task==='walk'
   $('#altControl').hidden=walk
   $('#comfortControl').hidden=!walk
   $('#tip').hidden=!walk
   $('#heldKey').hidden=body.task!=='grasp'
   $('#pull').textContent=walk?'前往终点':body.task==='touch'?'前往触球':'前往抓取'
   $('#metricLabel').textContent=walk?'距终点':body.task==='touch'?'触球间距':'抓取间距'
   $('#graspResult').hidden=body.task!=='grasp'
   $('#taskHint').textContent=walk?'点地面改终点 · 变速保留当前步':'点地面或拖球改目标 · WASD 移球'
   for(const kind of ['walk','grasp','touch'])$('#'+kind+'Task').classList.toggle('active',kind===body.task)
   frameSize=null
  },
  reset(body,cam,speed){
   current=body
   panel.task(body)
   $('#runSpeed').value=speed
   $('#requested').textContent=speed.toFixed(2)+' m/s'
   cam.clearViewOffset()
   samples.length=0
   peak=0;start=body.time;ended=false;dirty=true
  },
  frame(cam,canvas){
   // Protect the feet from the controls, including in a narrow side pane.
   const w=canvas.clientWidth,h=canvas.clientHeight
   if(!w||!h)return
   const top=w>760?18:$('header').clientHeight+14,bottom=$('#tools').clientHeight+20
   const key=[w,h,top,bottom,cam.fov].join('/')
   if(frameSize===key)return
   frameSize=key
   const area=Math.max(120,h-top-bottom)
   const scale=Math.min(w/2.68,area/2.23)
   cam.zoom=2*4.75*Math.tan(cam.fov*Math.PI/360)*scale/h
   cam.setViewOffset(w,h,0,(bottom-top)*.5,w,h)
  },
  record(c){
   const settled=!c.active&&c.speed<.02&&(c.task==='walk'||(c.task==='touch'?c.touched&&c.engage<.01:c.grasp.done))
   if(ended&&settled)return
   if(ended){
    start=c.time;peak=0;ended=false
    samples.length=0
   }
   peak=Math.max(peak,c.speed)
   ended=settled
   const t=samples.length?c.time-start:0,last=samples.at(-1),held=!!c.grasp?.held
   if(!ended&&last&&t-last.t<.032&&last.air===c.flight&&last.run===c.active?.run&&last.held===held)return
   samples.push({t,v:c.speed,run:c.active?.run,air:c.flight,held})
   while(t-samples[0].t>22)samples.shift()
   dirty=true
  },
  draw(c,paused,show,cam,canvas){
   const s=c.active,walk=c.task==='walk',g=c.grasp,contact=g?.contact
   $('#routeTrace').hidden=!show
   if(show&&dirty&&samples.length){plot(ctx,samples);dirty=false}
   const phase=s?(s.pivot||s.catchStep?c.phase:gait(s,c.speed)+' · '+c.phase):ended?'双脚站稳':'站立'
   const status=walk?(g?.held?'持球 · ':c.stop&&s?'制动 · ':''):
    c.touched?(c.engage>.08?'已触及 · 收手 · ':'已触及 · 放松 · '):
    g.held?(g.done?'持稳 · ':'抓牢收手 · '):g.dragging?'拖动中 · ':c.engage>.08?'预伸手 · ':'接近 · '
   $('#phase').textContent=(paused?'已暂停 · ':'')+status+phase+' · '+c.count+' 步'
   if(walk)$('#metricLabel').textContent=c.stop?'预计余程':'距终点'
   const remaining=c.goal.distanceTo(c.center)
   $('#miss').textContent=walk?(c.paceCommand!=null?'连续':ended?'已到达':remaining.toFixed(2)+' m'):
    c.touched?'已触及':g.held?'已抓住':c.miss<.1?Math.ceil(c.miss*1000)+' mm':c.miss.toFixed(2)+' m'
   if(c.task==='grasp'){
    const progress=contact?Math.round(c.center.clone().sub(contact.center).dot(g.direction)*100):0
    $('#graspResult').textContent=contact?
     '抓取时 '+contact.speed.toFixed(2)+' m/s　·　抓后'+(progress<0?'回移 ':'前移 ')+Math.abs(progress)+' cm':
     '伸手 '+Math.round(c.engage*100)+'%　·　球高 '+c.ball.y.toFixed(2)+' m'
   }
   const reserve='储备 '+Math.round(100*c.reserve.left/c.reserve.capacity)+'%'
   const brake=c.stop?c.center.distanceTo(c.stop.start):c.brakeDistance
   const outcome=brake!=null?'制动 '+brake.toFixed(2)+' m':'峰值 '+peak.toFixed(2)+' m/s'
   const choice=s?.catchStep?'重心超出支撑 · 补步':s?.pivot?'前掌支撑 · 转向中':s?
    '走 '+score(s.walking)+'　跑 '+score(s.running)+' · '+(s.run?'选跑':'选走'):outcome
   $('#balanceReadout').textContent=choice+'　'+reserve
   $('#balanceReadout').title='比较步幅、支撑、摆腿、切换和功率代价，较低者优先'
   $('#energy').textContent=s?Math.round(1000*s.transfer)+' / '+Math.round(1000*s.flight)+' ms':'—'
   $('#left').style.width=(100-100*c.r)+'%'
   $('.bar').classList.toggle('air',c.normal<.01)
   for(const [i,[,speed]] of paces.entries())$('#pace'+i).classList.toggle('active',speed===c.paceCommand)
   const hint=$('#ballHint')
   const point=c.ball.clone().project(cam)
   const inFrame=Math.abs(point.x)<.96&&Math.abs(point.y)<.96&&Math.abs(point.z)<1
   hint.hidden=walk||g.held||inFrame
   if(!hint.hidden){
    const dir=point.z>1?point.x<0:point.x>0
    const gap=c.ball.clone().sub(c.center).setY(0).length().toFixed(1)
    hint.textContent=(dir?'':'← ')+'球  '+gap+' m'+(dir?' →':'')
    hint.style.left=dir?'auto':'12px'
    hint.style.right=dir?'12px':'auto'
    hint.style.top=Math.max(.25,Math.min(.57,(1-point.y)/2))*canvas.clientHeight+'px'
   }
  }
 }
 for(const [i,[,speed]] of paces.entries())$('#pace'+i).onclick=()=>setSpeed(speed)
 $('#distance').oninput=e=>{
  panel.setDistance(+e.target.value)
 }
 $('#urgency').oninput=e=>{
  panel.urgency=+e.target.value
  current.urgency=panel.urgency
  $('#price').textContent=panel.urgency
 }
 return panel
}

function plot(ctx,samples){
 const first=samples[0].t,span=Math.max(7,samples.at(-1).t-first)
 const x=t=>18+238*(t-first)/span,y=v=>50-45*v/topSpeed
 ctx.setTransform(2,0,0,2,0,0)
 ctx.clearRect(0,0,268,79)
 ctx.font='12px Segoe UI'
 for(const v of [0,2,4,6]){
  ctx.fillStyle='#405564';ctx.fillRect(18,y(v),241,.6)
  ctx.fillStyle='#b0bfcd';ctx.fillText(v,2,y(v)+3)
 }
 const interval=span>12?4:2
 for(let t=Math.ceil(first/interval)*interval;t<=first+span;t+=interval){
  ctx.fillText(t+'s',Math.min(245,x(t)-6),76)
 }
 for(let i=1;i<samples.length;i++){
  const a=samples[i-1],b=samples[i]
  ctx.strokeStyle=a.run?'#ffbb76':'#5af3cd'
  ctx.lineWidth=2;ctx.lineCap='round';ctx.beginPath()
  ctx.moveTo(x(a.t),y(a.v));ctx.lineTo(x(b.t),y(b.v));ctx.stroke()
  if(!a.held&&b.held){
   ctx.fillStyle='#ff8949'
   ctx.fillRect(x(b.t),3,1.5,52)
  }
  if(a.air){
   ctx.fillStyle='#a6baff'
   ctx.fillRect(x(a.t),55,x(b.t)-x(a.t),6)
  }
 }
}
