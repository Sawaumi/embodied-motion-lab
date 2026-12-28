// Read-only history of solved motion. The controller never consumes samples.
export function graspTrace(header,query){
 header.insertAdjacentHTML('beforeend',`<div id="graspTrace" hidden>
  <div><span>身体速度</span><span>右手前伸</span><span>抓住</span></div>
  <canvas id="motionTrace" width="524" height="152" aria-label="最近 12 秒的身体速度、右手前伸和抓取时刻"></canvas>
 </div>`)
 const panel=query('#graspTrace'),ctx=query('#motionTrace').getContext('2d')
 const samples=[],colors=['#5af3cd','#a3bfff','#ffae57']
 let goal,start,finished=false
 return (body,show,cam,canvas)=>{
  const g=body.grasp
  panel.hidden=!g||!show
  if(!g)return
  // Move below high targets so the user can see the contact approach.
  const p=body.ball.clone().project(cam)
  const overlaps=(1-p.x)*canvas.clientWidth/2<350&&(1-p.y)*canvas.clientHeight/2<220
  panel.style.top=overlaps?'225px':'48px'
  if(g!==goal||samples.at(-1)?.held&&!g.held){
   samples.length=0
   goal=g
   start=body.time
   finished=false
  }
  if(finished&&g.done)return
  if(!g.done&&body.time-(samples.at(-1)?.t??-1)<1/30)return
  finished=g.done
  const forward=body.pose.t.origins[0].z+body.pose.chains[0].end.z
  const elapsed=body.time-start
  samples.push({t:elapsed,v:body.speed,z:forward,held:g.held})
  while(elapsed-samples[0].t>12)samples.shift()
  const first=samples[0].t,span=Math.max(5,elapsed-first)
  const x=t=>6+248*(t-first)/span
  ctx.setTransform(2,0,0,2,0,0)
  ctx.clearRect(0,0,262,76)
  ctx.font='10px Segoe UI'
  ctx.fillStyle='#9db1c5'
  for(let i=Math.ceil(first-.01);i<=first+span;i+=span>7?2:1){
   const px=x(i)
   ctx.fillRect(px,56,1,3)
   ctx.fillText(i+'s',px-5,71)
  }
  ctx.fillStyle='#445568'
  ctx.fillRect(6,55,248,1)
  for(const [i,key,scale] of [[0,'v',2.1],[1,'z',.72]]){
   ctx.beginPath()
   for(const s of samples)ctx.lineTo(x(s.t),55-50*Math.min(1,Math.max(0,s[key]/scale)))
   ctx.lineWidth=1.6
   ctx.strokeStyle=colors[i]
   ctx.stroke()
  }
  if(g.held&&g.contact.time-start>=first){
   ctx.fillStyle=colors[2]
   ctx.fillRect(x(g.contact.time-start),2,1.5,54)
  }
 }
}
