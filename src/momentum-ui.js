import {defaults,stop,cruise} from './momentum.js'

export function mountMomentum(pursuit=false){
 const $=s=>document.querySelector(s)
 const inputs=[
  ['speed','初速度',.1,2,.05,1.75,'m/s'],
  ['force','水平出力上限',140,380,10,310,'N'],
  ['mu','摩擦系数',.2,.8,.01,.62,''],
  ['loss','碰撞损失系数',0,1,.05,1,''],
  ['braking','负功代价比例',0,1,.05,.25,''],
  ['effort','出力代价权重',0,4,.25,1,'']
 ]
 document.title='停步实验 · 动作实验室 05'
 const lab=$('main')
 lab.className='momentum'
 lab.innerHTML=`<div class="row"><div><small>MOTION LAB　/　05　·　原型</small><h1>已有的速度，要几步才能停？</h1></div><button id="returnLive">返回三维追球</button></div>
 <p>固定起点与脚位，只改变初速度和身体能力。每次落脚都将剩余速度传给下一步。</p>
 <div class="settings">${inputs.map(([id,title,min,max,step,value,unit])=>
  `<label>${title}<b id="${id}Val"></b><input type="range" id="${id}" min="${min}" max="${max}" step="${step}" value="${value}"></label>`).join('')}</div>
 <div class="row"><strong>相同初速度，改变出力上限</strong><div id="presets">${[310,240,200].map(n=>`<button>${n} N</button>`).join(' ')} <button id="default">重置</button></div></div>
 <h2>同速巡航 · 摆腿代价对照</h2><p id="periodic"></p>
 <div id="summary5"></div>

 <details><summary>模型假设与读数说明</summary><p>70 kg 质点，质心高度固定为 0.99 m，垂直地面反力约 687 N。起点双脚并排，质心投影在脚位上。支撑时压力点固定，水平反力受摩擦和出力上限约束。落脚时用水平速度投影近似碰撞损失，按 80 ms 估算冲量对应的平均力。</p>
 <p>停步搜索最多五次落脚，最后一段按捕获点渐近减速。距离取质心最终位置。力列取支撑峰值和换脚平均力中较大者，未计两者叠加。巡航比较的是周期解，不从上面的停止状态起步。摆腿用髋部等效摆和膝部屈伸估计。正负功分开计入评分，独立于身体水平动能。所有参数用于机制实验，未经人体数据标定。</p></details>`
 if(pursuit){
  $('#returnLive').textContent='应用负功比例并返回三维'
  const ratio=Number(new URLSearchParams(location.search).get('braking')??.25)
  if(ratio>=0&&ratio<=1)$('#braking').value=ratio
 }
 $('#returnLive').onclick=()=>{
  const url=new URL(location.href)
  if(pursuit)url.searchParams.set('braking',$('#braking').value)
  url.hash='live'
  if(url.search===location.search){location.hash='live';location.reload()}
  else location.href=url.href
 }
 function update(){
  const c={...defaults}
  for(const [id,,,,,,unit] of inputs){
   c[id]=+$('#'+id).value
   $('#'+id+'Val').textContent=c[id]+' '+unit
  }
  for(const btn of lab.querySelectorAll('#presets button'))btn.classList.toggle('active',parseInt(btn.textContent)===c.force)
  const plan=stop(c.speed,c),q=cruise(c.speed,c)
  const off=cruise(c.speed,{...c,leg:0})
  $('#periodic').textContent=q?`单步 ${Math.round(q.foot*100)} cm　·　每分钟 ${Math.round(60/q.t)} 步　·　每步碰撞耗散 ${q.collision.toFixed(1)} J　·　支撑净功 ${(q.positive-q.negative).toFixed(1)} J。摆腿正功 ${q.swing.drive.toFixed(1)} J，负功 −${q.swing.brake.toFixed(1)} J。关闭摆腿代价后，同速会选 ${Math.round(off.foot*100)} cm、每分钟 ${Math.round(60/off.t)} 步。负功以正功的 ${Math.round(100*c.braking)}% 计入评分。`:'候选中没有满足条件的周期步态。'
  const out=$('#summary5')
  if(!plan){out.innerHTML='<h2>五步内未找到可行解</h2><p>离散搜索范围有限，不能据此判定一定会跌倒。</p>';return}
  const rows=[...plan.path,plan.end]
  const sum=k=>rows.reduce((a,r)=>a+r[k],0)
  const start=.5*c.mass*c.speed**2
  out.innerHTML=`<div class="totals"><b>${plan.path.length} 步</b><b>${plan.end.x.toFixed(2)} m</b><b>${start.toFixed(1)} J</b><span>新增落脚</span><span>停止距离</span><span>初始水平动能</span></div>
  <h2>每次落脚后的剩余速度</h2>
  ${[c.speed,...rows.map(r=>r.v)].map((v,i)=>`<div class="stepbar"><span>${!i?'起点':i===rows.length?'停稳':'第 '+i+' 步'}</span><div><i style="width:${v/2.6*100}%"></i></div>${v.toFixed(2)} m/s</div>`).join('')}
  <div class="data5"><table><thead><tr><th>阶段</th><th>脚位 m</th><th>水平力 N</th><th>踝矩 N·m</th><th>支撑净功 J</th><th>碰撞损失 J</th></tr></thead>
  <tbody>${rows.map((r,i)=>`<tr><td>${r===plan.end?'收稳':i+1}</td>${[r.foot.toFixed(2),r.maxForce.toFixed(0),r.ankle.toFixed(0),(r.positive-r.negative).toFixed(1),r.collision.toFixed(1)].map(x=>'<td>'+x+'</td>').join('')}</tr>`).join('')}</tbody></table></div>
  <p>身体水平动能核对　初始 ${start.toFixed(1)} + 正功 ${sum('positive').toFixed(1)} − 负功绝对值 ${sum('negative').toFixed(1)} − 碰撞 ${sum('collision').toFixed(1)} ≈ 0 J</p>`
 }
 for(const [id] of inputs)$('#'+id).oninput=update
 for(const btn of lab.querySelectorAll('#presets button'))btn.onclick=()=>{
  if(btn.id==='default')for(const [id,,,,,v] of inputs)$('#'+id).value=v
  else $('#force').value=parseInt(btn.textContent)
  update()
 }
 update()
}
