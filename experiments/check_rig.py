"""Run the V3 playback code with real Three.js bones and stubbed drawing APIs."""
from pathlib import Path
import subprocess,tempfile,sys
src=Path('src/v3.js').read_text('utf8').replace('new T.WebGLRenderer({canvas,antialias:true})','fakeRenderer').replace('new OrbitControls(cam,canvas)','({target:V(),update(){}})').replace("from './","from './src/").replace("from '../build-tools","from './build-tools")
pre="""
import {profile,footFrame} from './src/contact.js'
import {readFileSync} from 'node:fs'
import assert from 'node:assert/strict'
const noop=()=>{}, ctx=new Proxy({},{get:()=>()=>ctx})
const element=()=>({textContent:'',style:{},classList:{toggle:noop},clientWidth:800,clientHeight:600,remove:noop,replaceChildren:noop,getContext:()=>ctx})
const els={},document={querySelector:key=>els[key]??=element(),querySelectorAll:()=>[],createElement:element}
const ResizeObserver=class{observe(){}}, devicePixelRatio=1,addEventListener=noop
const fakeRenderer={setPixelRatio:noop,setSize:noop,render:noop,setAnimationLoop:()=>setImmediate(run)}
document.querySelector('#data').textContent=readFileSync('assets/Xbot.glb').toString('base64')
document.querySelector('#motion').value='cruise'
process.exitCode=1
"""
post="""
// Discover the low sole vertices once. Track their actual skinned world
// positions against the corresponding ankle trajectories, including swing.
let soles,soleError=0
function checkSoles(f){
 scene.updateMatrixWorld(true)
 if(!soles){
  soles=[[],[]]
  scene.traverse(mesh=>{
   if(!mesh.isSkinnedMesh)return
   for(let k=0;k<mesh.geometry.attributes.position.count;k++){
    const p=mesh.getVertexPosition(k,V()).applyMatrix4(mesh.matrixWorld)
    if(p.y>.025)continue
    const j=p.distanceTo(f.feet[0])<p.distanceTo(f.feet[1])?0:1
    soles[j].push({mesh,k})
   }
  })
  assert(soles.every(v=>v.length>10))
 }
 for(const [j,vertices] of soles.entries()){
  let low=Infinity
  for(const {mesh,k} of vertices)
   low=Math.min(low,mesh.getVertexPosition(k,V()).applyMatrix4(mesh.matrixWorld).y)
  if(f.patches?.[j])assert(Math.abs(low)<.0001)
  soleError=Math.max(soleError,Math.abs(low-(f.feet[j].y-(f.angles?footFrame(j,f.angles[j],f.toes?.[j]).h:ANKLE))))
 }
}
function run(){
 let peak=0
 for(const m of ['hold','stop','return','cruise']){
  $('#motion').value=m;$('#motion').onchange()
  for(const dir of [1,0,-1]){
   select(dir)
   $('#heightMode').value='smooth';$('#heightMode').onchange()
   assert(vertical.after)
   $('#jumpPeak').onclick()
   assert.equal(time,vertical.base.peak/FPS)
   assert.equal($('#next').disabled,m==='hold')
   for(let i=0;i<=450;i++){
    seek(i/FPS);frame(1)
    const f=frames[i]
    if(dir===0&&i%5===0)checkSoles(f)
    for(const [key,goal] of [['RightHand',f.pose.g.wrist],['RightFoot',f.feet[0]],['LeftFoot',f.feet[1]]])
     peak=Math.max(peak,pos(rig[key]).distanceTo(goal))
   }
   if(m==='return')assert($('#step').textContent.includes('向后'))
   if(dir===-1){
    for(const v of ['0','1','3','base']){
     $('#hold').value=v;$('#hold').onchange();frame(2)
     assert.equal(time,7.5)
     if(m==='cruise'&&v==='1')assert(Math.abs(plan.steps.at(-1).to.z-1.60)<1e-8)
    }
   }
   console.log(m,dir,$('#step').textContent,$('#count').textContent)
  }
 }
 $('#motion').value='cruise';select(0);seek(3.7)
 for(const mode of ['balanced','original','relaxed','effort','legacy']){
  $('#policy').value=mode;$('#policy').onchange()
  assert.equal(time,3.7)
  for(let i=0;i<=450;i+=6){seek(i/FPS);frame(2);checkSoles(frames[i])}
  assert.equal($('#holdPanel').hidden,mode!=='legacy')
  seek(3.7)
 }
 $('#policy').value='balanced';$('#finish').value='rest';$('#finish').onchange()
 assert.equal(endTime,8);assert.equal(+$('#seek').max,480)
 seek(8);frame(1);assert.equal(time,8)
 $('#finish').value='free';$('#finish').onchange();frame(1)
 assert.equal(time,7.5);assert.equal(+$('#seek').max,450)
 console.log('sole vertices',soles.map(v=>v.length),'max sole error mm',soleError*1000)
 assert(soleError<.0001)
 console.log('max rig error mm',peak*1000)
 assert(peak<.001)
 process.exitCode=0
}
setTimeout(()=>{if(process.exitCode)console.error($('#loading').textContent)},500)
"""
if '--calibrate' in sys.argv:
 post=post[:post.index(' let peak=0')]+''' select(0);seek(0);frame(1);scene.updateMatrixWorld(true)
 const cloud=[[],[]],feet=frames[0].feet
 scene.traverse(mesh=>{
  if(!mesh.isSkinnedMesh)return
  for(let k=0;k<mesh.geometry.attributes.position.count;k++){
   const p=mesh.getVertexPosition(k,V()).applyMatrix4(mesh.matrixWorld)
   if(p.y>.025)continue
   const j=p.distanceTo(feet[0])<p.distanceTo(feet[1])?0:1
   const {skinIndex,skinWeight}=mesh.geometry.attributes
   let w=0
   for(let i=0;i<4;i++){
    const bone=mesh.skeleton.bones[skinIndex.getComponent(k,i)]
    if(bone.name.includes('Toe'))w+=skinWeight.getComponent(k,i)
   }
   cloud[j].push([...p.sub(feet[j]).toArray(),w].map(x=>Math.round(x*1e6)))
  }
 })
 console.log(JSON.stringify(cloud))
'''+post[post.index(' process.exitCode=0'):]
elif '--v4' in sys.argv:
 src='const CONTINUOUS=true;'+src
 post=post[:post.index(' let peak=0')]+''' scene.traverse(o=>{if(o.isSkinnedMesh)assert.equal(o.frustumCulled,false)})
 for(const motion of ['rapid','cruise','brisk']){
 $('#motion').value=motion;select(0)
 for(const key of motion==='rapid'?['auto']:['auto','reference','prototype','roll','fluid','long','vault','compact']){
  $('#policy').value=key;$('#policy').onchange()
  const heads=[]
  const skin=[]
  scene.traverse(o=>{if(o.isSkinnedMesh)skin.push(o)})
  let wouldCull=0
  if(key==='vault')assert(plan.vault)
  for(let i=0;i<=480;i++){

   seek(i/FPS);frame(2);checkSoles(frames[i])
   if(motion==='rapid'&&i%30===0){
    angle=1;resetView();frame(2)
    cam.lookAt(orbit.target);cam.updateMatrixWorld()
    const frustum=new T.Frustum().setFromProjectionMatrix(new T.Matrix4().multiplyMatrices(cam.projectionMatrix,cam.matrixWorldInverse))
    assert(frustum.containsPoint(pos(rig.Hips)))
    for(const mesh of skin){
     if(!frustum.intersectsObject(mesh))wouldCull++
     assert(!mesh.frustumCulled)
    }
   }
   if(i>=60&&i<=360)heads.push(pos(rig.Head).y)
   assert(pos(rig.RightHand).distanceTo(frames[i].pose.g.wrist)<.001)
  }
  if(motion==='rapid'){console.log('stale bounds rejected',wouldCull);assert(wouldCull>0)}
  console.log(motion,key,'sole mm',soleError*1000,'head cm',100*(Math.max(...heads)-Math.min(...heads)))
 }
 }
 assert(soleError<.0001)
'''+post[post.index(' process.exitCode=0'):]
if '--v10' in sys.argv: sys.argv.append('--v9')
if '--v9' in sys.argv: sys.argv.append('--v8')
if '--v8' in sys.argv: sys.argv.append('--v7')
if '--v7' in sys.argv:
 sole_checks=post[:post.index('function run()')]
 sys.argv.append('--v6')
if '--v6' in sys.argv: sys.argv.append('--v5')
if '--live' in sys.argv or '--v5' in sys.argv:
 src='const CONTINUOUS=true;'+src.replace("e=>$('#loading').textContent=e.message","e=>{throw e}")
 pre=pre.replace('toggle:noop','toggle:noop,add:noop').replace('remove:noop','addEventListener:noop,append:noop,remove:noop').replace('setAnimationLoop:()=>setImmediate(run)','setAnimationLoop:cb=>{drawLive=cb;setImmediate(run)}')
 pre+='Object.assign(globalThis,{document,addEventListener});let drawLive;const location=globalThis.location={hash:"#live"};'
 post='''
function run(){
 $('#brisk').onclick()
 $('#rate').onclick({target:$('#rate')})
 const speeds=[]
 let last=0,prev=0,ms=1
 for(let i=0;i<960;i++){
  ms+=[7,13,21,9][i%4]
  drawLive(ms);scene.updateMatrixWorld(true)
  const z=cam.position.z
  if(i>5)speeds.push((z-prev)*1000/(ms-last))
  assert(Number.isFinite(pos(rig.Head).y))
  last=ms;prev=z
 }
 console.log('half-speed camera m/s',Math.min(...speeds),Math.max(...speeds))
 assert(speeds.every(v=>Math.abs(v-.875)<1e-7))
 $('#pause').onclick();drawLive(ms+20)
 const head=pos(rig.Head)
 drawLive(ms+55)
 assert(head.distanceTo(pos(rig.Head))<1e-8)
 process.exitCode=0
}
'''
if '--v5' in sys.argv:
 src='const PURSUIT=true;'+src
 if '--v7' in sys.argv: src='const WHOLE=true;'+src
 if '--v6' in sys.argv: src='const EMBODIED=true;'+src
 pre=pre.replace('addEventListener:noop,append:noop','insertAdjacentHTML:noop,addEventListener:noop,append:noop')
 post=post.replace('assert(speeds.every(v=>Math.abs(v-.875)<1e-7))', '''assert(speeds.slice(-120).every(v=>Math.abs(v-.875)<1e-5))
 $('#pull').onclick()
 for(let i=0;i<880;i++){ms+=15;drawLive(ms)}
 assert($('#miss').textContent==='已触及')
 $('#brisk').onclick()
 $('#trialResult').innerHTML=''
 // No physics tick between the click and this render on high-refresh displays.
 drawLive(ms)
 assert($('#trialResult').hidden)
 $('#pause').onclick()
 ms+=20;drawLive(ms)
 assert($('#trialResult').hidden)
 $('#pause').onclick()
 for(let i=0;i<850;i++){ms+=15;drawLive(ms)}
 assert(!$('#trialResult').hidden&&$('#trialResult').innerHTML.includes('已停稳'))
 $('#brisk').onclick()
 ms+=20;drawLive(ms)
 assert($('#trialResult').hidden)''')
if '--v7' in sys.argv:
 post=post.replace("assert($('#miss').textContent==='已触及')","assert($('#miss').textContent!=='已触及')")
 src=src.replace('function apply(p){','function applyPose(p){')
 post=post.replace("assert(!$('#trialResult').hidden",'''assert($('#phase').textContent.includes('已触及'))
 assert(!$('#trialResult').hidden''')
 post=post.replace('process.exitCode=0', '''$('#walkTask').onclick()
 $('#pull').onclick()
 for(let i=0;i<900;i++){ms+=15;drawLive(ms)}
 assert.equal($('#miss').textContent,'已到达')
 assert.equal(ball.visible,false)
 $('#touchTask').onclick()
 for(let i=0;i<180;i++){ms+=15;drawLive(ms)}
 assert(ball.visible&&$('#phase').textContent.includes('放松'))
 process.exitCode=0''')
 post=sole_checks+'''
let sampled=0
function apply(p){
 applyPose(p)
 if(sampled++%12)return
 // The solved shoulder origin must include the same clavicle turn
 // that the mesh sees, on both the reaching and the free side.
 assert(pos(rig.LeftArm).distanceTo(p.freeOrigin)<1e-5)
 assert(pos(rig.RightArm).distanceTo(p.t.origins[0])<1e-5)
 const feet=[pos(rig.RightFoot),pos(rig.LeftFoot)]
 for(const [j,foot] of feet.entries()){
  const predicted=p.t.origins[j+1].clone().add(p.chains[j+1].end)
  assert(foot.distanceTo(predicted)<1e-5)
 }
 checkSoles({feet,angles:p.angles,toes:p.toes})
}
'''+post.replace('process.exitCode=0', '''console.log('skin error mm',soleError*1000,'poses',sampled)
 assert(sampled>100&&soleError<.0001)
 process.exitCode=0''')
if '--v8' in sys.argv:
 src='const GRASP=true;'+src
 grip_checks=''' console.log('attachment',offset,heldFrames,'drift mm',drift*1000)
 assert(heldFrames>100&&drift<1e-6)
 assert($('#phase').textContent.includes('持稳'))
 for(const finger of ['Thumb','Index','Middle','Ring','Pinky']){
  const dist=[1,2,3,4].map(i=>Math.round(1000*pos(rig['RightHand'+finger+i]).distanceTo(ball.position)))
  console.log(finger,dist)
 }
 const nearest={}
 scene.traverse(mesh=>{
  if(!mesh.isSkinnedMesh)return
  const {skinIndex,skinWeight}=mesh.geometry.attributes
  for(let i=0;i<skinIndex.count;i++){
   const j=[0,1,2,3].find(j=>skinWeight.getComponent(i,j)>.45)
   if(j==null)continue
   const bone=mesh.skeleton.bones[skinIndex.getComponent(i,j)].name
   if(!bone.includes('RightHand'))continue
   const p=mesh.getVertexPosition(i,V()).applyMatrix4(mesh.matrixWorld)
   const key=bone.replace('mixamorigRightHand','').replace(/[0-9]/g,'')||'palm'
   nearest[key]=Math.min(nearest[key]??Infinity,Math.round(1000*(p.distanceTo(ball.position)-R)))
  }
 })
 console.log('finger surface gap mm',nearest)
 assert.equal(Object.keys(nearest).length,6)
 assert(Object.values(nearest).every(gap=>Math.abs(gap)<=4))
'''
 post=post.replace("function run(){",'''function run(){
 let clock=1,heldFrames=0,offset,drift=0
 for(let i=0;i<440;i++){
  drawLive(clock+=[7,11,21,18][i%4])
  scene.updateMatrixWorld(true)
  if($('#miss').textContent!=='已抓住'){
   assert(Math.abs(ball.position.z-4.54)<1e-6)
   continue
  }
  const rel=ball.position.clone().sub(pos(rig.RightHand)).applyQuaternion(rot(rig.RightHand).invert())
  if(++heldFrames<3)continue
  offset??=rel
  drift=Math.max(drift,rel.distanceTo(offset))
 }
'''+grip_checks+''' $('#brisk').onclick()
 for(let i=0;i<160;i++)drawLive(clock+=13)
 assert($('#phase').textContent.includes('持稳'))
 $('#pull').onclick()
 drawLive(clock+=16)
 assert.notEqual($('#miss').textContent,'已抓住')
 $('#touchTask').onclick()
 ''')
if '--v9' in sys.argv:
 src='const ROUTE=true;'+src.replace('target:V(),update(){}','target:V(),update(){cam.lookAt(this.target);cam.updateMatrixWorld(true)}')
 pre=pre.replace("const ResizeObserver=", """document.querySelector('header').clientHeight=90
 document.querySelector('#tools').clientHeight=245
 const ResizeObserver=""")
 post=post[:post.index("function run(){")]+'''
function run(){
 let clock=1,heldFrames=0,offset,drift=0,airFrames=0,peak=0
 const step=()=>{drawLive(clock+=15);scene.updateMatrixWorld(true)}
 const advance=n=>{for(let i=0;i<n;i++)step()}
 const attached=()=>ball.position.clone().sub(pos(rig.RightHand)).applyQuaternion(rot(rig.RightHand).invert())
 const inView=point=>{
  const p=point.clone().project(cam)
  assert(Math.abs(p.x)<1&&Math.abs(p.y)<1&&Math.abs(p.z)<1)
 }
 const speed=()=>parseFloat($('#pace').textContent)
 const phase=()=>$('#phase').textContent
 // The default goal is a stationary object, 18 m ahead. Check attachment
 // against rendered bones, including high-refresh frames between ticks.
 for(let i=0;i<920;i++){
  drawLive(clock+=[7,11,21,18][i%4])
  scene.updateMatrixWorld(true)
  peak=Math.max(peak,speed())
  if(phase().includes('腾空')){
   airFrames++
   assert(!pressure.visible&&!pads.some(o=>o.visible))
  }
  inView(pos(rig.Head))
  if($('#miss').textContent!=='已抓住'){
   assert(Math.abs(ball.position.z-18.04)<1e-6)
   continue
  }
  inView(ball.position)
  const rel=attached()
  if(++heldFrames<3)continue
  offset??=rel
  drift=Math.max(drift,rel.distanceTo(offset))
 }
 console.log('run and catch',peak,'m/s',airFrames,'frames in flight')
 assert(peak>3.5&&airFrames>40)
 '''+grip_checks+'''
 // Changing tasks keeps this body, its momentum and the carried ball.
 const hip=pos(rig.Hips)
 $('#walkTask').onclick()
 step()
 assert(hip.distanceTo(pos(rig.Hips))<.05&&ball.visible&&spot.visible)
 const waypoint=spot.position.clone()
 for(let i=0;i<200;i++){
  step()
  inView(ball.position)
  assert(ball.visible&&attached().distanceTo(offset)<1e-6)
  assert(spot.position.distanceTo(waypoint)<1e-6)
 }
 assert(speed()>2.5)
 $('#distance').oninput({target:{value:'22'}})
 $('#home').onclick()
 peak=0
 for(let i=0;i<800;i++){
  step()
  peak=Math.max(peak,speed())
  inView(pos(rig.Head))
 }
 assert(peak>3.6&&!ball.visible)
 assert.equal($('#miss').textContent,'已到达')
 let lowest=1,pressureError=0
 for(const [i,pace] of [[0,.8],[1,1.25],[2,1.75],[3,2.6],[4,4.4],[5,6.5],[2,1.75],[0,.8]]){
  const before=pos(rig.Hips)
  $('#pace'+i).onclick()
  drawLive(clock+=12)
  assert(before.distanceTo(pos(rig.Hips))<.12)
  let maxBend=0,maxThigh=0
  const frames=i===5?310:225
  for(let k=0;k<frames;k++){
   drawLive(clock+=15)
   if(i<3)continue
   scene.updateMatrixWorld(true)
   let nearest=Infinity
   for(const [j,side] of sides.entries()){
    const ankle=pos(rig[side+'Foot']),knee=pos(rig[side+'Leg'])
    const thigh=knee.clone().sub(pos(rig[side+'UpLeg']))
    nearest=Math.min(nearest,ankle.distanceTo(pressure.position))
    for(const {mesh,k} of soles[j]){
     lowest=Math.min(lowest,mesh.getVertexPosition(k,V()).applyMatrix4(mesh.matrixWorld).y)
    }
    if(k>frames-58){
     maxBend=Math.max(maxBend,thigh.angleTo(ankle.sub(knee))*180/Math.PI)
     maxThigh=Math.max(maxThigh,Math.atan2(thigh.z,-thigh.y)*180/Math.PI)
    }
    for(const bone of ['Hand','Foot','Head']){
     const point=pos(rig[bone==='Head'?bone:side+bone]).project(cam)
     assert(Math.abs(point.x)<1&&Math.abs(point.y)<1)
    }
   }
   // In double support the resultant may lie between the shoes.
   if(pressure.visible&&pads.some(p=>p.material.opacity<1e-5))pressureError=Math.max(pressureError,nearest)
  }
  assert(Math.abs(parseFloat($('#pace').textContent)-pace)<.08)
  if(i>=3){
   console.log('rig',pace,'peak knee / thigh',maxBend,maxThigh)
   const [knee,thigh]=[[93,41],[120,50],[137,61]][i-3]
   assert(Math.abs(maxBend-knee)<8&&Math.abs(maxThigh-thigh)<8)
   const hip=pos(rig.Hips)
   $('#nextFrame').onclick()
   drawLive(clock+=19)
   const next=pos(rig.Hips)
   assert($('#phase').textContent.includes('已暂停')&&next.z>hip.z)
   drawLive(clock+=80)
   assert(next.distanceTo(pos(rig.Hips))<1e-7)
   $('#pause').onclick()
  }
 }
 console.log('interpolated minimum sole height mm',lowest*1000,'pressure to nearest ankle m',pressureError)
 assert(lowest>-.00001&&pressureError<.28)
 $('#brisk').onclick()
 for(let i=0;i<255;i++)drawLive(clock+=15)
 assert.equal($('#miss').textContent,'已到达')
 $('#distance').oninput({target:{value:'4.5'}})
 $('#touchTask').onclick()
 advance(500)
 assert(ball.visible&&phase().includes('已触及 · 放松'))
 $('#pull').onclick()
 step()
 assert.notEqual($('#miss').textContent,'已触及')
 advance(60)
 const pending=ball.position.clone()
 for(const kind of ['graspTask','touchTask']){
  const before=pos(rig.Hips),speedBefore=speed()
  $('#'+kind).onclick()
  step()
  assert(ball.position.distanceTo(pending)<1e-6)
  assert(before.distanceTo(pos(rig.Hips))<.06&&Math.abs(speed()-speedBefore)<.12)
 }
 advance(500)
 assert(phase().includes('已触及 · 放松'))
 $('#graspTask').onclick()
 advance(240)
 assert(phase().includes('持稳')&&!spot.visible)
 for(const [id,frames] of [['nearGrab',200],['quickGrab',400],['turnGrab',950],['sprintStop',660]]){
  $('#'+id).onclick()
  let pivoted=false,peak=0
  for(let i=0;i<frames;i++){
   step()
   pivoted||=phase().includes('前掌转向')
   peak=Math.max(peak,speed())
   inView(pos(rig.Head))
   if($('#miss').textContent==='已抓住')inView(ball.position)
  }
  const result=$('#balanceReadout').textContent
  console.log(id,phase(),result)
  assert(speed()<.03&&!$('#pushHard').disabled)
  if(id==='turnGrab')assert(pivoted)
  if(id==='sprintStop'){
   assert.equal($('#miss').textContent,'已到达')
   assert(peak>6.4&&result.includes('制动'))
  }else assert(phase().includes('持稳')&&ball.visible)
 }
 for(const id of ['back','pushHard']){
  $('#'+id).onclick()
  advance(3)
  assert(speed()>.015)
  advance(260)
  assert(speed()<.03&&!$('#back').disabled)
 }
 console.log('skin error mm',soleError*1000,'poses',sampled)
 assert(sampled>100&&soleError<.0001)
 process.exitCode=0
}
'''
if '--v10' in sys.argv:
 src='const TURNING=true;'+src
 post=post[:post.index("function run(){")]+Path('experiments/turn-rig.js').read_text('utf8')
with tempfile.TemporaryDirectory() as root:
 p=Path(root)/'ui.cjs'
 subprocess.run(['build-tools/package/esbuild.exe','--loader=js','--bundle','--platform=node','--alias:three=./build-tools/package/build/three.module.js','--outfile='+str(p)],input=(pre+src+post).encode(),check=True)
 if '--calibrate' in sys.argv:
  import json
  cloud=json.loads(subprocess.check_output(['node',p]))
  Path('src/sole.json').write_text(json.dumps(cloud,separators=(',',':')),'utf8')
 else:
  subprocess.run(['node',p],check=True)
