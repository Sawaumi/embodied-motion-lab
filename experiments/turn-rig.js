// Loaded by check_rig.py with the actual Xbot skin and the live page's
// solver, camera, interpolation and controls. Only drawing APIs are stubbed.
function run(){
 let clock=1,frames=0,air=0,low=1,highestSupport=0,maxSpin=0
 const azimuth=bone=>{
  const v=V(0,0,1).applyQuaternion(rot(bone))
  return Math.atan2(v.x,v.z)
 }
 const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a))
 const speed=()=>parseFloat($('#pace').textContent)
 const press=id=>$('#'+id).onclick()
 const frame=()=>{
  drawLive(clock+=[11,21,9,16,19][frames++%5])
  scene.updateMatrixWorld(true)
  assert(!ball.visible&&Number.isFinite(speed()))
  for(const bone of ['Head','LeftFoot','RightFoot','LeftHand','RightHand']){
   const point=pos(rig[bone]).project(cam)
   assert(Math.abs(point.x)<1&&Math.abs(point.y)<1&&Math.abs(point.z)<1,bone+' left the frame')
  }
  if(frames%3===1){
   let support=Infinity
   for(const vertices of soles)for(const {mesh,k} of vertices){
    const y=mesh.getVertexPosition(k,V()).applyMatrix4(mesh.matrixWorld).y
    low=Math.min(low,y)
    support=Math.min(support,y)
   }
   // A final running flight can outlast the braking impulse. Check
   // support against real contact, independent of horizontal speed.
   if(pressure.visible)highestSupport=Math.max(highestSupport,support)
   else{
    assert(/腾空|着地/.test($('#phase').textContent))
    if(support>.0005)air++
   }
  }
 }
 const advance=n=>{for(let i=0;i<n;i++)frame()}
 frame()
 press('repeat')
 for(const [id,a] of [['shuttle',180],['corner',90],['place',180],['flank',90],['halt',0]]){
  press(id)
  frame()
  const start=azimuth(rig.Hips),base=pos(rig.Hips)
  let previous=start,head,chest,hips,maxShift=0
  for(let i=0;i<445;i++){
   frame()
   const turn=azimuth(rig.Hips)
   maxSpin=Math.max(maxSpin,Math.abs(wrap(turn-previous)))
   previous=turn
   if(id==='place'){
    if(Math.abs(wrap(azimuth(rig.Head)-start))>.07)head??=i
    if(Math.abs(wrap(azimuth(rig.Spine2)-start))>.07)chest??=i
    if(Math.abs(wrap(turn-start))>.07)hips??=i
    maxShift=Math.max(maxShift,pos(rig.Hips).sub(base).setY(0).length())
   }
  }
  const result=Math.abs(wrap(previous-start))*180/Math.PI
  const count=parseInt($('#footfalls').textContent)
  console.log(id,'angle',result.toFixed(1),'landings',count,'time',$('#elapsed').textContent)
  assert(speed()<.02&&$('#phase').textContent.includes('站稳'),id+' did not finish')
  assert(Math.abs(result-a)<20&&count>=1&&count<=3,id+' extra turn or footfall')
  if(id==='place'){
   assert(head<chest&&chest<hips)
   assert(maxShift>.02&&maxShift<.14&&base.distanceTo(pos(rig.Hips))<.03)
  }
 }
 press('brisk')
 advance(110)
 const before=pos(rig.Hips)
 press('rightTurn')
 frame()
 assert(before.distanceTo(pos(rig.Hips))<.07&&speed()>1)
 press('nextFrame')
 frame()
 const paused=pos(rig.Hips)
 advance(7)
 assert(paused.distanceTo(pos(rig.Hips))<1e-7&&$('#phase').textContent.includes('暂停'))
 press('nextFrame')
 frame()
 assert(paused.distanceTo(pos(rig.Hips))>.001)
 press('pause')
 advance(150)
 press('stopNow')
 advance(175)
 assert(speed()<.02)
 // Observe successive commands on the same body. A sprint can use
 // the burst reserve on its first lap and never reach that speed again.
 press('repeat')
 for(const [pace,n,minTurns] of [[1.75,1050,5],[6.5,1920,3]]){
  $('#runSpeed').oninput({target:{value:String(pace)}})
  press('shuttle')
  let last=0,turns=0,peak=0,angle,count
  const contacts=[]
  for(let i=0;i<n;i++){
   frame()
   const elapsed=parseFloat($('#elapsed').textContent)||0
   peak=Math.max(peak,speed())
   if(last===0&&elapsed>0||elapsed<last){
    if(turns)contacts.push(count)
    turns++
    if(angle!=null&&pace<2)assert(Math.abs(wrap(azimuth(rig.Hips)-angle))>2.55)
    angle=azimuth(rig.Hips)
   }
   count=parseInt($('#footfalls').textContent)
   last=elapsed
  }
  console.log('shuttle',pace,'peak speed',peak,'turns',turns,'landings',contacts.join('/'))
  assert(turns>=minTurns&&peak>pace*.95)
  if(pace<2)assert.equal(air,0)
  else assert(air>10)
  if(pace<2)assert(contacts.length>=minTurns-1&&contacts.every(v=>v>0&&v<=3))
 }
 console.log('skin error mm',soleError*1000,'poses',sampled,'min / support mm',low*1000,highestSupport*1000,'max frame rotation',maxSpin)
 assert(sampled>100&&soleError<.0001&&low>-.0001&&highestSupport<.0005&&maxSpin<.25)
 process.exitCode=0
}
