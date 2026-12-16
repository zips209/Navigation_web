'use strict';
const $ = id => document.getElementById(id);
let state = null, token = '', busy = false, connected = false, cloud = {map:[],live:[],version:-1};
let waypoints = [], selection = null, picking = null, view3d = false, follow = false;
let libraryView = null, libraryCloud = null, selectionKind = null;
let demoView = false;
let demoSweep = null;
let demoEndDraft = null;
let localizationFeedback = null;
let routeMap = null, loadedRouteId = null;
const camera = {x:0,y:0,z:0,scale:28,angle:-.65,tilt:.72};
const viz = {heightColor:true,showMap:true,showLive:true,liveBoost:false,showGrid:true,showTrajectory:true,showFootprint:true,pointSize:2.2,robotRadius:0.36};
let hoverWorld = null;
let inspectedPoint = null;
let poseTarget = null, poseDisplay = null, poseAnimId = 0, poseLastTime = 0;
let streamActive = false, cloudLoading = false;
const canvas = $('map'), ctx = canvas.getContext('2d');
const glCanvas = $('map-gl');
const modes = {idle:'空闲',mapping:'建图中',localizing:'重定位中',ready:'定位就绪',navigating:'导航中',paused:'导航已暂停',error:'需要检查'};
function notice(message, error=false){localizationFeedback=null;$('notice').textContent=message;$('notice').classList.toggle('error',error);}
function needsRelocalization(){
  const runtime=state?.runtime;
  return runtime?.current_mode==='localizing' && !runtime.localized &&
    ['3D localization fix was lost','3D localization status is stale'].includes(runtime.last_error);
}
function updateLocalizationFeedback(){
  const localized=state.localized_map && state.runtime?.current_mode==='navigation' && state.runtime.localized;
  if(localized && (demoView || state.localized_map===localizationFeedback?.mapId) &&
     (picking==='location'||selectionKind==='location')){
    selection=null;selectionKind=null;picking=null;drag=null;setDimension();
  }
  if(!localizationFeedback||!connected||!state?.bridge)return;
  if(state.map!==localizationFeedback.mapId||state.runtime?.transition_id!==localizationFeedback.transitionId){notice('定位地图已切换，请查看当前定位状态。');return;}
  if((state.error&&!needsRelocalization())||state.mode==='error'){notice(state.error||'重定位未成功，请重新标记机器人位置与朝向。',true);return;}
  if(localized && state.localized_map===localizationFeedback.mapId){
    notice(demoView?'定位成功，可以扫描小桌。':'定位成功，当前定位有效。请标记目标点或加载路线后开始执行。');
  }else if(state.runtime?.desired_mode!=='navigation'){notice('定位流程已结束，请查看当前服务状态。');}
}
function renderHeader(){
  const pending=busy||state?.services_starting;
  const estop=!!state?.estop_active;
  const outcome=estop?'error':pending?'pending':(!connected||state?.error)?'error':(state?.mode==='ready'?'success':'');
  let label=modes[state?.mode]||'等待状态';
  if(!connected)label='连接中断';
  else if(!state?.bridge)label='后台未连接';
  else if(estop)label=state.pause_confirmed?'导航任务已停止':'导航暂停待核实';
  else if(state.control?.signal_loss)label='速度断流 · 等待人工确认';
  else if(state.control?.manual&&(state.goal||state.task))label='手柄接管';
  else if(pending)label='操作处理中…';
  $('mode').textContent=label;
  $('mode').dataset.outcome=outcome;
  $('led').dataset.outcome=outcome;
  $('led').classList.toggle('good',connected&&state?.bridge&&!state?.error&&!pending&&!estop);
}
async function request(path, options={}){const response=await fetch(path,{cache:'no-store',...options});const data=await response.json();if(!response.ok)throw Error(data.error||response.statusText);return data;}
async function loadCloud(){
  const previous=cloud;
  const update=await request('/api/cloud?map_version='+encodeURIComponent(previous.map_version??''));
  return {...update,map:update.map??previous.map};
}
async function command(op, args={}){
  if(busy)return false;busy=true;renderControls();
  renderHeader();
  if(op==='stop_services')notice('正在关闭服务…');
  try {if(!token)token=(await request('/api/session')).token;state=await request('/api/command',{method:'POST',headers:{'Content-Type':'application/json','X-CSRF-Token':token},body:JSON.stringify({op,...args})});notice(({stop_services:'停止请求已提交，请等待后台状态更新。',relocate:'正在重定位，请等待反馈。',navigate:'目标已提交，请等待导航反馈。',demo_plan:'已匹配小桌，已显示桌前目标。',demo_navigate:'已确认桌前目标，到达后切换姿态，跳过抓取并继续搬运流程。',pause:'暂停请求已提交。',resume:'恢复导航请求已提交。',cancel:'结束请求已提交。',start_mapping:'建图请求已提交。',save_mapping:'地图已保存。',save_route:'路线已保存。',clear_estop:'急停锁存已解除，可重新开始导航。'})[op]||'操作完成。');if(op==='relocate')localizationFeedback={mapId:state.map,transitionId:state.runtime?.transition_id};render();return true;}
  catch(e){notice(e.message,true);return false;}
  finally{busy=false;renderControls();renderHeader();}
}
async function triggerEstop(){
  const label='■ 正在急停…';
  for(const id of ['pause','estop-float']){const b=$(id);if(b)b.textContent=label;}
  notice('正在请求暂停导航…');
  try{
    if(!token)token=(await request('/api/session')).token;
    state=await request('/api/estop',{method:'POST',headers:{'Content-Type':'application/json','X-CSRF-Token':token},body:'{}'});
    notice('导航暂停已请求，请查看各任务反馈。');
    render();
  }catch(e){
    notice('急停请求异常：'+e.message,true);
    renderControls();
  }
}
function inputPose(){if(!selection)throw Error('请先在地图上拖出箭头');return {...selection};}
function fillPose(p){
  if(picking==='demo-end')demoEndDraft=p;
  else {selection=p;selectionKind=p?(picking==='location'?'location':'goal'):null;}
  renderControls();draw();
}
function isMulti(){return $('navigation-type').value==='multi';}
function savedRoutes(){return state?.maps?.find(m=>m.id===state.map)?.routes||[];}
function nextRouteName(){const names=new Set(savedRoutes().map(r=>r.name));let n=1;while(names.has('路线'+n))n++;return '路线'+n;}
function updatingRoute(){return savedRoutes().find(r=>r.id===loadedRouteId&&r.name===$('route-name').value.trim());}
function newRoute(){
  waypoints=[];selection=null;selectionKind=null;picking=null;loadedRouteId=null;
  $('route-name').value=nextRouteName();$('saved-routes').value='';
  routeRender();setDimension();renderControls();
}
function renderSavedRoutes(){
  if(routeMap!==state.map){routeMap=state.map;demoEndDraft=null;newRoute();}
  const routes=savedRoutes(), signature=JSON.stringify([state.map,routes.map(r=>[r.id,r.name,r.items.length])]);
  if($('saved-routes').dataset.signature!==signature){
    const old=$('saved-routes').value, placeholder=document.createElement('option');
    placeholder.value='';placeholder.textContent=routes.length?'选择已保存路线':'暂无路线';
    $('saved-routes').replaceChildren(placeholder);
    for(const r of routes){const option=document.createElement('option');option.value=r.id;option.textContent=`${r.name}（${r.items.length}个点）`;$('saved-routes').append(option);}
    $('saved-routes').value=routes.some(r=>r.id===old)?old:'';
    $('saved-routes').dataset.signature=signature;
  }
}
function executionBlockReason(){
  if(libraryView)return '当前为地图库预览，请先返回实时视图';
  if(!connected)return '网页连接中断';
  if(busy||state?.services_starting)return '正在处理上一项操作';
  if(!state?.bridge)return '请等待机器人后台连接';
  if(state?.estop_active)return '导航急停已锁存，请先点击「恢复导航」或「解除急停」';
  if(state.mode==='mapping')return '正在建图，请先结束并保存地图，再加载地图进行定位。';
  if(!state?.map)return '请先加载地图';
  if(needsRelocalization())return '定位丢失，请在当前地图标记机器人实际位置和朝向，然后点击重定位。';
  if(state.mode==='localizing')return '正在重定位，请等待定位反馈';
  if(state.mode==='paused'&&state.control?.signal_loss)return (state.control.signal_loss==='remote'?'手柄':'网关')+'速度断流，主控已归零；恢复导航需重新确认';
  if(state.control?.manual&&state.mode==='paused')return state.control.stick_active?'手柄正在控制；松开手柄后可恢复导航':'手柄已接管，松杆后保持停止；点击恢复导航继续任务';
  if(state.mode==='navigating')return '路线正在执行';
  if(state.mode==='paused')return state.task?.status==='interrupted'?'任务已中断且暂停请求已确认，可点击结束执行清除本次任务':'路线已暂停，请点击恢复导航';
  if(state.mode==='error'&&state.runtime?.last_error==='3D localization fix was lost')return '定位已丢失。请重新加载现场地图，再标记机器人位置和朝向进行重定位。';
  if(state.mode==='error')return state.error||'当前状态异常，请重新定位';
  if(state.localized_map!==state.map)return '所选地图尚未定位，请先重定位';
  if(state.mode!=='ready')return '正在等待所选地图的定位就绪状态';
  if(state.control?.stick_active)return '手柄正在控制，请先松开手柄再开始执行';
  if(isMulti()?!waypoints.length:!selection||selectionKind!=='goal')return isMulti()?'请标记路线点或加载路线':'请标记目标点：按住位置并拖出朝向箭头';
  return '';
}
function renderControls(){
  const enabled=connected&&!busy&&!state?.services_starting&&!libraryView, control=enabled&&state?.bridge, mode=state?.mode;
  const active=!!state?.goal||['mapping','navigating','paused'].includes(mode);
  const executing=!!state?.goal||['navigating','paused'].includes(mode);
  $('stop-services').disabled=!enabled||!state?.bridge||mode==='idle'||mode==='mapping';
  $('select-map').disabled=!enabled||active||!$('maps').value;
  $('mapping').disabled=!control||!['idle','ready'].includes(mode);
  $('save-map').disabled=!control||mode!=='mapping';
  const canRelocate=needsRelocalization()||(['localizing','ready','error'].includes(mode)&&!state?.goal);
  $('relocate').disabled=!control||!state?.map||!canRelocate||!selection||selectionKind!=='location';
  const fresh=!!state?.localized_map;
  const blocked=executionBlockReason();
  $('execute').disabled=!!blocked;$('execute').title=blocked;
  const estop=!!state?.estop_active;
  let hint=blocked;
  if(!hint&&state.control?.signal_loss)hint='速度断流已锁存；点击开始执行将确认新目标并恢复导航。';
  if(!hint)hint=state.gait?.name==='com.bxi.basic_actions/normal'?'定位与正常步态就绪。':'定位就绪；请核对主控步态。';
  $('navigation-hint').textContent=hint;
  $('navigation-hint').classList.toggle('ready',!blocked);
  $('navigation-hint').classList.toggle('estop',estop);
  const clearEstop=$('clear-estop');if(clearEstop){clearEstop.hidden=!estop;clearEstop.disabled=!enabled;}
  const estopText=estop?'■ 再次请求暂停':'■ 导航急停';
  for(const id of ['pause','estop-float']){
    const b=$(id);
    if(b){b.textContent=estopText;b.classList.toggle('active',estop);}
  }
  const dock=typeof document!=='undefined'&&document.querySelector?document.querySelector('.execution-dock'):null;
  if(dock)dock.classList.toggle('estop-latched',estop);
  $('pick-location').disabled=!enabled||!state?.map||(active&&!needsRelocalization());
  for(const id of ['pick-goal','pick-route'])$(id).disabled=!enabled||executing;
  $('navigation-type').disabled=!enabled||executing;
  $('save-waypoints').disabled=!enabled||!state?.map||!$('route-name').value.trim()||(isMulti()?!waypoints.length:!selection||selectionKind!=='goal');
  $('save-waypoints').textContent=updatingRoute()?'更新路线':'保存路线';
  $('load-waypoints').disabled=!enabled||!state?.map||active||!$('saved-routes').value;
  $('saved-routes').disabled=!enabled||!state?.map||active||!savedRoutes().length;
  $('route-name').disabled=!enabled||!state?.map;
  $('clear-waypoints').disabled=!enabled||executing;
  $('pick-goal').hidden=isMulti();$('pick-route').hidden=!isMulti();$('stop-picking').hidden=picking!=='route';
  $('waypoints').hidden=!isMulti();
  if(!isMulti())$('route-summary').textContent=selectionKind==='goal'?'已标记 1 个目标点':'尚未标记目标点';
  const poseReady=selectionKind!=='location'&&state?.localized_map===state?.map&&!!state?.localized_map;
  $('pose-summary').textContent=selectionKind==='location'?'位置与朝向已标记，请点击重定位。':poseReady?'当前定位有效，可标记导航目标。':'尚未标记机器人位置';
  $('pose-summary').classList.toggle('ready',poseReady);
  for(const [id,kind] of [['pick-location','location'],['pick-goal','goal'],['pick-route','route']])$(id).classList.toggle('selected',picking===kind);
  $('gesture').textContent = picking ? '左键拖出朝向 · 右键拖动平移 · 滚轮缩放 · Esc 结束标记'
    : '左键点选关注点，拖动环绕 · 中键拖动绕坐标原点旋转 · 右键拖动平移 · 滚轮缩放';
  if(typeof renderDemoControls==='function')renderDemoControls();
  $('pause').disabled=false;
  $('resume').disabled=!control||mode!=='paused'||!fresh||!!state?.control?.stick_active;
  $('resume').title=state?.control?.stick_active?'请先松开手柄':'';
  $('cancel').disabled=!control||(!state?.goal&&!['navigating','paused'].includes(mode));
}
function setPoseTarget(p){
  if(!p){poseTarget=null;poseDisplay=null;if(poseAnimId){cancelAnimationFrame(poseAnimId);poseAnimId=0;}draw();return;}
  const next={x:p.x,y:p.y,z:p.z||0,yaw:p.yaw||0};
  if(!poseDisplay||Math.hypot(next.x-poseDisplay.x,next.y-poseDisplay.y)>1.5){
    poseTarget=next;poseDisplay={...next};
    if(follow){camera.x=poseDisplay.x;camera.y=poseDisplay.y;camera.z=poseDisplay.z||0;}
    draw();return;
  }
  poseTarget=next;
  if(!poseAnimId){poseLastTime=performance.now();poseAnimId=requestAnimationFrame(tickPose);}
}
function tickPose(now){
  poseAnimId=0;
  if(!poseTarget||!poseDisplay)return;
  const dt=Math.min(0.1,Math.max(0.001,(now-poseLastTime)/1000));
  poseLastTime=now;
  const alpha=1-Math.exp(-dt/0.085);
  const dx=poseTarget.x-poseDisplay.x,dy=poseTarget.y-poseDisplay.y,dz=(poseTarget.z||0)-(poseDisplay.z||0);
  const dyaw=Math.atan2(Math.sin(poseTarget.yaw-poseDisplay.yaw),Math.cos(poseTarget.yaw-poseDisplay.yaw));
  if(Math.hypot(dx,dy)<0.002&&Math.abs(dz)<0.002&&Math.abs(dyaw)<0.002){
    poseDisplay={...poseTarget};
  }else{
    poseDisplay={x:poseDisplay.x+dx*alpha,y:poseDisplay.y+dy*alpha,z:(poseDisplay.z||0)+dz*alpha,yaw:poseDisplay.yaw+dyaw*alpha};
    poseAnimId=requestAnimationFrame(tickPose);
  }
  if(follow){camera.x=poseDisplay.x;camera.y=poseDisplay.y;camera.z=poseDisplay.z||0;}
  draw();
}
async function syncCloud(){
  if(cloudLoading||libraryView)return;
  cloudLoading=true;
  try{
    cloud=await loadCloud();
    if(!libraryView){
      $('cloud-count').textContent=`地图 ${cloud.map.length.toLocaleString()} · 实时 ${cloud.live.length.toLocaleString()} 点`;
      $('empty').hidden=!!(cloud.map.length+cloud.live.length);
      $('empty').style.display=$('empty').hidden?'none':'flex';
      draw();
    }
  }catch(e){}
  finally{cloudLoading=false;}
}
function startMotionStream(){
  if(typeof EventSource!=='function')return;
  const es=new EventSource('/api/stream');
  es.onopen=()=>{streamActive=true;};
  es.onerror=()=>{streamActive=false;};
  es.onmessage=e=>{
    streamActive=true;
    if(!state)return;
    let data;try{data=JSON.parse(e.data);}catch(err){return;}
    state.pose=data.pose;state.pose_age=data.pose_age;state.ws_connected=data.ws_connected;
    if(typeof data.estop_active==='boolean'&&state.estop_active!==data.estop_active){
      state.estop_active=data.estop_active;renderControls();
    }
    if(Array.isArray(data.planned_path))state.planned_path=data.planned_path;
    if(data.trajectory_len===0){state.trajectory=[];}
    else if(data.trajectory_tail){
      const traj=state.trajectory||(state.trajectory=[]),last=traj[traj.length-1],tail=data.trajectory_tail;
      if(!last||last[0]!==tail[0]||last[1]!==tail[1]){traj.push(tail);if(traj.length>3000)traj.shift();}
    }
    $('position').textContent=state.pose?`${state.pose.x.toFixed(2)}, ${state.pose.y.toFixed(2)} m`:'—';
    $('age').textContent=state.pose_age!=null?`${state.pose_age.toFixed(1)} s`:'—';
    setPoseTarget(state.pose);
    if(!libraryView&&data.cloud_version!==cloud.version){state.cloud_version=data.cloud_version;syncCloud();}
    draw();
  };
}
function render(){
  if(!state)return;
  updateLocalizationFeedback();
  renderSavedRoutes();
  renderHeader();
  $('connection').textContent=state.bridge?(state.ws_connected?'接口与实时数据已连接':'接口已连接 · 等待实时数据'):'机器人后台未连接';
  const signature=JSON.stringify(state.maps.map(m=>[m.id,m.name,m.available]));
  if($('maps').dataset.signature!==signature){const old=$('maps').value;$('maps').replaceChildren();for(const m of state.maps){const option=document.createElement('option');option.value=m.id;option.textContent=m.name+(m.available===false?'（不可用）':'');$('maps').append(option);}if(!state.maps.length){const option=document.createElement('option');option.textContent='暂无地图';option.value='';$('maps').append(option);}else if(state.maps.some(m=>m.id===old))$('maps').value=old;else if(state.map)$('maps').value=state.map;$('maps').dataset.signature=signature;}
  const map=state.maps.find(m=>m.id===state.map);$('map-title').textContent=map?map.name:state.mode==='mapping'?'建图中':'地图视图';
  $('map-detail').textContent=state.mode==='mapping'?'正在新建地图，保存后可加载定位。':map?`已加载：${map.name}`:'请选择地图';
  const fresh=!!state.localized_map;
  $('localization').textContent=state.mode==='mapping'?'建图中':state.localized_map&&fresh?'定位有效':needsRelocalization()?'定位丢失，需重定位':state.mode==='localizing'?'定位中':state.pose?'定位待确认':'待定位';
  const gait=state.gait, name=gait?.name.split('/').pop();
  const gaitNames={normal:'正常步态',zero_torque:'零力矩',imu_protection:'IMU 保护',pd_brake:'阻尼制动',deployment:'模型控制'};
  $('gait').textContent=gait?(gaitNames[name]||name)+(gait.in_transition?' · 切换中':''):'无主控反馈';
  const pauseLabels={paused:'已暂停',idle:'空闲',canceled:'已取消',stopped:'已结束',finished:'已完成',succeeded:'已到达',completed:'已完成',unknown:'待反馈'};
  const pauseRows=Object.entries(state.pause_channels||{}).map(([key,c])=>
    (key==='tour'?'巡航':'单点')+'：'+(c.request==='failed'?'请求失败 · ':'')+(pauseLabels[c.state]||c.state));
  const pauseInfo=$('pause-feedback');pauseInfo.hidden=!state.estop_active;
  pauseInfo.textContent=pauseRows.join('；')||'等待暂停反馈';
  $('position').textContent=state.pose?`${state.pose.x.toFixed(2)}, ${state.pose.y.toFixed(2)} m`:'—';
  $('age').textContent=state.pose_age!=null?`${state.pose_age.toFixed(1)} s`:'—';
  const taskLabels={succeeded:'已到达',finished:'已完成',paused:'已暂停',canceled:'已取消',stopped:'已结束',failed:'失败',error:'异常'};
  $('progress').textContent=state.task?`${state.task.arrived} / ${state.task.total} · ${taskLabels[state.task.status]||'执行中'}`:'暂无任务';
  $('events').replaceChildren(...state.events.slice(-30).reverse().map(e=>{const row=document.createElement('div');row.className='event '+e.level;row.textContent=`${new Date(e.time*1000).toLocaleTimeString()}  ${e.message}`;return row;}));
  if(state.error&&!needsRelocalization())notice(state.error,true);
  setPoseTarget(state.pose);
  if(follow&&poseDisplay){camera.x=poseDisplay.x;camera.y=poseDisplay.y;camera.z=poseDisplay.z||0;}
  renderControls();if(typeof renderLibraryViewer==='function')renderLibraryViewer();draw();
}
async function poll(){
  try{
    state=await request('/api/state');connected=true;
    checkDemoLocalization();
    if(!libraryView&&state.cloud_version!==cloud.version)syncCloud();
    if(!libraryView){$('cloud-count').textContent=`地图 ${cloud.map.length.toLocaleString()} · 实时 ${cloud.live.length.toLocaleString()} 点`;$('empty').hidden=!!(cloud.map.length+cloud.live.length);$('empty').style.display=$('empty').hidden?'none':'flex';}
    render();
  }catch(e){connected=false;$('gait').textContent='无主控反馈';if(state?.estop_active)$('pause-feedback').textContent='连接中断，暂停状态未知';renderControls();renderHeader();$('connection').textContent='连接中断';notice('网页与机器人连接中断，无法确认运动状态；请现场检查。',true);}
  setTimeout(poll,streamActive?1000:250);
}
function camDistance(w,h){return Math.max(4,(Math.max(w,h)*0.85)/Math.max(camera.scale,0.1));}
function projection(width,height){
  const {x:cx,y:cy,z:cz,scale,angle,tilt}=camera;
  const halfWidth=width/2,halfHeight=height/2;
  if(!view3d)return p=>[halfWidth+(p[0]-cx)*scale,halfHeight-(p[1]-cy)*scale,1];
  const cos=Math.cos(angle),sin=Math.sin(angle),cosTilt=Math.cos(tilt),sinTilt=Math.sin(tilt);
  const dist=camDistance(width,height);
  return p=>{
    const dx=p[0]-cx,dy=p[1]-cy,dz=(p[2]||0)-cz;
    const rx=dx*cos-dy*sin,ry=dx*sin+dy*cos;
    const vy=ry*cosTilt+dz*sinTilt,vz=-ry*sinTilt+dz*cosTilt;
    const denom=dist-vz;
    if(denom<=0.2)return [NaN,NaN,0];
    const persp=dist/denom;
    return [halfWidth+rx*scale*persp,halfHeight-vy*scale*persp,persp];
  };
}
function unproject(x,y){return {x:(x-canvas.clientWidth/2)/camera.scale+camera.x,y:-(y-canvas.clientHeight/2)/camera.scale+camera.y,z:0,yaw:0};}
function hitAt(at){
  const project=projection(canvas.clientWidth,canvas.clientHeight);
  let hit=null, bestDistance=Infinity, bestDepth=-Infinity;
  function consider(point,label,radius){
    const [x,y,perspective]=project(point);
    const distance=(x-at.x)**2+(y-at.y)**2;
    const depth=view3d?perspective:(point[2]||0);
    if(distance<=radius*radius && (distance<bestDistance || (distance===bestDistance && depth>=bestDepth))){
      hit={point,label,scope:libraryView||state?.map};
      bestDistance=distance;bestDepth=depth;
    }
  }
  function marker(p,label){
    if(p)consider([p.x,p.y,p.z||0],label,12);
  }
  if(!libraryView){
    if(isMulti())waypoints.forEach((p,i)=>marker(p,'路线点 '+(i+1)));
    marker(poseDisplay||state?.pose,'机器人位置');
    marker(state?.goal,'执行目标');
    marker(selection,selectionKind==='location'?'初始位姿':'目标位姿');
  }
  // Navigation markers are drawn over the clouds and take precedence on a hit.
  if(!hit){
    if(libraryView||viz.showMap){
      for(const point of (libraryView?libraryCloud.points:cloud.map))consider(point,'地图点',6);
    }
    if(!libraryView&&viz.showLive){
      for(const point of cloud.live)consider(point,'实时点',6);
    }
  }
  return hit;
}
function drawInspectedPoint(project){
  if(!inspectedPoint)return;
  const {point,label}=inspectedPoint;
  const [x,y]=project(point);
  if(!Number.isFinite(x)||!Number.isFinite(y))return;
  ctx.save();ctx.strokeStyle='#ffa84d';ctx.lineWidth=2;
  ctx.beginPath();ctx.arc(x,y,9,0,Math.PI*2);ctx.stroke();ctx.restore();
  drawPill(x+12,y-25,label+' · '+point.slice(0,3).map(v=>v.toFixed(2)).join(', ')+' m','#ffa84d');
}
function heightRange(points){
  if(!points?.length)return [0,2];
  const step=Math.max(1,Math.floor(points.length/1200)),zs=[];
  for(let i=0;i<points.length;i+=step)zs.push(points[i][2]||0);
  zs.sort((a,b)=>a-b);
  const lo=zs[Math.floor(zs.length*0.03)]??0,hi=zs[Math.min(zs.length-1,Math.floor(zs.length*0.97))]??2;
  return [lo,Math.max(1.2,hi-lo)];
}
const HEIGHT_RAMP=[[50,126,220],[36,194,214],[62,219,163],[250,199,82]];
function heightColorCss(t){
  const c=Math.max(0,Math.min(1,t))*(HEIGHT_RAMP.length-1),i=Math.min(HEIGHT_RAMP.length-2,Math.floor(c)),f=c-i;
  const a=HEIGHT_RAMP[i],b=HEIGHT_RAMP[i+1];
  return `rgb(${Math.round(a[0]+(b[0]-a[0])*f)},${Math.round(a[1]+(b[1]-a[1])*f)},${Math.round(a[2]+(b[2]-a[2])*f)})`;
}
const glEngine=(()=>{
  if(!glCanvas)return null;
  let gl=null;
  try{gl=glCanvas.getContext('webgl',{antialias:true,alpha:true,premultipliedAlpha:true,depth:true});}catch(e){gl=null;}
  if(!gl)return null;
  const vsSource=`
    attribute vec3 aPos;
    uniform vec3 uCam;
    uniform vec4 uView;
    uniform vec4 uRot;
    uniform vec3 uPersp;
    uniform vec4 uStyle;
    uniform vec3 uMono;
    varying vec3 vColor;
    vec3 ramp(float h){
      vec3 c0=vec3(0.20,0.49,0.86),c1=vec3(0.14,0.76,0.84),c2=vec3(0.24,0.86,0.64),c3=vec3(0.98,0.78,0.32);
      if(h<0.333)return mix(c0,c1,h/0.333);
      if(h<0.666)return mix(c1,c2,(h-0.333)/0.333);
      return mix(c2,c3,(h-0.666)/0.334);
    }
    void main(){
      vec3 d=aPos-uCam;
      float w=uView.x,h=uView.y,scale=uView.z;
      if(uView.w<0.5){
        float zNdc=clamp(0.5-d.z*0.02,-0.95,0.95);
        gl_Position=vec4((d.x*scale)/(w*0.5),(d.y*scale)/(h*0.5),zNdc,1.0);
        gl_PointSize=uStyle.x;
      }else{
        float rx=d.x*uRot.x-d.y*uRot.y;
        float ry=d.x*uRot.y+d.y*uRot.x;
        float vy=ry*uRot.z+d.z*uRot.w;
        float vz=-ry*uRot.w+d.z*uRot.z;
        float denom=uPersp.x-vz;
        if(denom<=uPersp.y){
          gl_Position=vec4(2.0,2.0,2.0,1.0);
          gl_PointSize=0.0;
        }else{
          float wClip=denom/uPersp.x;
          float zNdc=((denom-uPersp.y)/(uPersp.z-uPersp.y))*2.0-1.0;
          gl_Position=vec4((rx*scale)/(w*0.5),(vy*scale)/(h*0.5),zNdc*wClip,wClip);
          gl_PointSize=clamp(uStyle.x*(uPersp.x/denom),1.2,12.0);
        }
      }
      if(uStyle.y>0.5){
        float t=clamp((aPos.z-uStyle.z)/uStyle.w,0.0,1.0);
        vColor=ramp(t);
      }else{
        vColor=uMono;
      }
    }`;
  const fsSource=`
    precision mediump float;
    varying vec3 vColor;
    uniform float uAlpha;
    void main(){
      vec2 c=gl_PointCoord-0.5;
      float r2=dot(c,c);
      if(r2>0.25)discard;
      float a=uAlpha*smoothstep(0.25,0.11,r2);
      gl_FragColor=vec4(vColor*a,a);
    }`;
  function compile(type,src){const s=gl.createShader(type);gl.shaderSource(s,src);gl.compileShader(s);if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))return null;return s;}
  const vs=compile(gl.VERTEX_SHADER,vsSource),fs=compile(gl.FRAGMENT_SHADER,fsSource);
  if(!vs||!fs)return null;
  const prog=gl.createProgram();gl.attachShader(prog,vs);gl.attachShader(prog,fs);gl.linkProgram(prog);
  if(!gl.getProgramParameter(prog,gl.LINK_STATUS))return null;
  const loc={
    aPos:gl.getAttribLocation(prog,'aPos'),
    uCam:gl.getUniformLocation(prog,'uCam'),
    uView:gl.getUniformLocation(prog,'uView'),
    uRot:gl.getUniformLocation(prog,'uRot'),
    uPersp:gl.getUniformLocation(prog,'uPersp'),
    uStyle:gl.getUniformLocation(prog,'uStyle'),
    uMono:gl.getUniformLocation(prog,'uMono'),
    uAlpha:gl.getUniformLocation(prog,'uAlpha'),
  };
  const slots={
    map:{buf:gl.createBuffer(),ref:null,count:0,zMin:0,zSpan:2},
    live:{buf:gl.createBuffer(),ref:null,count:0,zMin:0,zSpan:2},
  };
  function syncSlot(slot,points){
    if(slot.ref===points)return;
    slot.ref=points;
    if(!points||!points.length){slot.count=0;return;}
    const arr=new Float32Array(points.length*3);
    for(let i=0;i<points.length;i++){const p=points[i],o=i*3;arr[o]=p[0];arr[o+1]=p[1];arr[o+2]=p[2]||0;}
    const [zMin,zSpan]=heightRange(points);
    slot.zMin=zMin;slot.zSpan=zSpan;slot.count=points.length;
    gl.bindBuffer(gl.ARRAY_BUFFER,slot.buf);
    gl.bufferData(gl.ARRAY_BUFFER,arr,gl.STATIC_DRAW);
  }
  return {
    render(w,h,ratio,mapPoints,livePoints,preview){
      const pw=Math.round(w*ratio),ph=Math.round(h*ratio);
      if(glCanvas.width!==pw||glCanvas.height!==ph){glCanvas.width=pw;glCanvas.height=ph;}
      gl.viewport(0,0,pw,ph);
      gl.clearColor(0,0,0,0);
      gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
      gl.useProgram(prog);
      gl.enable(gl.DEPTH_TEST);gl.depthFunc(gl.LEQUAL);
      gl.enable(gl.BLEND);gl.blendFunc(gl.ONE,gl.ONE_MINUS_SRC_ALPHA);
      const dist=camDistance(w,h),near=0.2,far=Math.max(220,dist*12);
      gl.uniform3f(loc.uCam,camera.x,camera.y,camera.z);
      gl.uniform4f(loc.uView,w,h,camera.scale,view3d?1:0);
      gl.uniform4f(loc.uRot,Math.cos(camera.angle),Math.sin(camera.angle),Math.cos(camera.tilt),Math.sin(camera.tilt));
      gl.uniform3f(loc.uPersp,dist,near,far);
      gl.enableVertexAttribArray(loc.aPos);
      if((preview||viz.showMap)&&mapPoints?.length){
        syncSlot(slots.map,mapPoints);
        gl.bindBuffer(gl.ARRAY_BUFFER,slots.map.buf);
        gl.vertexAttribPointer(loc.aPos,3,gl.FLOAT,false,0,0);
        gl.uniform4f(loc.uStyle,viz.pointSize*ratio,viz.heightColor?1:0,slots.map.zMin,slots.map.zSpan);
        gl.uniform3f(loc.uMono,preview?0.45:0.42,preview?0.82:0.66,preview?0.71:0.74);
        gl.uniform1f(loc.uAlpha,viz.liveBoost&&!preview?0.52:0.92);
        gl.drawArrays(gl.POINTS,0,slots.map.count);
      }
      if(!preview&&viz.showLive&&livePoints?.length){
        syncSlot(slots.live,livePoints);
        gl.bindBuffer(gl.ARRAY_BUFFER,slots.live.buf);
        gl.vertexAttribPointer(loc.aPos,3,gl.FLOAT,false,0,0);
        const liveSize=(viz.pointSize+(viz.liveBoost?1.8:0.7))*ratio;
        gl.uniform4f(loc.uStyle,liveSize,0,slots.live.zMin,slots.live.zSpan);
        gl.uniform3f(loc.uMono,viz.liveBoost?1.0:0.98,viz.liveBoost?0.84:0.77,viz.liveBoost?0.32:0.32);
        gl.uniform1f(loc.uAlpha,1.0);
        gl.drawArrays(gl.POINTS,0,slots.live.count);
      }
    }
  };
})();
function drawPoints2d(project,w,h,points,useHeight,monoColor,size,alpha=1){
  if(!points?.length)return;
  ctx.save();ctx.globalAlpha=alpha;
  if(!useHeight){
    ctx.fillStyle=monoColor;
    for(const p of points){const [x,y]=project(p);if(x>=0&&x<w&&y>=0&&y<h)ctx.fillRect(x-size/2,y-size/2,size,size);}
  }else{
    const [zMin,zSpan]=heightRange(points),buckets=8,palette=[];
    for(let b=0;b<buckets;b++)palette.push(heightColorCss(b/(buckets-1)));
    const bins=Array.from({length:buckets},()=>[]);
    for(const p of points){
      const [x,y]=project(p);
      if(x>=0&&x<w&&y>=0&&y<h){
        const idx=Math.max(0,Math.min(buckets-1,Math.floor((((p[2]||0)-zMin)/zSpan)*buckets)));
        bins[idx].push(x,y);
      }
    }
    for(let b=0;b<buckets;b++){
      const arr=bins[b];if(!arr.length)continue;
      ctx.fillStyle=palette[b];
      for(let i=0;i<arr.length;i+=2)ctx.fillRect(arr[i]-size/2,arr[i+1]-size/2,size,size);
    }
  }
  ctx.restore();
}
function line(project,points,color,width=1,dash=null){
  if(!points?.length)return;
  ctx.save();if(dash)ctx.setLineDash(dash);
  ctx.beginPath();let started=false;
  for(const p of points){
    const [x,y]=project(p);
    if(!Number.isFinite(x)||!Number.isFinite(y)){started=false;continue;}
    if(!started){ctx.moveTo(x,y);started=true;}else ctx.lineTo(x,y);
  }
  ctx.strokeStyle=color;ctx.lineWidth=width;ctx.lineCap='round';ctx.lineJoin='round';ctx.stroke();ctx.restore();
}
function drawPill(x,y,text,borderColor,textColor='#edf4fa',bg='rgba(8,14,23,0.86)'){
  ctx.save();
  ctx.font='600 11px -apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif';
  const tw=ctx.measureText(text).width,padX=6,bw=tw+padX*2,bh=19;
  ctx.fillStyle=bg;ctx.strokeStyle=borderColor;ctx.lineWidth=1;
  ctx.beginPath();if(ctx.roundRect)ctx.roundRect(x,y,bw,bh,6);else ctx.rect(x,y,bw,bh);ctx.fill();
  ctx.globalAlpha=.55;ctx.stroke();ctx.globalAlpha=1;
  ctx.fillStyle=textColor;ctx.textBaseline='middle';ctx.fillText(text,x+padX,y+bh/2+.5);
  ctx.restore();
}
function arrow(project,p,color,label,opts={}){
  const [x,y]=project([p.x,p.y,p.z||0]);const end=project([p.x+Math.cos(p.yaw),p.y+Math.sin(p.yaw),p.z||0]);
  if(!Number.isFinite(x)||!Number.isFinite(y)||!Number.isFinite(end[0])||!Number.isFinite(end[1]))return;
  const angle=Math.atan2(end[1]-y,end[0]-x),length=opts.length||30,q=[x+Math.cos(angle)*length,y+Math.sin(angle)*length];
  ctx.save();
  if(opts.pulse){
    ctx.strokeStyle=color;ctx.globalAlpha=.35;ctx.lineWidth=2;
    ctx.beginPath();ctx.arc(x,y,16,0,2*Math.PI);ctx.stroke();
  }
  ctx.globalAlpha=.22;ctx.fillStyle=color;ctx.beginPath();ctx.arc(x,y,11,0,2*Math.PI);ctx.fill();
  ctx.globalAlpha=1;ctx.fillStyle=color;ctx.strokeStyle=color;ctx.lineWidth=2.6;ctx.lineCap='round';
  ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(...q);ctx.stroke();
  ctx.beginPath();ctx.arc(x,y,5,0,2*Math.PI);ctx.fill();
  ctx.fillStyle='#08101a';ctx.beginPath();ctx.arc(x,y,2,0,2*Math.PI);ctx.fill();
  ctx.fillStyle=color;ctx.beginPath();ctx.moveTo(...q);
  ctx.lineTo(q[0]-9.5*Math.cos(angle-.46),q[1]-9.5*Math.sin(angle-.46));ctx.lineTo(q[0]-9.5*Math.cos(angle+.46),q[1]-9.5*Math.sin(angle+.46));ctx.closePath();ctx.fill();
  ctx.restore();
  if(label)drawPill(x+10,y+6,label,color);
}
function drawRobotFootprint(project,pose,current){
  if(!viz.showFootprint)return;
  const r=viz.robotRadius,steps=28,ring=[];
  for(let i=0;i<=steps;i++){const a=(i/steps)*Math.PI*2;ring.push([pose.x+Math.cos(a)*r,pose.y+Math.sin(a)*r,pose.z||0]);}
  ctx.save();
  ctx.beginPath();let started=false;
  for(const pt of ring){
    const [x,y]=project(pt);if(!Number.isFinite(x)||!Number.isFinite(y))continue;
    if(!started){ctx.moveTo(x,y);started=true;}else ctx.lineTo(x,y);
  }
  ctx.closePath();
  ctx.fillStyle=current?'rgba(52,211,153,0.12)':'rgba(148,163,184,0.09)';
  ctx.strokeStyle=current?'rgba(52,211,153,0.58)':'rgba(148,163,184,0.4)';
  ctx.lineWidth=1.5;ctx.fill();ctx.stroke();
  if(current){
    const [cx,cy]=project([pose.x,pose.y,pose.z||0]);
    if(Number.isFinite(cx)&&Number.isFinite(cy)){
      ctx.beginPath();ctx.moveTo(cx,cy);
      for(let i=-6;i<=6;i++){
        const a=pose.yaw+i*0.075;
        const [fx,fy]=project([pose.x+Math.cos(a)*1.35,pose.y+Math.sin(a)*1.35,pose.z||0]);
        if(Number.isFinite(fx)&&Number.isFinite(fy))ctx.lineTo(fx,fy);
      }
      ctx.closePath();
      ctx.fillStyle='rgba(52,211,153,0.09)';ctx.fill();
    }
  }
  ctx.restore();
}
function drawTrajectory(project,traj){
  if(!viz.showTrajectory||!traj||traj.length<2)return;
  const bands=8,n=traj.length;
  for(let b=0;b<bands;b++){
    const s=Math.floor((b/bands)*(n-1)),e=Math.min(n,Math.floor(((b+1)/bands)*(n-1))+2);
    if(e-s<2)continue;
    const alpha=0.14+0.82*(b/(bands-1));
    line(project,traj.slice(s,e),`rgba(52,211,153,${alpha.toFixed(2)})`,1.6+0.8*(b/(bands-1)));
  }
}
function drawPlannedPath(project,path){
  if(!path||path.length<2)return;
  const pts=path.map(p=>[p.x,p.y,0]);
  line(project,pts,'rgba(245,207,112,0.22)',6);
  line(project,pts,'#f5cf70',2.2);
  let accum=22;
  ctx.save();ctx.strokeStyle='#fff3c4';ctx.lineWidth=1.6;ctx.lineCap='round';ctx.lineJoin='round';
  for(let i=1;i<pts.length;i++){
    const a=project(pts[i-1]),b=project(pts[i]);
    if(!Number.isFinite(a[0])||!Number.isFinite(b[0]))continue;
    const dx=b[0]-a[0],dy=b[1]-a[1],len=Math.hypot(dx,dy);
    if(len<1)continue;
    const ang=Math.atan2(dy,dx);
    while(accum<len){
      const t=accum/len,px=a[0]+dx*t,py=a[1]+dy*t;
      ctx.beginPath();
      ctx.moveTo(px-5*Math.cos(ang-0.55),py-5*Math.sin(ang-0.55));
      ctx.lineTo(px,py);
      ctx.lineTo(px-5*Math.cos(ang+0.55),py-5*Math.sin(ang+0.55));
      ctx.stroke();
      accum+=42;
    }
    accum-=len;
  }
  ctx.restore();
}
function drawRouteDistances(project,pts){
  if(pts.length<2)return;
  for(let i=1;i<pts.length;i++){
    const a=project(pts[i-1]),b=project(pts[i]);
    if(!Number.isFinite(a[0])||!Number.isFinite(b[0]))continue;
    if(Math.hypot(b[0]-a[0],b[1]-a[1])<64)continue;
    const dist=Math.hypot(pts[i][0]-pts[i-1][0],pts[i][1]-pts[i-1][1]);
    const mx=(a[0]+b[0])/2,my=(a[1]+b[1])/2;
    drawPill(mx-20,my-10,`${dist.toFixed(1)}m`,'rgba(126,167,255,0.45)','#c9ddff','rgba(10,18,30,0.82)');
  }
}
function drawDragHud(project,pose){
  if(!drag||drag.action!=='mark'||!pose)return;
  const [x,y]=project([pose.x,pose.y,0]);
  if(!Number.isFinite(x)||!Number.isFinite(y))return;
  const deg=((pose.yaw*180/Math.PI)+360)%360;
  let text=`${deg.toFixed(0)}°`;
  if(state?.pose){
    const d=Math.hypot(pose.x-state.pose.x,pose.y-state.pose.y);
    text+=` · ${d.toFixed(2)} m`;
  }
  ctx.save();
  ctx.strokeStyle='rgba(255,255,255,0.22)';ctx.lineWidth=1;ctx.setLineDash([4,4]);
  ctx.beginPath();ctx.arc(x,y,30,0,Math.PI*2);ctx.stroke();
  ctx.restore();
  drawPill(x+10,y-26,text,'rgba(247,208,112,0.75)','#fff0bd','rgba(14,20,32,0.92)');
}
function drawScaleAndGizmo(w,h){
  const targetPx=96,metersRaw=targetPx/Math.max(camera.scale,0.05);
  const steps=[0.1,0.2,0.5,1,2,5,10,20,50,100];
  const meters=steps.find(s=>s>=metersRaw*0.65)||100;
  const barPx=Math.round(meters*camera.scale);
  const compact=w<640;
  const baseX=compact?w-barPx-24:14,baseY=compact?h-22:h-90;
  ctx.save();
  const label=meters<1?`${Math.round(meters*100)} cm`:`${meters} m`;
  const coordText=!view3d&&hoverWorld?`X ${hoverWorld.x.toFixed(2)} · Y ${hoverWorld.y.toFixed(2)} m`:view3d?'3D 透视':'';
  ctx.font='500 10.5px ui-monospace,SFMono-Regular,Menlo,monospace';
  const cw=coordText?ctx.measureText(coordText).width+16:0;
  const pillW=Math.max(barPx+44,74)+cw;
  const px=compact?w-pillW-10:baseX,py=baseY-14;
  ctx.fillStyle='rgba(8,14,23,0.76)';ctx.strokeStyle='rgba(148,163,184,0.18)';ctx.lineWidth=1;
  ctx.beginPath();if(ctx.roundRect)ctx.roundRect(px,py,pillW,26,999);else ctx.rect(px,py,pillW,26);ctx.fill();ctx.stroke();
  const sx=px+12,sy=py+15;
  ctx.strokeStyle='#9ab4cb';ctx.lineWidth=1.5;
  ctx.beginPath();ctx.moveTo(sx,sy-4);ctx.lineTo(sx,sy);ctx.lineTo(sx+barPx,sy);ctx.lineTo(sx+barPx,sy-4);ctx.stroke();
  ctx.fillStyle='#cfe0f2';ctx.textBaseline='middle';ctx.fillText(label,sx+barPx+7,py+13.5);
  if(coordText){
    ctx.fillStyle='#89a3bc';
    ctx.fillText(coordText,px+Math.max(barPx+44,74)+6,py+13.5);
  }
  if(view3d&&!compact){
    const gx=px+28,gy=py-36,r=22;
    ctx.fillStyle='rgba(8,14,23,0.78)';ctx.strokeStyle='rgba(148,163,184,0.22)';ctx.lineWidth=1;
    ctx.beginPath();ctx.arc(gx,gy,r+5,0,Math.PI*2);ctx.fill();ctx.stroke();
    const cosA=Math.cos(camera.angle),sinA=Math.sin(camera.angle),cosT=Math.cos(camera.tilt),sinT=Math.sin(camera.tilt);
    const axes=[
      {name:'X',v:[1,0,0],color:'#f47c7c'},
      {name:'Y',v:[0,1,0],color:'#34d399'},
      {name:'Z',v:[0,0,1],color:'#38bdf8'},
    ].map(ax=>{
      const rx=ax.v[0]*cosA-ax.v[1]*sinA,ry=ax.v[0]*sinA+ax.v[1]*cosA;
      const vy=ry*cosT+ax.v[2]*sinT,vz=-ry*sinT+ax.v[2]*cosT;
      return {...ax,dx:rx*r,dy:-vy*r,depth:vz};
    }).sort((a,b)=>a.depth-b.depth);
    ctx.font='700 9.5px ui-monospace,monospace';ctx.textAlign='center';ctx.textBaseline='middle';
    for(const ax of axes){
      ctx.strokeStyle=ax.color;ctx.lineWidth=1.8;ctx.beginPath();ctx.moveTo(gx,gy);ctx.lineTo(gx+ax.dx,gy+ax.dy);ctx.stroke();
      ctx.fillStyle=ax.color;ctx.fillText(ax.name,gx+ax.dx*1.22,gy+ax.dy*1.22);
    }
  }
  ctx.restore();
}
let drawPending=false, drawnScene=null, drawnStatus=null, statusGeometry='';
function draw(){
  if(drawPending)return;
  drawPending=true;
  requestAnimationFrame(()=>{
    drawPending=false;
    const w=canvas.clientWidth,h=canvas.clientHeight,ratio=Math.min(window.devicePixelRatio||1,2);
    if(!w||!h)return;
    const preview=!!libraryView,multi=!preview&&!demoView&&isMulti();
    if(inspectedPoint && inspectedPoint.scope!==(libraryView||state?.map))inspectedPoint=null;
    const mapPoints=preview?libraryCloud.points:cloud.map,livePoints=preview?null:cloud.live;
    if(!preview&&drawnStatus!==state){
      drawnStatus=state;
      statusGeometry=JSON.stringify([state?.trajectory,state?.planned_path,state?.pose,state?.goal,
        state?.bridge,state?.mode,!!state?.localized_map,state?.task?.arrived]);
    }
    const edits=preview?'':JSON.stringify([multi,multi?waypoints:null,selection,selectionKind,drag?.action==='mark',
      demoView && demoEndpoint(),!!demoEndDraft]);
    const vizKey=JSON.stringify([viz.heightColor,viz.showMap,viz.showLive,viz.liveBoost,viz.showGrid,viz.showTrajectory,viz.showFootprint,viz.pointSize,hoverWorld?.x,hoverWorld?.y,poseDisplay?.x,poseDisplay?.y,poseDisplay?.yaw]);
    const scene=[w,h,ratio,view3d,camera.x,camera.y,camera.z,camera.scale,camera.angle,camera.tilt,
      demoView,state?.demo_plan?.id,preview,mapPoints,livePoints,preview?'':statusGeometry,edits,vizKey,inspectedPoint];
    if(drawnScene&&scene.every((value,index)=>value===drawnScene[index]))return;
    drawFrame(w,h,ratio,preview,mapPoints,livePoints,multi);
    drawnScene=scene;
  });
}
function drawFrame(w,h,ratio,preview,mapPoints,livePoints,multi){
  const pixelWidth=Math.round(w*ratio),pixelHeight=Math.round(h*ratio);
  if(canvas.width!==pixelWidth||canvas.height!==pixelHeight){
    canvas.width=pixelWidth;canvas.height=pixelHeight;
  }
  if(glEngine)glEngine.render(w,h,ratio,mapPoints,livePoints,preview);
  const project=projection(w,h);
  ctx.setTransform(ratio,0,0,ratio,0,0);ctx.clearRect(0,0,w,h);
  const span=Math.max(w,h)/camera.scale,step=span>70?10:span>30?5:1;
  if(viz.showGrid){
    const major=step*5,cells=Math.min(48,Math.ceil(span/step));
    for(let i=-cells;i<=cells;i++){
      const x=Math.floor(camera.x/step)*step+i*step,y=Math.floor(camera.y/step)*step+i*step;
      const xMajor=Math.abs(x%major)<1e-6,yMajor=Math.abs(y%major)<1e-6;
      line(project,[[x,camera.y-span,0],[x,camera.y+span,0]],xMajor?'rgba(148,163,184,0.13)':'rgba(148,163,184,0.05)',1);
      line(project,[[camera.x-span,y,0],[camera.x+span,y,0]],yMajor?'rgba(148,163,184,0.13)':'rgba(148,163,184,0.05)',1);
    }
    line(project,[[0,0,0],[step*1.6,0,0]],'rgba(244,124,124,0.45)',1.8);
    line(project,[[0,0,0],[0,step*1.6,0]],'rgba(52,211,153,0.45)',1.8);
    if(view3d)line(project,[[0,0,0],[0,0,step*1.2]],'rgba(56,189,248,0.45)',1.8);
  }
  if(!glEngine){
    if(preview||viz.showMap)drawPoints2d(project,w,h,mapPoints,viz.heightColor,preview?'#74d0b6':'#6ba7bd',viz.pointSize,viz.liveBoost&&!preview?0.55:0.95);
    if(!preview&&viz.showLive)drawPoints2d(project,w,h,livePoints,false,viz.liveBoost?'#ffe066':'#f5c351',viz.pointSize+(viz.liveBoost?1.4:0.5),1);
  }
  if(preview){drawInspectedPoint(project);drawScaleAndGizmo(w,h);return;}
  if(state){
    drawTrajectory(project,state.trajectory);
    drawPlannedPath(project,state.planned_path);
  }
  if(multi){
    const routeStart=state?.pose&&state.bridge&&!!state.localized_map?[[state.pose.x,state.pose.y,state.pose.z||0]]:[];
    const routePts=[...routeStart,...waypoints.map(p=>[p.x,p.y,p.z||0])];
    line(project,routePts,'rgba(126,167,255,0.85)',2,[6,5]);
    drawRouteDistances(project,routePts);
    const activeExec=['navigating','paused'].includes(state?.mode),arrived=activeExec?(state?.task?.arrived||0):0;
    waypoints.forEach((p,i)=>{
      const done=activeExec&&i<arrived,curr=activeExec&&i===arrived;
      const color=done?'#34d399':curr?'#f5b952':'#8eb4ff';
      arrow(project,p,color,done?`✓ ${i+1}`:String(i+1),{pulse:curr});
    });
  }
  const renderPose=poseDisplay||state?.pose;
  if(renderPose){
    const current=state.bridge&&(state.mode==='mapping'||!!state.localized_map);
    drawRobotFootprint(project,renderPose,current);
    arrow(project,renderPose,current?'#34d399':'#6b7c8e',current?(state.mode==='mapping'?'建图位置':'BXI'):'历史位置');
  }
  if(state?.goal)arrow(project,state.goal,'#f5b952','执行目标',{pulse:state?.mode==='navigating'});
  if(demoView && state?.demo_plan){
    const {table,goal}=state.demo_plan;
    const [x,y]=project([table.x,table.y,0]);
    const footprint=state.demo_plan.footprint;
    if(footprint?.length){
      const c=Math.cos(goal.yaw),s=Math.sin(goal.yaw);
      const boundary=[...footprint,footprint[0]].map(([x,y])=>[goal.x+c*x-s*y,goal.y+s*x+c*y,0]);
      line(project,boundary,'#f7d070',1.5,[4,3]);
    }
    if(table.outline?.length)line(project,[...table.outline,table.outline[0]].map(([x,y])=>[x,y,0]),'#65ddcf',1.5);
    line(project,[[table.x,table.y,0],[goal.x,goal.y,0]],'#65ddcf',1.5,[4,5]);
    ctx.beginPath();ctx.arc(x,y,5,0,2*Math.PI);ctx.fillStyle='#65ddcf';ctx.fill();
    drawPill(x+9,y-23,'现场桌心','#65ddcf');
    if(!state.goal){
      arrow(project,goal,'#f7d070','');
      const [gx,gy]=project([goal.x,goal.y,0]);
      drawPill(gx+9,gy+(y>=gy?-28:12),'目标 · 停靠朝向','#f7d070');
    }
  }
  if(selection&&(!demoView||selectionKind==='location'))arrow(project,selection,selectionKind==='location'?'#c49bff':'#f7d070',selectionKind==='location'?'初始位姿':'目标位姿');
  if(demoView){
    const end=demoEndpoint();
    if(end){
      arrow(project,end,'#38bdf8','',{length:38});
      const [x,y]=project([end.x,end.y,0]);
      if(drag?.action!=='mark')drawPill(x+10,y-28,demoEndDraft?'终点预览':'搬运终点','#38bdf8');
    }
  }
  drawDragHud(project,demoView?demoEndDraft:selection);
  drawInspectedPoint(project);
  drawScaleAndGizmo(w,h);
}
function fit(){
  camera.z=0;
  const points=libraryView?libraryCloud.points:cloud.map.length?cloud.map:cloud.live;
  if(!points.length){camera.x=0;camera.y=0;camera.scale=28;draw();return;}
  let xmin=Infinity,xmax=-Infinity,ymin=Infinity,ymax=-Infinity;
  for(const [x,y] of points){
    xmin=Math.min(xmin,x);xmax=Math.max(xmax,x);
    ymin=Math.min(ymin,y);ymax=Math.max(ymax,y);
  }
  const drawerOpen=canvas.clientWidth>980&&!$('navigation-panel')?.classList.contains('drawer-collapsed');
  const rightInset=drawerOpen?336:0,usableW=Math.max(240,canvas.clientWidth-rightInset-36),usableH=Math.max(220,canvas.clientHeight-160);
  camera.scale=Math.max(.1,Math.min(80,usableW/(xmax-xmin+4),usableH/(ymax-ymin+4)));
  camera.x=(xmin+xmax)/2+(rightInset/2)/camera.scale;
  camera.y=(ymin+ymax)/2;
  follow=false;draw();
}
function pick(kind){
  if(kind==='location'&&!state?.map)throw Error('请先选择导航地图');
  view3d=false;picking=kind;follow=false;$('follow').classList.remove('selected');
  fillPose(null);setDimension();
  notice({
    location:'按下确定机器人位置，拖出朝向箭头，松开后点击“重定位”。',
    route:'连续拖出路线点：每松开一次加入一个点；完成后点击“结束标记”。',
    goal:'拖出单点目标箭头；定位有效后可开始执行。',
    'demo-end':'在终点位置按下，拖出机器人到达时的朝向。'
  }[kind]);
  $('viewport').scrollIntoView({behavior:'smooth',block:'center'});
}
function stopPicking(){picking=null;setDimension();renderControls();}
function addWaypoint(p){waypoints.push({...p,name:'目标 '+(waypoints.length+1)});routeRender();renderControls();}
function setDimension(){
  $('two-d').classList.toggle('selected',!view3d);
  $('three-d').classList.toggle('selected',view3d);
  draw();
}
let drag=null;
function eventPoint(e){const r=canvas.getBoundingClientRect();return {x:e.clientX-r.left,y:e.clientY-r.top};}
function dragStart(e){
  if(drag)return;
  let action;
  if(e.button===0 && picking) action='mark';
  else if(e.button===0 && (e.pointerType==='touch'||e.pointerType==='pen')) action=view3d?'orbit':'pan';
  else if(e.button===0 || (e.button===1 && !picking)) action='orbit';
  else if(e.button===2) action='pan';
  if(!action)return;
  const at=eventPoint(e);
  if(e.pointerId!==undefined)canvas.setPointerCapture(e.pointerId);
  if(action==='mark')fillPose(null);
  drag={action,button:e.button,source:e.type,pointerId:e.pointerId,x:at.x,y:at.y,origin:{...camera},moved:false,started3d:view3d,
    angle:view3d?camera.angle:0,tilt:view3d?camera.tilt:0,p:unproject(at.x,at.y)};
  if(action==='orbit' && e.button===1){
    drag.pivot=[0,0,0];
  }else if(action==='orbit'){
    drag.hit=hitAt(at);
    drag.pivot=inspectedPoint?.point||drag.hit?.point||[camera.x,camera.y,camera.z];
  }
  e.preventDefault();
}
function orbitAroundPivot(gesture,dx,dy){
  const {origin,angle,tilt,pivot:[px,py,pz]}=gesture;
  // Keep the pivot at its original screen position, even after a pan.
  const x=origin.x-px,y=origin.y-py,z=gesture.started3d?origin.z-pz:0;
  const right=x*Math.cos(angle)-y*Math.sin(angle),forward=x*Math.sin(angle)+y*Math.cos(angle);
  const up=forward*Math.cos(tilt)+z*Math.sin(tilt),depth=-forward*Math.sin(tilt)+z*Math.cos(tilt);
  camera.angle=angle+dx*.008*(Math.sin(tilt)<0?-1:1);
  camera.tilt=tilt-dy*.008;
  const newForward=up*Math.cos(camera.tilt)-depth*Math.sin(camera.tilt);
  camera.x=px+right*Math.cos(camera.angle)+newForward*Math.sin(camera.angle);
  camera.y=py-right*Math.sin(camera.angle)+newForward*Math.cos(camera.angle);
  camera.z=pz+up*Math.sin(camera.tilt)+depth*Math.cos(camera.tilt);
}
function zoomTo(scale,at){
  camera.scale=Math.max(.1,Math.min(180,scale));
  if(!view3d)hoverWorld=unproject(at.x,at.y);
  draw();
}
function dragMove(e){
  if(!drag){
    if(!view3d){const at=eventPoint(e);hoverWorld=unproject(at.x,at.y);draw();}
    return;
  }
  if(drag.pointerId!==e.pointerId)return;
  const at=eventPoint(e),dx=at.x-drag.x,dy=at.y-drag.y;
  const {action,origin,angle,tilt}=drag;
  if(!drag.moved){
    if(Math.hypot(dx,dy)<6)return;
    drag.moved=true;
  }
  if(action==='mark'){
    if(Math.hypot(dx,dy)>=6)fillPose({...drag.p,yaw:Math.atan2(-dy,dx)});
  }else if(action==='orbit'){
    if(!view3d){
      view3d=true;picking=null;hoverWorld=null;setDimension();renderControls();
    }
    orbitAroundPivot(drag,dx,dy);
    follow=false;$('follow').classList.remove('selected');
    draw();
  }else if(action==='pan'){
    // Move the pivot along screen-right and screen-up at the current orbit angle.
    const right=-dx/origin.scale,up=dy/origin.scale;
    camera.x=origin.x+right*Math.cos(angle)+up*Math.sin(angle)*Math.cos(tilt);
    camera.y=origin.y-right*Math.sin(angle)+up*Math.cos(angle)*Math.cos(tilt);
    camera.z=origin.z+up*Math.sin(tilt);
    follow=false;$('follow').classList.remove('selected');draw();
  }
}
function dragEnd(e){if(!drag||drag.pointerId!==e.pointerId)return;const at=eventPoint(e);
 if(!drag.moved && Math.hypot(at.x-drag.x,at.y-drag.y)<6){
   if(drag.action==='orbit'&&drag.button===0)inspectedPoint=drag.hit;
   if(drag.button===2){if(picking)stopPicking();else openMapMenu(at);}
 }
 if(drag.action==='mark'&&picking&&!view3d){const dx=at.x-drag.x,dy=at.y-drag.y;
  if(Math.hypot(dx,dy)<6){fillPose(null);notice('请拖出至少6像素的箭头，以确定朝向。',true);}
  else {
    fillPose({...drag.p,yaw:Math.atan2(-dy,dx)});
    if(picking==='route'){
      try{addWaypoint(selection);notice(`路线已有 ${waypoints.length} 个点，可继续画下一个。`);}
      catch(error){notice(error.message,true);stopPicking();}
    }else{
      notice(picking==='demo-end'?'已标记搬运终点，请核对位置和朝向后保存。':'箭头已选定；尚未发送机器人指令。请点击重定位或开始执行。');
      stopPicking();
    }
  }
 }drag=null;renderControls();draw();
}
canvas.addEventListener('pointerdown',dragStart);canvas.addEventListener('pointermove',dragMove);canvas.addEventListener('pointerup',dragEnd);
// Some embedded browsers deliver mouse events without PointerEvents.
canvas.addEventListener('mousedown',dragStart);
window.addEventListener('mousemove',e=>{if(drag?.source==='mousedown')dragMove(e);});
window.addEventListener('mouseup',e=>{if(drag?.source==='mousedown')dragEnd(e);});
const mapMenu=$('map-menu');
function endMarking(){
  if(drag?.action==='mark')fillPose(null);
  drag=null;
  stopPicking();
}
canvas.addEventListener('contextmenu',e=>e.preventDefault());
function openMapMenu(at){
  const focusButton=$('focus-point');
  focusButton.disabled=!inspectedPoint;
  mapMenu.hidden=false;
  mapMenu.style.left=Math.max(0,Math.min(at.x,canvas.clientWidth-mapMenu.offsetWidth))+'px';
  mapMenu.style.top=Math.max(0,Math.min(at.y,canvas.clientHeight-mapMenu.offsetHeight))+'px';
  (focusButton.disabled?$('fit-map'):focusButton).focus({preventScroll:true});
}
function closeMapMenu(){
  mapMenu.hidden=true;
  canvas.focus({preventScroll:true});
}
$('focus-point').onclick=()=>{
  if(inspectedPoint){
    [camera.x,camera.y,camera.z]=inspectedPoint.point;
    follow=false;$('follow').classList.remove('selected');draw();
  }
  closeMapMenu();
};
$('fit-map').onclick=()=>{$('fit').click();closeMapMenu();};
document.addEventListener(window.PointerEvent?'pointerdown':'mousedown',e=>{
  if(!mapMenu.hidden&&!mapMenu.contains(e.target))mapMenu.hidden=true;
},true);
mapMenu.addEventListener('focusout',e=>{if(!mapMenu.contains(e.relatedTarget))mapMenu.hidden=true;});
canvas.addEventListener('auxclick',e=>e.preventDefault());
canvas.addEventListener('pointercancel',e=>{
  if(!drag||drag.pointerId!==e.pointerId)return;
  if(drag.action==='mark')fillPose(null);
  drag=null;renderControls();draw();
});
canvas.addEventListener('pointerleave',()=>{if(hoverWorld){hoverWorld=null;draw();}});
window.addEventListener('keydown',e=>{
  if(e.key!=='Escape')return;
  if(!mapMenu.hidden)closeMapMenu();
  else endMarking();
});
canvas.addEventListener('wheel',e=>{
  e.preventDefault();
  const unit=e.deltaMode===1?16:e.deltaMode===2?canvas.clientHeight:1;
  zoomTo(camera.scale*Math.exp(-e.deltaY*unit*.0012),eventPoint(e));
},{passive:false});
new ResizeObserver(draw).observe(canvas);
function routeRender(){
 $('waypoints').replaceChildren(...waypoints.map((p,i)=>{const li=document.createElement('li');
 const label=document.createElement('span');label.textContent=`${i+1}. (${p.x.toFixed(2)}, ${p.y.toFixed(2)}) m · ${(p.yaw*180/Math.PI).toFixed(0)}°`;li.append(label);
 const row=document.createElement('div');row.className='row';
 for(const [text,offset] of [['上移',-1],['下移',1],['移除',0]]){const b=document.createElement('button');b.textContent=text;b.disabled=offset!==0&&(i+offset<0||i+offset>=waypoints.length);b.onclick=()=>{if(!offset)waypoints.splice(i,1);else [waypoints[i],waypoints[i+offset]]=[waypoints[i+offset],waypoints[i]];routeRender();renderControls();};row.append(b);}li.append(row);return li;}));
 let length=0;for(let i=1;i<waypoints.length;i++)length+=Math.hypot(waypoints[i].x-waypoints[i-1].x,waypoints[i].y-waypoints[i-1].y);
 $('route-summary').textContent=`${waypoints.length} 个目标 · 点间长度 ${length.toFixed(1)} m（不含当前位置至首点）`;draw();
}
function on(id,fn){$(id).onclick=async()=>{try{await fn();}catch(e){notice(e.message,true);}};}
on('stop-services',()=>command('stop_services'));
on('mapping',()=>command('start_mapping'));on('save-map',async()=>{if(await command('save_mapping',{name:$('map-name').value}))loadLibrary();});
on('select-map',async()=>{if(await command('select_map',{id:$('maps').value})){libraryView=null;libraryCloud=null;newRoute();cloud=await loadCloud();fit();notice('地图已加载，等待定位；也可标记机器人位置与朝向后点击重定位。');localizationFeedback={mapId:state.map,transitionId:state.runtime?.transition_id};render();}});
on('pick-location',()=>pick('location'));on('pick-goal',()=>pick('goal'));on('pick-route',()=>pick('route'));on('stop-picking',stopPicking);
for(const id of ['relocate','demo-relocate']){
  on(id,()=>command('relocate',{map_id:state.map,pose:inputPose()}));
}
on('clear-waypoints',()=>{newRoute();notice('已新建路线，请标记本条路线的目标点。');});
on('save-waypoints',async()=>{
  const name=$('route-name').value.trim(), route=updatingRoute();
  if(await command('save_route',{map_id:state.map,route_id:route?.id||null,name,items:isMulti()?waypoints:[inputPose()]})){
    loadedRouteId=state.last_result?.route_id||null;
    $('saved-routes').value=loadedRouteId||'';renderControls();notice(`“${name}”已保存。`);
  }
});
on('load-waypoints',()=>{
  const route=savedRoutes().find(r=>r.id===$('saved-routes').value);if(!route)throw Error('请选择要加载的路线');
  loadedRouteId=route.id;$('route-name').value=route.name;
  waypoints=route.items.map(p=>({...p}));$('navigation-type').value=waypoints.length===1?'single':'multi';
  selection=waypoints.length===1?{...waypoints[0]}:null;selectionKind=selection?'goal':null;
  stopPicking();routeRender();renderControls();notice(`已加载“${route.name}”，点击开始执行。`);
});
on('execute',()=>command('navigate',{map_id:state.map,goals:isMulti()?waypoints:[inputPose()]}));
for(const op of ['resume','cancel','clear_estop'])if($(op==='clear_estop'?'clear-estop':op))on(op==='clear_estop'?'clear-estop':op,()=>command(op));
for(const id of ['pause','estop-float'])if($(id))$(id).onclick=triggerEstop;
on('two-d',()=>{view3d=false;setDimension();});on('three-d',()=>{view3d=true;picking=null;setDimension();renderControls();});on('fit',()=>{picking=null;fit();renderControls();});on('follow',()=>{picking=null;follow=!follow;$('follow').classList.toggle('selected',follow);render();});
$('navigation-type').onchange=()=>{selection=null;selectionKind=null;stopPicking();routeRender();};
$('maps').onchange=renderControls;
$('saved-routes').onchange=renderControls;
$('route-name').oninput=renderControls;
routeRender();renderControls();poll();startMotionStream();

on('coordinate-apply',()=>{if(libraryView)throw Error('请先返回实时视图');if(['x','y','yaw'].some(k=>$('coordinate-'+k).value.trim()===''))throw Error('请填写坐标和朝向');const values=['x','y','yaw'].map(k=>Number($('coordinate-'+k).value));if(values.some(v=>!Number.isFinite(v)))throw Error('请输入有效坐标');selection={x:values[0],y:values[1],z:0,yaw:values[2]*Math.PI/180};selectionKind=$('coordinate-kind').value;if(selectionKind==='goal'&&isMulti())addWaypoint(selection);renderControls();draw();notice('坐标已标记，尚未发送机器人指令。');});
const toggleDrawerBtn=$('toggle-drawer');
if(toggleDrawerBtn){
  toggleDrawerBtn.onclick=()=>{
    const collapsed=$('navigation-panel').classList.toggle('drawer-collapsed');
    toggleDrawerBtn.textContent=collapsed?'面板':'收起';
    toggleDrawerBtn.setAttribute('aria-expanded',String(!collapsed));
  };
}
const navLiveTab=$('nav-live-tab'),navLibraryTab=$('nav-library-tab');
function setActiveView(view){
  const inLibrary=view==='library';
  if(demoView && view!=='demo'){
    demoSweep=null;
    if(picking==='demo-end')endMarking();
    demoEndDraft=null;
  }
  demoView=view==='demo';
  if(demoView){
    previewGeneration++;
    libraryView=null;libraryCloud=null;picking=null;
    $('navigation-panel').classList.remove('drawer-collapsed');
    toggleDrawerBtn.textContent='收起';
    toggleDrawerBtn.setAttribute('aria-expanded','true');
  }
  $('nav-demo-tab').classList.toggle('active',demoView);
  $('navigation-panel').classList.toggle('demo-view',demoView);
  $('demo-tools').hidden=!demoView;
  $('demo-go').hidden=!demoView;
  $('execute').hidden=demoView;
  $('navigation-panel').hidden=inLibrary;
  $('library-panel').hidden=!inLibrary;
  if(navLiveTab)navLiveTab.classList.toggle('active',view==='live');
  if(navLibraryTab)navLibraryTab.classList.toggle('active',inLibrary);
  if(!inLibrary){render();requestAnimationFrame(()=>{draw();});}
}
if(navLiveTab)navLiveTab.onclick=()=>setActiveView('live');
if(navLibraryTab)navLibraryTab.onclick=()=>setActiveView('library');
$('nav-demo-tab').onclick=()=>setActiveView('demo');
function demoMap(){
  const matches=state?.maps?.filter(map=>map.name==='demo')||[];
  return matches.length===1?matches[0]:null;
}
function demoEndpoint(){
  return demoEndDraft || state?.demo_endpoint;
}
function renderDemoEndpoint(loaded,editable){
  const end=demoEndpoint(), drawing=picking==='demo-end';
  $('demo-end-state').textContent=demoEndDraft?'尚未保存':loaded && end?'已保存':'';
  $('demo-end-pose').textContent=!loaded?'请先加载 demo 地图。':
    drawing?'按下确定终点，拖动箭头设置到达朝向。':
    end?`X ${end.x.toFixed(2)} m · Y ${end.y.toFixed(2)} m · 朝向 ${(end.yaw*180/Math.PI).toFixed(1)}°`:
    '请选择一种方式标记终点和朝向。';
  $('demo-end-current').disabled=!editable || !state.localized_map || !state.ws_connected || !state.pose;
  $('demo-end-draw').disabled=!editable;
  $('demo-end-draw').classList.toggle('selected',drawing);
  $('demo-end-actions').hidden=!demoEndDraft && !drawing;
  $('demo-end-save').disabled=!editable || !demoEndDraft || drawing;
  $('demo-end-cancel').disabled=busy;
}
on('demo-end-current',()=>{
  demoEndDraft={...state.pose};
  stopPicking();
  notice('已记录机器人此刻的位置和朝向，请核对后保存。');
});
on('demo-end-draw',()=>pick('demo-end'));
on('demo-end-cancel',()=>{
  demoEndDraft=null;endMarking();notice('已取消终点标记。');
});
on('demo-end-save',async()=>{
  if(await command('save_demo_endpoint',{map_id:state.map,pose:demoEndDraft})){
    demoEndDraft=null;renderControls();draw();
    notice('搬运终点已保存。');
  }
});
function checkDemoLocalization(){
  if(!demoSweep)return;
  const {mapId,transition,at}=demoSweep, runtime=state.runtime;
  if(!demoView || state.estop_active || state.localized_map || runtime.active_map_id!==mapId ||
     runtime.transition_id!==transition || runtime.desired_mode!=='navigation'){
    demoSweep=null;
    return;
  }
  if(performance.now()<at || busy || runtime.current_mode!=='localizing')return;
  demoSweep=null;
  notice('正在左右转头补扫，随后回正。');
  command('demo_localize_scan',{map_id:mapId,transition_id:transition});
}
on('demo-mark',()=>{
  demoSweep=null;
  pick('location');
});
function renderDemoControls(){
  if(!demoView)return;
  const map=demoMap(), runtime=state?.runtime;
  const loaded=!!map && runtime?.active_map_id===map.id && runtime.desired_mode==='navigation';
  const localized=!!state?.localized_map && state.localized_map===runtime?.active_map_id;
  const active=!!state?.goal || ['mapping','navigating','paused'].includes(state?.mode);
  const available=connected && state?.bridge && !busy && !state.services_starting && !active;
  const ready=available && localized && state.mode==='ready';
  const plan=localized?state.demo_plan:null;
  const marking=picking==='location'||selectionKind==='location';
  renderDemoEndpoint(loaded,loaded && available && !marking && $('table-grasp-panel').dataset.active!=='true');
  $('demo-relocation').hidden=!loaded || localized;
  $('demo-mark').disabled=!available || !!demoEndDraft || picking==='demo-end';
  $('demo-relocate').disabled=$('relocate').disabled;
  $('demo-load').disabled=!available || !map?.available || (loaded && state.mode!=='error');
  $('demo-plan').disabled=!ready || !state?.pose;
  $('demo-go').disabled=!ready || !plan || state.estop_active || !!state.control?.stick_active ||
    $('table-grasp-panel').dataset.active==='true';
  const mapName=state?.maps?.find(m=>m.id===state.localized_map)?.name;
  $('demo-location').textContent=localized?'当前定位地图：'+(mapName||state.localized_map):!map?'未找到唯一一张名为 demo 的地图。':!loaded?'等待加载 demo 地图。':
    state.operation==='demo_localize_scan'?'正在左右转头补扫，随后回正。':
    runtime.last_error && !needsRelocalization()?runtime.last_error:
    demoSweep?'自动定位中，10 秒未成功将转头补扫一次。':
    '等待定位。可在地图上从机器人位置拖出朝向箭头，再点「重定位」。';
  const xy=p=>p.x.toFixed(2)+'，'+p.y.toFixed(2);
  if(plan && $('demo-go').dataset.planId!==plan.id){
    $('demo-go').dataset.planId=plan.id;
    focusDemoTarget(plan);
  }
  const scanning=state?.operation==='demo_plan';
  const edgeDistance=plan?.imu_edge_distance == null?'': ' · 目标 IMU 距最近桌沿 '+plan.imu_edge_distance.toFixed(2)+' 米';
  $('demo-target').textContent=scanning?(state.demo_head_phase?'头部补扫 · '+state.demo_head_phase:state.demo_extending?'桌面回波较少，正在原地补扫…':'正在采集现场点云并规划桌前目标…'):plan?'现场桌心（'+xy(plan.table)+'）米 · 高 '+plan.table.height.toFixed(2)+' 米。桌前目标（'+xy(plan.goal)+'）米 · 朝向 '+Math.round(plan.goal.yaw*180/Math.PI)+'° · 距桌心 '+Math.hypot(plan.goal.x-plan.table.x,plan.goal.y-plan.table.y).toFixed(2)+' 米'+edgeDistance+'。':'先扫描现场；回波不足时，正常步态或阻尼制动状态会左右转头补扫。';
  if(plan && state.table_clearance!=null){
    $('demo-target').textContent+=' 当前 IMU 到已扫描的最近桌沿约 '+state.table_clearance.toFixed(2)+' 米。';
  }
  if(!active && !state?.estop_active){
    $('navigation-hint').textContent=!connected?'网页连接中断':!localized?'等待地图定位成功。':!plan?'扫描不足时会左右转头补扫，回正后预览目标。':'黄色箭头为停靠目标，可确认并前往桌前。';
  }
}
on('demo-load',async()=>{
  const map=demoMap();
  if(map && await command('select_map',{id:map.id})){
    if(demoView && !state.localized_map){
      demoSweep={mapId:map.id,transition:state.runtime.transition_id,at:performance.now()+10000};
    }
    cloud=await loadCloud();fit();notice('demo 地图已加载，正在等待自动定位。');
  }
});
function focusDemoTarget(plan){
  const {table,goal}=plan;
  const drawerOpen=canvas.clientWidth>980 && !$('navigation-panel').classList.contains('drawer-collapsed');
  const inset=drawerOpen?$('control-drawer').offsetWidth:0;
  const width=canvas.clientWidth-inset;
  camera.scale=Math.min(150, width/(Math.abs(table.x-goal.x)+2),canvas.clientHeight/(Math.abs(table.y-goal.y)+3));
  camera.x=(goal.x+table.x)/2+inset/(2*camera.scale);
  camera.y=(goal.y+table.y)/2;
  view3d=false;follow=false;
  $('follow').classList.remove('selected');setDimension();
}
on('demo-plan',()=>{
  notice('正在采集现场点云并规划桌前目标…');
  return command('demo_plan');
});
on('demo-go',()=>{
  notice('正在提交预览中的桌前目标…');
  return command('demo_navigate',{plan_id:$('demo-go').dataset.planId,auto_grasp:true});
});
const layerPopover=$('layer-popover');
document.addEventListener('click',e=>{
  if(layerPopover?.open&&!layerPopover.contains(e.target))layerPopover.open=false;
});
for(const [id,key] of [
  ['layer-height','heightColor'],['layer-map','showMap'],['layer-live','showLive'],
  ['layer-live-boost','liveBoost'],['layer-grid','showGrid'],['layer-trajectory','showTrajectory'],
  ['layer-footprint','showFootprint']
]){
  const el=$(id);
  if(el)el.onchange=()=>{viz[key]=el.checked;draw();};
}
const pointSizeInput=$('point-size'),pointSizeVal=$('point-size-val');
if(pointSizeInput){
  pointSizeInput.oninput=()=>{
    viz.pointSize=Number(pointSizeInput.value)||2.2;
    if(pointSizeVal)pointSizeVal.textContent=`${viz.pointSize.toFixed(1)} px`;
    draw();
  };
}
const resetViewBtn=$('reset-view');
if(resetViewBtn){
  resetViewBtn.onclick=()=>{camera.angle=-.65;camera.tilt=.72;fit();};
}
