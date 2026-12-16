'use strict';
const $ = id => document.getElementById(id);
let state = null, token = '', busy = false, connected = false, cloud = {map:[],live:[],version:-1};
let drag = null;
let waypoints = [], selection = null, picking = null, view3d = false, follow = false;
let libraryView = null, libraryCloud = null, selectionKind = null;
let demoView = false, obstacles = null;
let localizationFeedback = null;
let routeMap = null, loadedRouteId = null;
let streamActive = false, cloudLoading = false;
const canvas = $('map');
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
    notice(demoView?'定位成功，可以开始演示。':'定位成功，当前定位有效。请标记目标点或加载路线后开始执行。');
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
const commandMessages = {
  stop_services:'停止请求已提交，请等待后台状态更新。',
  relocate:'正在重定位，请等待反馈。',
  navigate:'目标已提交，请等待导航反馈。',
  demo_plan:'已匹配小桌，已显示桌前目标。',
  demo_navigate:'已确认桌前目标，到达后切换姿态，抓取成功后继续搬运。',
  pause:'暂停请求已提交。',
  resume:'恢复导航请求已提交。',
  cancel:'结束请求已提交。',
  start_mapping:'建图请求已提交。',
  save_mapping:'地图已保存。',
  save_route:'路线已保存。',
  clear_estop:'急停锁存已解除，可重新开始导航。'
};
function scanning(){
  return ['demo_plan','demo_localize_scan'].includes(busy?.op || state?.operation);
}
async function command(op, args={}){
  if(busy && !(scanning() && ['stop_services','relocate'].includes(op)))return false;
  const current={op};
  busy=current;
  renderControls();
  renderHeader();
  if(op==='stop_services')notice('正在关闭服务…');
  try{
    if(!token)token=(await request('/api/session')).token;
    if(busy!==current)return false;
    const result=await request('/api/command',{
      method:'POST', headers:{'Content-Type':'application/json','X-CSRF-Token':token},
      body:JSON.stringify({op,...args})
    });
    // A superseded scan must never replace the newer command's result.
    if(busy!==current)return false;
    state=result;
    notice(commandMessages[op]||'操作完成。');
    if(op==='relocate')localizationFeedback={mapId:state.map,transitionId:state.runtime?.transition_id};
    render();
    return true;
  }catch(e){
    if(busy===current)notice(e.message,true);
    return false;
  }finally{
    if(busy===current){
      busy=false;
      renderControls();
      renderHeader();
    }
  }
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
  const allowRecovery=control || (connected && !libraryView && state?.bridge && scanning());
  $('stop-services').disabled=!allowRecovery||mode==='idle'||mode==='mapping';
  $('select-map').disabled=!enabled||active||!$('maps').value;
  $('mapping').disabled=!control||!['idle','ready'].includes(mode);
  $('save-map').disabled=!control||mode!=='mapping';
  const canRelocate=needsRelocalization()||(['localizing','ready','error'].includes(mode)&&!state?.goal);
  $('relocate').disabled=!allowRecovery||!state?.map||!canRelocate||!selection||selectionKind!=='location';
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
  $('pick-location').disabled=!allowRecovery||!state?.map||(active&&!needsRelocalization());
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
  es.onerror=()=>{streamActive=false;obstacles=null;draw();};
  es.onmessage=e=>{
    streamActive=true;
    if(!state)return;
    let data;try{data=JSON.parse(e.data);}catch(err){return;}
    obstacles=data.obstacles;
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
  for(const select of [$('maps'),$('demo-map')]){
    if(select.dataset.signature===signature)continue;
    const old=select.value;
    const options=state.maps.map(map=>{
      const option=new Option(map.name+(map.available?'':'（不可用）'),map.id);
      option.disabled=select.id==='demo-map' && !map.available;
      return option;
    });
    select.replaceChildren(...(options.length?options:[new Option('暂无地图','')]));
    const preferred=[old,state.runtime?.active_map_id,state.map,state.maps.find(m=>m.name==='demo')?.id];
    select.value=preferred.find(id=>options.some(o=>o.value===id&&!o.disabled)) || options.find(o=>!o.disabled)?.value || '';
    select.dataset.signature=signature;
  }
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
on('pick-location',()=>pick('location'));on('pick-goal',()=>pick('goal'));on('pick-route',()=>pick('route'));on('stop-picking',()=>stopPicking());
on('relocate',()=>command('relocate',{map_id:state.map,pose:inputPose()}));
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
$('navigation-type').onchange=()=>{selection=null;selectionKind=null;stopPicking();routeRender();};
$('maps').onchange=renderControls;
$('saved-routes').onchange=renderControls;
$('route-name').oninput=renderControls;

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
    resetDemoEndpoint();
    $('demo-end-settings').open=false;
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
  if(demoView && state?.runtime?.active_map_id)$('demo-map').value=state.runtime.active_map_id;
  $('navigation-panel').hidden=inLibrary;
  $('library-panel').hidden=!inLibrary;
  if(navLiveTab)navLiveTab.classList.toggle('active',view==='live');
  if(navLibraryTab)navLibraryTab.classList.toggle('active',inLibrary);
  if(!inLibrary){render();requestAnimationFrame(()=>{draw();});}
}
if(navLiveTab)navLiveTab.onclick=()=>setActiveView('live');
if(navLibraryTab)navLibraryTab.onclick=()=>setActiveView('library');
$('nav-demo-tab').onclick=()=>setActiveView('demo');

document.addEventListener('DOMContentLoaded',()=>{
  routeRender();
  renderControls();
  poll();
  startMotionStream();
});
