'use strict';

let demoSweep = null;
let demoEndDraft = null;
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
  $('demo-mark').disabled=$('pick-location').disabled || !!demoEndDraft || picking==='demo-end';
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
