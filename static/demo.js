'use strict';

let demoSweep = null;
let demoEndDraft = null;
function demoEndpoint(){
  return demoEndDraft || state?.demo_endpoint;
}
function renderDemoEndpoint(loaded,editable){
  const end=demoEndpoint(), drawing=picking==='demo-end';
  $('demo-end-state').textContent=demoEndDraft?'尚未保存':loaded && end?'已保存':'';
  $('demo-end-pose').textContent=!loaded?'请先加载地图。':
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
$('demo-end-settings').ontoggle=()=>{
  if(!$('demo-end-settings').open && picking==='demo-end')endMarking();
  draw();
};
$('demo-map').onchange=()=>{
  demoSweep=null;
  demoTask.reset();
  renderDemoControls();
};

function demoStatus(map,loaded,localized){
  if(!connected || !state.bridge)return ['导航服务未连接'];
  if(state.estop_active)return ['导航急停', '请检查现场和暂停反馈', 'error'];
  const task=demoTask.status();
  if(demoTask.active || demoTask.pending)return task;
  if(busy?.op==='select_map' || state.operation==='select_map')return ['正在加载地图',map?.name];
  if(!map?.available)return ['暂无可用地图'];
  if(!loaded)return ['等待加载地图',map.name];
  if(!localized){
    if(state.operation==='demo_localize_scan')return ['正在转头补扫','完成后自动回正'];
    if(state.error && !needsRelocalization())return ['定位未成功',state.error,'error'];
    return ['正在定位',demoSweep?'10 秒未定位将自动转头补扫':'可在「实时导航」中手动标记位置和朝向'];
  }
  if(task)return task;
  if(!state.demo_endpoint)return ['请设置搬运终点','在「实时导航」中打开「演示搬运终点」'];
  if(state.control?.stick_active)return ['手柄正在控制','松开手柄后可开始演示'];
  if(state.goal || state.mode!=='ready')return ['等待导航空闲'];
  if(!state.pose)return ['已定位，正在获取机器人位置'];
  return ['准备就绪',map.name+' 已定位，可以开始演示','ready'];
}

// Each group corresponds to one step below the map localization row.
const demoStages=[
  ['starting','scanning'],
  ['delivery_endpoint','standby','navigation'],
  ['handoff','connect','hold_pose','carry_preparation','carry_return_to_start',
    'carry_retract_hands','carry_lower_at_sides','carry_level_head','return_to_normal'],
  ['carry_retreat','delivery_navigation'],
  ['open_grippers']
];
function renderDemoProgress(loaded,localized){
  const steps=$('demo-progress').children;
  const stage=demoTask.stage;
  const group=demoStages.findIndex(stages=>stages.includes(stage));
  let completed=localized?1:0;
  let current=loaded && !localized?0:-1;
  if(stage==='complete' && localized){
    completed=steps.length;
  }else if(group>=0 && (demoTask.active || localized)){
    completed=current=group+1;
  }
  for(let i=0;i<steps.length;i++){
    steps[i].classList.toggle('done',i<completed);
    if(i===current)steps[i].setAttribute('aria-current','step');
    else steps[i].removeAttribute('aria-current');
  }
}

function renderDemoControls(){
  if(!state)return;
  const runtime=state.runtime;
  const loaded=!!runtime.active_map_id && runtime.desired_mode==='navigation';
  const active=!!state.goal || ['mapping','navigating','paused'].includes(state.mode);
  const available=connected && state.bridge && !busy && !state.services_starting && !active &&
    !demoTask.active && !demoTask.pending;
  if(!demoView){
    renderDemoEndpoint(loaded,loaded && available && picking!=='location');
    return;
  }
  const map=state.maps.find(m=>m.id===$('demo-map').value);
  const selected=loaded && runtime.active_map_id===map?.id;
  const localized=selected && state.localized_map===map.id;
  $('demo-map').disabled=!available && !demoSweep;
  $('demo-load').disabled=!available || !map?.available;
  $('demo-go').disabled=!available || !localized || !state.pose || !state.demo_endpoint ||
    state.mode!=='ready' || state.estop_active || !!state.control?.stick_active || !demoTask.available;
  $('table-grasp-cancel').hidden=!demoTask.active;
  $('table-grasp-cancel').disabled=demoTask.pending;
  const [phase,detail='',tone='']=demoStatus(map,selected,localized);
  renderDemoProgress(selected,localized);
  $('table-grasp-panel').dataset.tone=tone;
  if($('table-grasp-phase').textContent!==phase)$('table-grasp-phase').textContent=phase;
  if($('table-grasp-feedback').textContent!==detail)$('table-grasp-feedback').textContent=detail;
}

on('demo-load',async()=>{
  const id=$('demo-map').value;
  demoSweep=null;
  demoTask.reset();
  if(await command('select_map',{id})){
    if(demoView && !state.localized_map){
      demoSweep={mapId:id,transition:state.runtime.transition_id,at:performance.now()+10000};
    }
    cloud=await loadCloud();
    fit();
    renderDemoControls();
  }
});
