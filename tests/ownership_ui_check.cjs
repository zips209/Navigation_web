// Exercise the real control-rendering functions without a robot or HTTP server.
const fs=require('fs'),vm=require('vm'),assert=require('assert');
const source=fs.readFileSync(__dirname+'/../frontend/navigation/app.js','utf8');
const controls=new Map();
function element(id){if(!controls.has(id))controls.set(id,{value:'m',classList:{toggle(){}}});return controls.get(id);}
const context={connected:true,busy:false,libraryView:null,selection:null,selectionKind:null,picking:null,waypoints:[],
  $:element,isMulti:()=>false,updatingRoute:()=>false,savedRoutes:()=>[],
  state:{armed:true,bridge:true,map:'m',localized_map:'m',mode:'paused',goal:{x:1,y:2},control:{manual:true,stick_active:true}}};
vm.createContext(context);
for(const name of ['scanning','needsRelocalization','executionBlockReason','renderControls']){
  const start=source.indexOf('function '+name+'('),end=source.indexOf('\nfunction ',start+1);
  vm.runInContext(source.slice(start,end),context);
}
context.renderControls();
assert(element('resume').disabled);assert(element('navigation-hint').textContent.includes('手柄正在控制'));
context.state.control.stick_active=false;context.renderControls();
assert(!element('resume').disabled);assert(element('execute').disabled);
assert(element('navigation-hint').textContent.includes('保持停止'));
context.state.localized_map=null;context.renderControls();assert(element('resume').disabled);
context.state.localized_map='m';context.state.control.manual=false;context.state.mode='navigating';context.renderControls();
assert(element('resume').disabled);assert(!element('pause').disabled);
context.state.mode='ready';context.state.goal=null;
context.selection={x:1,y:2};context.selectionKind='goal';
context.state.control={manual:true,stick_active:true};context.renderControls();
assert(element('execute').disabled);assert(element('navigation-hint').textContent.includes('松开手柄'));
context.state.control.stick_active=false;context.renderControls();
assert(!element('execute').disabled);

for (const source of ['gateway','remote']) {
  context.state.control={manual:true,stick_active:false,signal_loss:source};
  context.renderControls();
  assert(!element('execute').disabled, 'an explicit new goal must be available after signal loss');
  assert(element('resume').disabled, 'there is no goal to resume');
  context.state.control.stick_active=true;
  context.renderControls();
  assert(element('execute').disabled);
}

context.state={armed:true,bridge:true,map:'m',localized_map:null,mode:'localizing',
  runtime:{current_mode:'localizing',localized:false,last_error:'3D localization fix was lost'}};
context.renderControls();
assert(element('execute').disabled && !element('pick-location').disabled);
assert(element('navigation-hint').textContent.includes('当前地图'));
context.selection={x:1,y:2,yaw:0};context.selectionKind='location';context.renderControls();
assert(!element('relocate').disabled);
