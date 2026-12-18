'use strict';

const {pick, stopPicking, addWaypoint, setDimension, endMarking} = (()=>{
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
  on('two-d',()=>{view3d=false;setDimension();});on('three-d',()=>{view3d=true;picking=null;setDimension();renderControls();});on('fit',()=>{picking=null;fit();renderControls();});on('follow',()=>{picking=null;follow=!follow;$('follow').classList.toggle('selected',follow);render();});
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

  return {pick, stopPicking, addWaypoint, setDimension, endMarking};
})();
