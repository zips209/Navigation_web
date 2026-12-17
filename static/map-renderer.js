'use strict';

const camera = {x:0,y:0,z:0,scale:28,angle:-.65,tilt:.72};
const viz = {heightColor:true,showMap:true,showLive:true,liveBoost:false,showGrid:true,showTrajectory:true,showFootprint:true,pointSize:2.2,robotRadius:0.36};
let hoverWorld = null;
let inspectedPoint = null;

const {draw, fit, setPoseTarget, unproject, hitAt, heightRange, heightColorCss} = (()=>{
  const ctx = canvas.getContext('2d');
  const glCanvas = $('map-gl');
  let poseTarget = null, poseDisplay = null, poseAnimId = 0, poseLastTime = 0;
  function floorZ(x,y){
    const plane=cloud.floor_plane;
    return plane?plane[0]*x+plane[1]*y+plane[2]:0;
  }
  // Navigation overlays use height above the floor. Cloud points already use map Z.
  function overlayPoint(x,y,height=0){
    return [x,y,floorZ(x,y)+height];
  }
  // Only the robot arrow uses absolute IMU Z. Until TF arrives, keep it on the floor.
  function robotZ(p){
    return p.z??floorZ(p.x,p.y);
  }
  function setPoseTarget(p){
    if(!p){poseTarget=null;poseDisplay=null;if(poseAnimId){cancelAnimationFrame(poseAnimId);poseAnimId=0;}draw();return;}
    const next={x:p.x,y:p.y,z:p.z,yaw:p.yaw||0};
    if(!poseDisplay||Math.hypot(next.x-poseDisplay.x,next.y-poseDisplay.y)>1.5){
      poseTarget=next;poseDisplay={...next};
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
    const dx=poseTarget.x-poseDisplay.x,dy=poseTarget.y-poseDisplay.y;
    const dz=poseTarget.z==null||poseDisplay.z==null?0:poseTarget.z-poseDisplay.z;
    const dyaw=Math.atan2(Math.sin(poseTarget.yaw-poseDisplay.yaw),Math.cos(poseTarget.yaw-poseDisplay.yaw));
    if(Math.hypot(dx,dy)<0.002&&Math.abs(dz)<0.002&&Math.abs(dyaw)<0.002){
      poseDisplay={...poseTarget};
    }else{
      poseDisplay={x:poseDisplay.x+dx*alpha,y:poseDisplay.y+dy*alpha,z:dz?poseDisplay.z+dz*alpha:poseTarget.z,yaw:poseDisplay.yaw+dyaw*alpha};
      poseAnimId=requestAnimationFrame(tickPose);
    }
    draw();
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
    function marker(p,label,height=0){
      if(p)consider(overlayPoint(p.x,p.y,height),label,12);
    }
    if(!libraryView){
      if(isMulti())waypoints.forEach((p,i)=>marker(p,'路线点 '+(i+1)));
      const robot=poseDisplay||state?.pose;
      if(robot)consider([robot.x,robot.y,robotZ(robot)],'机器人位置',12);
      marker(state?.goal,'执行目标');
      marker(selection,selectionKind==='location'?'初始位姿':'目标位姿');
      if(demoView){
        marker(demoEndpoint(),'搬运终点');
        const plan=demoTask.showPlan && state?.demo_plan;
        if(plan){
          marker(plan.alignment,'1 米对齐点');
          marker(plan.goal,'目标 · 停靠朝向');
          marker(plan.table,'现场桌心',plan.table.height);
        }
      }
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
      if(follow && poseDisplay && !preview){
        camera.x=poseDisplay.x;camera.y=poseDisplay.y;camera.z=floorZ(camera.x,camera.y);
      }
      if(inspectedPoint && inspectedPoint.scope!==(libraryView||state?.map))inspectedPoint=null;
      const mapPoints=preview?libraryCloud.points:cloud.map,livePoints=preview?null:cloud.live;
      if(!preview&&drawnStatus!==state){
        drawnStatus=state;
        statusGeometry=JSON.stringify([state?.trajectory,state?.planned_path,state?.pose,state?.goal,
          state?.bridge,state?.mode,!!state?.localized_map,state?.task?.arrived]);
      }
      const edits=preview?'':JSON.stringify([multi,multi?waypoints:null,selection,selectionKind,drag?.action==='mark',
        demoView && demoEndpoint(),!!demoEndDraft]);
      const vizKey=JSON.stringify([viz.heightColor,viz.showMap,viz.showLive,viz.liveBoost,viz.showGrid,viz.showTrajectory,viz.showFootprint,viz.pointSize,hoverWorld?.x,hoverWorld?.y,poseDisplay?.x,poseDisplay?.y,poseDisplay?.z,poseDisplay?.yaw]);
      const scene=[w,h,ratio,view3d,camera.x,camera.y,camera.z,camera.scale,camera.angle,camera.tilt,
        demoView,demoView && obstacles,demoView && demoTask.approaching,demoView && demoTask.showPlan && state?.demo_plan?.id,preview,mapPoints,livePoints,cloud.floor_plane,preview?'':statusGeometry,edits,vizKey,inspectedPoint];
      if(drawnScene&&scene.every((value,index)=>value===drawnScene[index]))return;
      drawFrame(w,h,ratio,preview,mapPoints,livePoints,multi);
      drawnScene=scene;
    });
  }
  function drawObstacles(project,pose){
    const scan=obstacles?.scan, stopped=!demoTask.approaching && obstacles?.status===1;
    const count=scan?.hits.length||0;
    $('obstacle-panel').dataset.tone=stopped?'stop':count?'hit':'idle';
    $('obstacle-state').textContent=stopped?'避障停车':!scan?'等待激光':count?'停车区内有障碍':'停车区内无点';
    $('obstacle-range').textContent=count?'最近 '+Math.round(scan.nearest*100)+' cm · '+count+' 点':scan?'前方停车区 · 0 点':'暂无扫描数据';
    $('obstacle-feedback').textContent=demoTask.approaching?'靠桌期间避障已关闭':
      stopped?'导航已要求停车':obstacles?.status===0?'导航未要求停车':'暂无导航反馈';
    const view=$('obstacle-view'), inset=view.getContext('2d');
    inset.clearRect(0,0,view.width,view.height);
    if(!scan)return;
    const color=stopped||count?'#ff646e':'#6ac9ff';
    function plot(context,xy,scale){
      context.save();
      context.beginPath();
      scan.zone.forEach(([x,y],i)=>{
        const p=xy(x,y);
        if(i)context.lineTo(...p);else context.moveTo(...p);
      });
      context.closePath();
      context.fillStyle=color+'24';context.fill();
      context.strokeStyle=color;context.lineWidth=1.5*scale;context.stroke();
      for(const [points,fill,radius] of [[scan.nearby,'#ffbb57',1.7],[scan.hits,'#ff535f',3.6]]){
        context.fillStyle=fill;
        for(const [x,y] of points){
          const [px,py]=xy(x,y);
          context.beginPath();context.arc(px,py,radius*scale,0,2*Math.PI);context.fill();
        }
      }
      context.restore();
    }
    const scale=120/Math.max(...scan.zone.map(p=>p[0]));
    plot(inset,(x,y)=>[114-y*scale,144-x*scale],2);
    inset.fillStyle='#34d399';inset.beginPath();inset.moveTo(114,128);inset.lineTo(126,152);
    inset.lineTo(114,147);inset.lineTo(102,152);inset.closePath();inset.fill();
    if(pose && state.bridge && state.localized_map && state.ws_connected){
      const c=Math.cos(pose.yaw),s=Math.sin(pose.yaw);
      plot(ctx,(x,y)=>project([pose.x+x*c-y*s,pose.y+x*s+y*c,0]),1);
    }
  }
  function drawFrame(w,h,ratio,preview,mapPoints,livePoints,multi){
    const pixelWidth=Math.round(w*ratio),pixelHeight=Math.round(h*ratio);
    if(canvas.width!==pixelWidth||canvas.height!==pixelHeight){
      canvas.width=pixelWidth;canvas.height=pixelHeight;
    }
    if(glEngine)glEngine.render(w,h,ratio,mapPoints,livePoints,preview);
    const projectWorld=projection(w,h);
    const project=preview||!view3d?projectWorld:([x,y,height])=>projectWorld(overlayPoint(x,y,height));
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
      if(preview||viz.showMap)drawPoints2d(projectWorld,w,h,mapPoints,viz.heightColor,preview?'#74d0b6':'#6ba7bd',viz.pointSize,viz.liveBoost&&!preview?0.55:0.95);
      if(!preview&&viz.showLive)drawPoints2d(projectWorld,w,h,livePoints,false,viz.liveBoost?'#ffe066':'#f5c351',viz.pointSize+(viz.liveBoost?1.4:0.5),1);
    }
    if(preview){drawInspectedPoint(project);drawScaleAndGizmo(w,h);return;}
    if(state){
      drawTrajectory(project,state.trajectory);
      drawPlannedPath(project,state.planned_path);
    }
    if(multi){
      const routeStart=state?.pose&&state.bridge&&!!state.localized_map?[[state.pose.x,state.pose.y,0]]:[];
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
    if(demoView)drawObstacles(project,renderPose);
    if(renderPose){
      const current=state.bridge&&(state.mode==='mapping'||!!state.localized_map);
      drawRobotFootprint(project,{...renderPose,z:0},current);
      arrow(projectWorld,{...renderPose,z:robotZ(renderPose)},current?'#34d399':'#6b7c8e',current?(state.mode==='mapping'?'建图位置':'BXI'):'历史位置');
    }
    const demoPlan=demoView && demoTask.showPlan && state?.demo_plan;
    const alignment=demoPlan?.alignment;
    const aligning=alignment && state.goal?.x===alignment.x && state.goal.y===alignment.y;
    if(state?.goal && !aligning)arrow(project,state.goal,'#f5b952','执行目标',{pulse:state.mode==='navigating'});
    if(demoPlan){
      const {table,goal}=demoPlan;
      const center=[table.x,table.y,table.height];
      const [x,y]=project(center);
      const footprint=state.demo_plan.footprint;
      if(footprint?.length){
        const c=Math.cos(goal.yaw),s=Math.sin(goal.yaw);
        const boundary=[...footprint,footprint[0]].map(([x,y])=>[goal.x+c*x-s*y,goal.y+s*x+c*y,0]);
        line(project,boundary,'#f7d070',1.5,[4,3]);
      }
      if(alignment){
        line(project,[[alignment.x,alignment.y,0],[goal.x,goal.y,0]],'#65ddcf',1.5,[4,5]);
        arrow(project,alignment,'#65ddcf','1 米对齐点',{pulse:aligning});
      }
      if(table.outline?.length)line(project,[...table.outline,table.outline[0]].map(([x,y])=>[x,y,table.height]),'#65ddcf',1.5);
      line(project,[center,[goal.x,goal.y,0]],'#65ddcf',1.5,[4,5]);
      ctx.beginPath();ctx.arc(x,y,5,0,2*Math.PI);ctx.fillStyle='#65ddcf';ctx.fill();
      drawPill(x+9,y-23,'现场桌心','#65ddcf');
      if(!state.goal || aligning){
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
    drawDragHud(project,picking==='demo-end'?demoEndDraft:selection);
    drawInspectedPoint(projectWorld);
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
    if(!libraryView)camera.z=floorZ(camera.x,camera.y);
    follow=false;draw();
  }

  return {draw, fit, setPoseTarget, unproject, hitAt, heightRange, heightColorCss};
})();
