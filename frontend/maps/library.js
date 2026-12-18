'use strict';
let catalog={maps:[],sources:[]}, thumbnails=new Map(), previewGeneration=0;
const libraryTools=document.createElement('div');libraryTools.className='library-view-tools';libraryTools.hidden=true;
libraryTools.innerHTML='<span id="library-view-detail">只读预览</span><label>密度 <select id="library-quality"><option value="low">快速 · 3万点</option><option value="normal" selected>标准 · 12万点</option><option value="high">精细 · 30万点</option></select></label><button id="library-live">返回实时视图</button>';
$('viewport').before(libraryTools);
function libraryMessage(text,error=false){$('library-message').textContent=text;$('library-message').classList.toggle('error',error);}
async function loadLibrary(){
  try{catalog=await request('/api/library/maps');renderLibrary();}
  catch(e){libraryMessage('地图库无法读取：'+e.message,true);}
}
function renderLibrary(){
  const readable=catalog.maps.filter(m=>m.readable).length;
  $('library-count').textContent=catalog.maps.length;
  const navCount=$('nav-library-count');if(navCount)navCount.textContent=catalog.maps.length;
  $('library-coverage').textContent=catalog.complete?`已扫描全部配置目录：${readable} 张地图可预览。`:`目前发现 ${catalog.maps.length} 条地图记录，其中 ${readable} 张可预览。官方地图目录尚未完全接入，不能保证这是全部地图。`;
  $('library-sources').replaceChildren(...catalog.sources.map(s=>{const row=document.createElement('p');row.textContent=`${s.readable?'可读取':'不可读取'} · ${s.path} · ${s.readable?s.count+' 个 PCD':s.error}`;return row;}));
  const filter=$('library-search').value.toLowerCase();
  const items=catalog.maps.filter(m=>(m.name+' '+m.filename).toLowerCase().includes(filter));
  $('library-cards').replaceChildren(...items.map(m=>{
    const card=document.createElement('div');card.className='map-card';
    const thumb=document.createElement('canvas');thumb.width=320;thumb.height=160;thumb.className='map-thumb';thumb.setAttribute('aria-label',m.name+' 俯视缩略图');card.append(thumb);
    const title=document.createElement('b');title.textContent=m.name;card.append(title);
    const metadata=document.createElement('small');metadata.textContent=m.readable?`${(m.bytes/1048576).toFixed(2)} MB · ${new Date(m.modified*1000).toLocaleString()}`:'服务报告的地图 · 尚未取得 PCD 文件';card.append(metadata);
    const file=document.createElement('small');file.className='map-tag '+(m.kind==='import'?'import':m.navigable?'navigable':'');file.textContent=m.kind==='import'?'导入 PCD · 仅预览':m.navigable?'官方地图 · 支持导航':'官方地图 · 导航文件不完整';card.append(file);
    const button=document.createElement('button');button.className='map-card-action';button.textContent=m.readable?'查看完整地图':'文件未接入';button.disabled=!m.readable;button.onclick=()=>openLibraryMap(m);card.append(button);
    if(m.readable){const cached=thumbnails.get(m.id);if(cached?.fingerprint===m.fingerprint)paintThumbnail(thumb,cached.points);else{const obs=new IntersectionObserver(async entries=>{if(!entries.some(e=>e.isIntersecting))return;obs.disconnect();try{const data=await thumbnailRequest(m.id);thumbnails.set(m.id,data);paintThumbnail(thumb,data.points);}catch(e){paintPlaceholder(thumb,'预览待加载');}}, {rootMargin:'200px'});obs.observe(thumb);}}
    else paintPlaceholder(thumb,'等待地图文件');
    return card;
  }));
  if(!items.length){const p=document.createElement('p');p.textContent=filter?'没有匹配的地图。':'尚未找到地图文件。可接入官方地图目录，或批量导入 PCD 文件。';$('library-cards').append(p);}
}
let thumbnailQueue=Promise.resolve();
function thumbnailRequest(id){const next=thumbnailQueue.then(()=>request('/api/library/cloud?id='+encodeURIComponent(id)+'&quality=thumbnail'));thumbnailQueue=next.catch(()=>{});return next;}
function paintBackdrop(x){const g=x.createRadialGradient(160,80,10,160,80,180);g.addColorStop(0,'#112031');g.addColorStop(1,'#08101a');x.fillStyle=g;x.fillRect(0,0,320,160);x.strokeStyle='rgba(148,163,184,0.08)';x.lineWidth=1;x.beginPath();for(let gx=32;gx<320;gx+=32){x.moveTo(gx,0);x.lineTo(gx,160);}for(let gy=32;gy<160;gy+=32){x.moveTo(0,gy);x.lineTo(320,gy);}x.stroke();}
function paintPlaceholder(c,text){const x=c.getContext('2d');paintBackdrop(x);x.fillStyle='#7f95ab';x.font='500 12.5px -apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif';x.textAlign='center';x.textBaseline='middle';x.fillText(text,160,80);}
function paintThumbnail(c,points){
  const x=c.getContext('2d');paintBackdrop(x);
  if(!points||!points.length)return;
  let xmin=Infinity,xmax=-Infinity,ymin=Infinity,ymax=-Infinity;
  for(const p of points){xmin=Math.min(xmin,p[0]);xmax=Math.max(xmax,p[0]);ymin=Math.min(ymin,p[1]);ymax=Math.max(ymax,p[1]);}
  const scale=Math.min(284/(xmax-xmin||1),128/(ymax-ymin||1));
  const [zMin,zSpan]=typeof heightRange==='function'?heightRange(points):[0,2];
  const buckets=8,bins=Array.from({length:buckets},()=>[]);
  for(const p of points){
    const sx=160+(p[0]-(xmin+xmax)/2)*scale,sy=80-(p[1]-(ymin+ymax)/2)*scale;
    const b=Math.max(0,Math.min(buckets-1,Math.floor((((p[2]||0)-zMin)/zSpan)*buckets)));
    bins[b].push(sx,sy);
  }
  for(let b=0;b<buckets;b++){
    const arr=bins[b];if(!arr.length)continue;
    x.fillStyle=typeof heightColorCss==='function'?heightColorCss(b/(buckets-1)):'#5cd6b3';
    for(let i=0;i<arr.length;i+=2)x.fillRect(arr[i],arr[i+1],1.9,1.9);
  }
}
async function openLibraryMap(m){
  const generation=++previewGeneration;
  libraryMessage('正在读取 '+m.name+' 的完整 PCD 并生成预览…');
  try{const data=await request('/api/library/cloud?id='+encodeURIComponent(m.id)+'&quality='+$('library-quality').value);if(generation!==previewGeneration)return;libraryView=m;libraryCloud=data;libraryTools.hidden=false;selection=null;picking=null;follow=false;waypoints=[];if(typeof setActiveView==='function')setActiveView('live');routeRender();fit();render();$('empty').style.display='none';libraryMessage(`正在查看 ${m.name}。原始 ${data.point_count.toLocaleString()} 点，显示 ${data.displayed.toLocaleString()} 点；机器人当前定位地图没有改变。`);}
  catch(e){libraryMessage(e.message,true);}
}
function renderLibraryViewer(){libraryTools.hidden=!libraryView;if(!libraryView)return;$('map-title').textContent=libraryView.name+' · 已保存地图';$('cloud-count').textContent=`原始 ${libraryCloud.point_count.toLocaleString()} · 预览 ${libraryCloud.displayed.toLocaleString()} 点`;$('library-view-detail').textContent=`${libraryCloud.encoding} · X ${(libraryCloud.bounds[0][1]-libraryCloud.bounds[0][0]).toFixed(1)} m × Y ${(libraryCloud.bounds[1][1]-libraryCloud.bounds[1][0]).toFixed(1)} m · 只读预览`;$('empty').style.display='none';}
$('library-live').onclick=()=>{previewGeneration++;libraryView=null;libraryCloud=null;libraryTools.hidden=true;$('library-view-detail').textContent='只读预览';$('cloud-count').textContent=`地图 ${cloud.map.length.toLocaleString()} · 实时 ${cloud.live.length.toLocaleString()} 点`;$('empty').style.display=cloud.map.length+cloud.live.length?'none':'flex';fit();render();};
$('library-quality').onchange=()=>{if(libraryView)openLibraryMap(libraryView);};
$('library-search').oninput=renderLibrary;
$('library-refresh').onclick=async()=>{if(await command('library_refresh'))await loadLibrary();};
$('library-import').onclick=()=>$('library-files').click();
$('library-files').onchange=async()=>{
  const files=[...$('library-files').files];let success=0,failures=[];$('library-import').disabled=true;
  try{if(!token)token=(await request('/api/session')).token;for(const [index,file] of files.entries()){
    libraryMessage(`导入 ${index+1}/${files.length}：${file.name}`);
    try{await request('/api/library/import',{method:'POST',headers:{'X-CSRF-Token':token,'X-Filename':encodeURIComponent(file.name),'Content-Type':'application/octet-stream'},body:file});success++;}
    catch(e){failures.push(file.name+'：'+e.message);}
  }}catch(e){failures.push(e.message);}finally{$('library-import').disabled=false;$('library-files').value='';await loadLibrary();libraryMessage(`已导入 ${success}/${files.length} 个文件。${failures.join('；')}`,failures.length>0);}
};
loadLibrary();
