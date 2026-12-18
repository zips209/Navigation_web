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
