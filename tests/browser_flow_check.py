"""Browser-to-adapter flow, with robot REST replaced by an isolated fake."""
import json
from pathlib import Path
import sys
import tempfile
import threading
from playwright.sync_api import sync_playwright
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from backend.navigation.state import Adapter
from backend.server import Server
from test_adapter import Robot

class FlowRobot(Robot):
    def request(self,method,path,body=None,timeout=10):
        if path=='/api/v1/mapping/status':return {'state':'mapping' if self.runtime['current_mode']=='new_mapping' else 'idle','session_id':'mock-session' if self.runtime['current_mode']=='new_mapping' else ''}
        result=super().request(method,path,body,timeout)
        if path=='/api/v1/maps':
            result['maps'].append(dict(id='other', name='另一张地图', navigation_ready=True))
        if method=='PUT' and path=='/api/v1/runtime/mode' and body=={'mode':'idle'}:
            self.runtime.update(current_mode='idle',desired_mode='idle',active_map_id='',localized=False,transition_id='stopped')
        if method=='POST':
            if path.endswith('/mapping/start'):
                self.runtime.update(current_mode='new_mapping',desired_mode='new_mapping',localized=False,transition_id='mapping')
                result={'accepted':True,'state':'mapping_started'}
            elif path.endswith('/mapping/save'):
                self.runtime.update(current_mode='idle',desired_mode='idle',localized=False,transition_id='saved')
                result={'accepted':True,'map_id':'m'}
            elif path.endswith('/activate'):
                self.runtime.update(current_mode='localizing',desired_mode='navigation',active_map_id=path.split('/')[-2],localized=False,transition_id='load')
            elif path.endswith('/initial_pose'):
                self.runtime.update(current_mode='localizing',desired_mode='navigation',localized=False)
            elif path.endswith('/nav/pause'):self.adapter.receive({'type':'nav.status','payload':{'state':'paused' if body['data'] else 'pursuing'}})
            elif path.endswith('/nav/cancel'):self.adapter.receive({'type':'nav.status','payload':{'state':'canceled'}})
            elif path.endswith('/tour/pause'):
                self.tour['state']='paused'
                self.adapter.receive({'type':'nav.tour.status','payload':dict(self.tour)})
            elif path.endswith('/tour/resume'):self.tour['state']='running'
            elif path.endswith('/tour/stop'):self.tour['state']='stopped'
        return result

with tempfile.TemporaryDirectory() as temp,sync_playwright() as p:
    robot=FlowRobot();robot.runtime.update(current_mode='idle',desired_mode='idle',active_map_id='',localized=False)
    a=Adapter(robot,temp);robot.adapter=a;a.refresh()
    server=Server(('127.0.0.1',0),a);threading.Thread(target=server.serve_forever,daemon=True).start()
    server.grasp.config_path=Path(temp)/'demo.json'
    server.grasp.config_path.write_text('{"delivery": true}')
    browser=p.chromium.launch(headless=True,args=['--no-sandbox']);page=browser.new_page(viewport={'width':1440,'height':1000},bypass_csp=True)
    errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
    try:
        page.goto('http://127.0.0.1:'+str(server.server_port))
        page.wait_for_function('() => state?.bridge')
        stop_services=page.locator('.topbar #stop-services')
        assert stop_services.is_disabled()
        assert page.get_by_role('button',name='检查连接').count()==0
        page.get_by_text('新建地图',exact=True).click();page.locator('#mapping').click()
        page.wait_for_function("() => state?.mode==='mapping' && !busy")
        assert stop_services.is_disabled()
        # Marking is a local edit: both single and multi work during mapping,
        # while navigation remains unavailable until localization is valid.
        writes_before=len([c for c in robot.calls if c[0]=='POST'])
        for kind,button in [('single','pick-goal'),('multi','pick-route')]:
            page.locator('#navigation-type').select_option(kind)
            page.locator('#'+button).click()
            page.evaluate("() => $('map').scrollIntoView({block:'center',behavior:'instant'})")
            box=page.locator('#map').bounding_box()
            for dx in ([.4] if kind=='single' else [.4,.6]):
                x=box['x']+box['width']*dx;y=box['y']+box['height']*.5
                page.mouse.move(x,y);page.mouse.down();page.mouse.move(x+40,y-10,steps=6);page.mouse.up()
            assert page.locator('#execute').is_disabled()
            if kind=='single':assert page.evaluate("() => selectionKind==='goal'")
            else:
                assert page.evaluate('() => waypoints.length')==2
                page.locator('#stop-picking').click()
        assert len([c for c in robot.calls if c[0]=='POST'])==writes_before
        page.locator('#navigation-type').select_option('single')
        page.locator('#map-name').fill('浏览器验证');page.locator('#save-map').click()
        page.wait_for_function("() => state?.mode==='idle' && !busy")
        page.locator('#select-map').click()
        page.wait_for_function("() => state?.mode==='localizing' && !busy")
        assert page.locator('#pick-location').is_enabled()
        page.get_by_text('输入坐标与朝向',exact=True).click()
        page.locator('#coordinate-x').fill('1.25');page.locator('#coordinate-y').fill('-0.5');page.locator('#coordinate-yaw').fill('90')
        page.locator('#coordinate-apply').click();page.locator('#relocate').click()
        page.wait_for_function("() => !busy && localizationFeedback!==null")
        assert '等待反馈' in page.locator('#notice').inner_text()
        assert page.locator('#execute').is_disabled()
        robot.runtime.update(current_mode='navigation',localized=True);a.refresh()
        page.wait_for_function("() => state?.mode==='ready' && !busy")
        assert '定位成功' in page.locator('#notice').inner_text()
        assert page.evaluate('() => selection===null && localizationFeedback===null')
        # Subsequent polls must not replace a newer user notice with old success.
        page.evaluate("() => {notice('新的操作提示');render();}")
        assert page.locator('#notice').inner_text()=='新的操作提示'
        # A failed localization and a changed map both finish the pending notice.
        page.evaluate("() => {localizationFeedback={mapId:state.map,transitionId:state.runtime.transition_id};state.error='定位匹配失败';render();}")
        assert page.locator('#notice').inner_text()=='定位匹配失败'
        page.evaluate("() => {state.error='';localizationFeedback={mapId:'old-map',transitionId:'old'};render();}")
        assert '地图已切换' in page.locator('#notice').inner_text()
        assert ('POST','/api/v1/nav/initial_pose',{'x':1.25,'y':-.5,'yaw':1.5707963267948966}) in robot.calls
        # The endpoint is local to this map. Editing it never calls the robot.
        assert page.locator('#demo-end-settings').is_hidden()
        page.locator('#nav-demo-tab').click()
        assert page.locator('#demo-map + .demo-field-label + #demo-end-settings + #demo-load + #demo-model + #demo-go').is_visible()
        assert page.locator('#demo-end-settings').bounding_box()['height']==page.locator('#demo-map').bounding_box()['height']
        page.locator('#demo-end-settings summary').click()
        assert page.locator('#demo-end-current').is_disabled()
        a.ws_connected=True
        a.receive({'type':'nav.pose','payload':{'x':1.2,'y':-.8,'yaw':-.75}})
        start=len(robot.calls)
        page.locator('#demo-end-current').click()
        a.receive({'type':'nav.pose','payload':{'x':2,'y':1,'yaw':0}})
        page.wait_for_function('() => state.pose.x===2')
        page.locator('#demo-end-save').click()
        page.wait_for_function('() => !busy && !demoEndDraft')
        assert a.demo_endpoint('m')=={'x':1.2,'y':-.8,'yaw':-.75}
        page.locator('#demo-end-current').click()
        page.locator('#demo-end-cancel').click()
        assert page.evaluate('() => demoEndpoint().x')==1.2
        page.locator('#demo-end-draw').click()
        box=page.locator('#map').bounding_box()
        x=box['x']+box['width']/2-84;y=box['y']+box['height']/2+56
        origin=page.evaluate('() => [camera.x-84/camera.scale,camera.y-56/camera.scale]')
        page.mouse.move(x,y);page.mouse.down();page.mouse.move(x,y-50,steps=5);page.mouse.up()
        page.locator('#demo-end-save').click()
        page.wait_for_function('() => !busy && !demoEndDraft')
        point=Adapter(robot,temp).demo_endpoint('m')
        assert [point['x'],point['y']]==origin and point['yaw']==1.5707963267948966
        assert robot.calls[start:]==[]
        page.locator('#demo-end-draw').click()
        page.locator('#demo-map').select_option('other')
        assert page.locator('#demo-end-draw').is_disabled()
        assert page.evaluate('() => !picking && !demoEndpoint()')
        page.locator('#demo-map').select_option('m')
        assert page.locator('#demo-end-state').inner_text()=='已保存'
        page.locator('#demo-end-draw').click()
        page.locator('#nav-live-tab').click()
        assert page.locator('#demo-end-settings').is_hidden()
        assert page.evaluate('() => !selection && !picking')
        page.locator('#coordinate-kind').select_option('goal');page.locator('#coordinate-apply').click()
        page.locator('#route-name').fill('单点验证');page.locator('#save-waypoints').click()
        page.wait_for_function('() => !busy && !!state.last_result.route_id')
        page.locator('#execute').click();page.wait_for_function("() => state?.mode==='navigating' && !busy")
        page.locator('#pause').click();page.wait_for_function("() => state?.mode==='paused' && !busy")
        page.locator('#resume').click();page.wait_for_function("() => state?.mode==='navigating' && !busy")
        page.locator('#cancel').click();page.wait_for_function("() => state?.mode==='ready' && !busy")
        page.locator('#navigation-type').select_option('multi')
        page.locator('#pick-route').click()
        page.evaluate("() => $('map').scrollIntoView({block:'center',behavior:'instant'})")
        box=page.locator('#map').bounding_box()
        for dx,dy in [(0.4,0.4),(0.6,0.5)]:
            x=box['x']+box['width']*dx;y=box['y']+box['height']*dy
            page.mouse.move(x,y);page.mouse.down();page.mouse.move(x+40,y-15,steps=6);page.mouse.up()
        assert page.evaluate('() => waypoints.length')==2
        assert page.evaluate("() => picking==='route'")
        page.locator('#stop-picking').click()
        assert page.locator('#execute').is_enabled()
        page.locator('#execute').click();page.wait_for_function("() => state?.mode==='navigating' && !busy")
        page.locator('#pause').click();page.wait_for_function("() => state?.mode==='paused' && !busy")
        page.locator('#resume').click();page.wait_for_function("() => state?.mode==='navigating' && !busy")
        page.locator('#cancel').click();page.wait_for_function("() => state?.mode==='ready' && !busy")
        assert stop_services.is_enabled()
        stop_services.click()
        page.wait_for_function("() => state?.mode==='idle' && !busy")
        assert stop_services.is_disabled()
        assert ('PUT','/api/v1/runtime/mode',{'mode':'idle'}) in robot.calls
        # Demo offers a selectable map, two actions and live status in the bottom dock.
        from types import SimpleNamespace
        scans=[]
        a.head_scan=SimpleNamespace(sweep=lambda *args,**kwargs: scans.append('sweep'))
        page.locator('#nav-demo-tab').click()
        assert page.locator('#control-drawer button:visible').all_text_contents()==['演示初始化','开始演示']
        assert server.grasp.model_poll is None
        assert page.locator('#demo-model-message').inner_text()=='请先进行演示初始化'
        server.grasp.refresh_model=lambda client, config: server.grasp.model
        page.locator('#demo-map').select_option('other')
        page.locator('#demo-load').click()
        page.wait_for_function("() => !busy && state.runtime.active_map_id==='other'")
        assert ('POST','/api/v1/maps/other/activate',{}) in robot.calls
        page.wait_for_function("() => $('demo-model-message').textContent==='正在连接推理服务器'")
        monitor = server.grasp.model_poll
        assert monitor is not None
        assert page.locator('#demo-go').is_disabled()
        page.locator('#demo-map').select_option('m')
        page.locator('#demo-load').click()
        page.wait_for_function("() => !!demoSweep && state.mode==='localizing'")
        assert page.evaluate("() => demoSweep.at-performance.now()>8000")
        assert server.grasp.model_poll is monitor
        assert not scans
        a.receive_gait({'current':{'name':'com.bxi.basic_actions/normal'}})
        page.evaluate("() => {demoSweep.at=0;checkDemoLocalization();}")
        page.wait_for_function("() => !busy && !demoSweep")
        assert scans==['sweep']
        # A manual initial pose also cancels a still-pending scan.
        page.evaluate("() => {demoSweep={mapId:state.map,transition:state.runtime.transition_id,at:performance.now()+10000};}")
        page.locator('#nav-live-tab').click()
        page.locator('#pick-location').click()
        assert page.evaluate("() => !demoSweep") and page.locator('#demo-end-settings').is_hidden()
        box=page.locator('#map').bounding_box()
        x=box['x']+box['width']/2;y=box['y']+box['height']/2
        page.mouse.move(x,y);page.mouse.down();page.mouse.move(x,y-60,steps=5);page.mouse.up()
        assert page.evaluate("() => selectionKind==='location' && !demoEndDraft")
        page.locator('#relocate').click()
        page.wait_for_function("() => !busy && !!localizationFeedback")
        assert [c for c in robot.calls if c[1].endswith('/initial_pose')][-1][2]['yaw']==1.5707963267948966
        robot.runtime.update(current_mode='navigation',localized=True);a.refresh()
        page.wait_for_function("() => state.mode==='ready' && !selection")
        assert page.locator('#table-grasp-panel').is_hidden()
        # Simulate a head that is still returning to center when the operator
        # submits the arrow. The late scan response must not clear that result.
        started, release = threading.Event(), threading.Event()
        def slow_sweep(allowed, observe, *, finished):
            started.set()
            assert release.wait(8) and finished()
        a.head_scan=SimpleNamespace(sweep=slow_sweep)
        robot.runtime.update(current_mode='localizing',localized=False,transition_id='another')
        a.refresh()
        page.wait_for_function("() => state.runtime.transition_id==='another'")
        a.receive_gait({'current':{'name':'com.bxi.basic_actions/normal'}})
        page.evaluate("() => {command('demo_localize_scan',{map_id:state.map,transition_id:'another'});}")
        try:
            assert started.wait(2)
            assert stop_services.is_enabled()
            page.locator('#pick-location').click()
            page.mouse.move(x,y);page.mouse.down();page.mouse.move(x+50,y,steps=5);page.mouse.up()
            page.locator('#relocate').click()
            page.wait_for_function("() => !busy && !!localizationFeedback", timeout=3000)
            assert a.scan_cancel.is_set()
        finally:
            release.set()
        page.wait_for_function("() => !state.operation")
        assert page.evaluate("() => localizationFeedback?.transitionId==='another'")
        assert [c for c in robot.calls if c[1].endswith('/initial_pose')][-1][2]['yaw']==0
        robot.runtime.update(current_mode='navigation',localized=True)
        a.refresh()
        a.receive({'type':'nav.pose','payload':{'x':2,'y':1,'yaw':0}})
        page.locator('#nav-demo-tab').click()
        from types import SimpleNamespace
        obstacle = dict(status=1, scan=dict(zone=[[.2,-.3],[.75,0],[.2,.3]], hits=[[.54,0.]],
                                          nearby=[[.9,.2]], nearest=.54))
        server.obstacles=SimpleNamespace(snapshot=lambda: obstacle)
        page.wait_for_function("() => $('obstacle-state').textContent==='避障停车'")
        assert page.locator('#obstacle-panel').is_visible()
        assert '54 cm' in page.locator('#obstacle-range').inner_text()
        assert page.evaluate("() => $('obstacle-view').getContext('2d').getImageData(114,58,1,1).data[0]===255")
        obstacle['status']=0
        page.wait_for_function("() => $('obstacle-state').textContent==='停车区内有障碍'")
        obstacle.update(status=None,scan=None)
        page.wait_for_function("() => $('obstacle-state').textContent==='等待激光'")
        launches=[]
        def simulate(job,config,plan_id):
            launches.append((config['scan_map_id'],config['skip_grasp'],plan_id))
            server.grasp.publish(dict(stage='scanning',task_id=job.identifier))
        server.grasp.run=simulate
        for status, message in [('offline','无法连接推理服务器'),('unloaded','请于服务器端加载模型'),
                                ('loading','服务器正在加载模型')]:
            with server.grasp.lock:
                server.grasp.model = dict(state=status, message=message)
            page.wait_for_function("text => $('demo-model-message').textContent === text", arg=message)
            assert page.locator('#demo-go').is_disabled()
            assert page.locator('#demo-load').is_enabled()
        with server.grasp.lock:
            server.grasp.model = dict(state='ready',model_id='demo',model_name='双臂抓取',message='')
        page.wait_for_function("() => !$('demo-go').disabled")
        assert page.locator('#demo-model-name').inner_text()=='双臂抓取'
        page.locator('#demo-go').click()
        page.wait_for_function("() => $('table-grasp-phase').textContent==='正在扫描小桌'")
        assert launches==[('m',False,None)] and page.locator('#demo-go').is_disabled()
        assert page.locator('#control-drawer button:visible').count()==2
        task_id=server.grasp.job.identifier
        with a.lock:
            a.map_cloud_id = a.selected
            a.map_preview = dict(points=[[3., 1., -.61]], floor_plane=[.02, 0., -1.4])
            a.cloud_version += 1
            a.demo_plan = dict(id='side', alignment=dict(x=2.6, y=1, yaw=0), goal=dict(x=3.3, y=1, yaw=0),
                               table=dict(x=4, y=1, height=.75, outline=[[3.6,.6],[4.4,.6],[4.4,1.4],[3.6,1.4]]))
        server.grasp.publish(dict(stage='navigation',task_id=task_id))
        page.wait_for_function("() => $('table-grasp-phase').textContent==='正在前往桌前'")
        assert '1 米处对齐' in page.locator('#table-grasp-feedback').inner_text()
        page.wait_for_function("() => state.demo_plan?.id==='side' && cloud.floor_plane && demoTask.showPlan")
        # Side view at 100 pixels/m. Check rendered marker colors and picked world Z.
        markers = page.evaluate("""async () => {
          follow=false;view3d=true;
          Object.assign(camera,{x:3,y:1,z:-1,scale:100,angle:0,tilt:Math.PI/2});
          draw();
          await new Promise(requestAnimationFrame);
          const ctx=canvas.getContext('2d');
          return [[-100,36],[-40,35],[30,33],[100,-43],[0,-39]].map(([dx,dy])=>{
            const x=canvas.clientWidth/2+dx,y=canvas.clientHeight/2+dy;
            const hit=hitAt({x,y});
            return [hit?.label, Math.round(100*hit?.point[2]), ...ctx.getImageData(x-4,y,1,1).data.slice(0,3)];
          });
        }""")
        assert markers[:4] == [['机器人位置',-136,52,211,153], ['1 米对齐点',-135,101,221,207],
                               ['目标 · 停靠朝向',-133,247,208,112], ['现场桌心',-57,101,221,207]], markers
        assert markers[4][:2] == ['地图点',-61]
        # Only Z changes. The IMU arrow must move independently of the floor overlays.
        for z in (-.06, 0.):
            a._tf = SimpleNamespace(imu_z=lambda frame, stamp: z)
            a.receive({'type':'nav.pose','payload':{'x':2,'y':1,'yaw':0}})
            page.wait_for_function("""z => {
              const x=canvas.clientWidth/2-100, y=canvas.clientHeight/2-(1+z)*100;
              const hit=hitAt({x,y});
              const pixel=canvas.getContext('2d').getImageData(x-4,y,1,1).data;
              return hit?.label==='机器人位置' && hit.point[2]===z && pixel[1]===211 &&
                hitAt({x:x+60,y:canvas.clientHeight/2+35})?.label==='1 米对齐点';
            }""", arg=z, timeout=5000)
        page.locator('#two-d').click()
        assert page.evaluate("() => hitAt({x:canvas.clientWidth/2-100,y:canvas.clientHeight/2})?.label==='机器人位置'")
        server.grasp.publish(dict(stage='table_approach',task_id=task_id,approach_phase='直线接近',edge_distance=.57))
        page.wait_for_function("() => $('table-grasp-phase').textContent.includes('已对齐')")
        assert '直线接近 · 距桌沿 57 厘米' in page.locator('#table-grasp-feedback').inner_text()
        obstacle['status']=1
        page.wait_for_function("() => obstacles.status===1 && $('obstacle-feedback').textContent==='靠桌期间避障已关闭'")
        assert page.locator('#obstacle-state').inner_text() != '避障停车'
        server.grasp.publish(dict(stage='handoff',task_id=task_id,approach_warning='停稳后距桌沿 41.0 厘米，超出 20～25 厘米范围，继续抓取'))
        page.wait_for_function("() => $('obstacle-state').textContent==='避障停车'")
        obstacle['status']=None
        page.wait_for_function("() => $('table-grasp-feedback').textContent.includes('超出 20～25 厘米范围')")
        server.grasp.publish(dict(stage='prompt',task_id=task_id))
        page.wait_for_function("() => $('table-grasp-phase').textContent==='模型正在思考'")
        server.grasp.publish(dict(stage='inference',task_id=task_id,policy_task='左手抓水瓶',wrist='left'))
        page.wait_for_function("() => $('table-grasp-feedback').textContent==='左手抓水瓶'")
        assert '左夹爪反馈验收' in page.locator('#table-grasp-phase').inner_text()
        server.grasp.publish(dict(stage='complete',task_id=task_id,delivery={'status':'arrived'},gripper_stopped=True))
        with server.grasp.lock:
            server.grasp.job=None
        page.wait_for_function("() => $('table-grasp-phase').textContent==='演示完成' && !$('demo-go').disabled")
        assert '夹爪控制已停止' in page.locator('#table-grasp-feedback').inner_text()
        assert not errors,errors
        result={'flows':['mapping start/save','map activation','initial pose','demo endpoint from pose and arrow','route save','single navigate/pause/resume/cancel','multi navigate/pause/resume/stop','stop services from topbar','demo localization sweep and manual pose','one-click demo and live task status'],'errors':errors,'robot':'isolated mock'}
        (Path(__file__).resolve().parents[1]/'validation'/'browser-flow.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
        print(json.dumps(result,ensure_ascii=False))
    finally:a.stop.set();browser.close();server.shutdown();server.server_close()
