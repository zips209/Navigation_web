import base64
import gzip
import io
import json
import os
from pathlib import Path
import struct
import sys
import threading
from urllib.request import Request,urlopen
from urllib.error import HTTPError
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from backend.navigation.state import Adapter
from backend.robot.perception.pcd import read_xyz,lzf_decode
from backend.server import Server

HEADER='VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 3\nHEIGHT 1\nPOINTS 3\nDATA '
POINTS=np.array([[1,2,3,4],[-2,0,8,5],[np.nan,1,2,0]],dtype='<f4')

@pytest.mark.parametrize('encoding',['ascii','binary','binary_compressed'])
def test_pcd_formats_and_nonfinite_filter(tmp_path,encoding):
    if encoding=='ascii':payload=b'1 2 3 4\n-2 0 8 5\nnan 1 2 0\n'
    elif encoding=='binary':payload=POINTS.tobytes()
    else:
        raw=POINTS.T.copy().tobytes()
        literal=b''.join(bytes([len(raw[i:i+32])-1])+raw[i:i+32] for i in range(0,len(raw),32))
        payload=struct.pack('<II',len(literal),len(raw))+literal
    p=tmp_path/'map.pcd';p.write_bytes((HEADER+encoding+'\n').encode()+payload)
    xyz,fmt,count=read_xyz(p)
    np.testing.assert_array_equal(xyz,POINTS[:2,:3]);assert count==3;assert fmt==encoding

def test_lzf_overlapping_reference_and_bad_offset():
    assert lzf_decode(b'\x02abc\x80\x02',9)==b'abcabcabc'
    with pytest.raises(ValueError):lzf_decode(b'\x20\x00',3)

class Robot:
    def __init__(self):
        self.calls=[];self.routes={'default':{'id':'default','name':'','waypoints':[]}}
        self.runtime={'current_mode':'navigation','desired_mode':'navigation','transition_id':'v1','active_map_id':'m','localized':True,'driver_healthy':True}
        self.tour={'state':'idle','total':0,'current_idx':0}
    def request(self,method,path,body=None,timeout=10):
        self.calls.append((method,path,body))
        if path=='/api/v1/runtime/status':return dict(self.runtime)
        if path=='/api/v1/mapping/status':return {'state':'idle'}
        if path=='/api/v1/tour/status':return dict(self.tour)
        if path=='/api/v1/maps':return {'maps':[{'id':'m','name':'test','navigation_ready':True}]}
        if path.endswith('/routes'):
            if method=='GET':return {'routes':list(self.routes.values())}
            route={'id':'custom','name':body['name'],'waypoints':[]};self.routes['custom']=route;return route
        if '/routes/' in path:
            route_id=path.rsplit('/',1)[1]
            if method=='GET':return self.routes[route_id]
            self.routes[route_id]={'id':route_id,**body};return {}
        if path.endswith('/tour/start'):self.tour={'state':'running','current_idx':0,'total':len(body['waypoint_ids'])}
        return {'accepted':True}

@pytest.fixture
def adapter(tmp_path):
    a=Adapter(Robot(),tmp_path/'data',tmp_path/'maps');a.refresh();return a

def test_demo_endpoint_without_routes(adapter, tmp_path, monkeypatch):
    from backend.demo.workbench import WorkbenchGrasp

    config=tmp_path/'grasp.json'
    config.write_text('{"delivery": true}')
    grasp=WorkbenchGrasp(adapter, config)
    adapter.demo_plan={'id':'plan','map_id':'m'}
    adapter.client.calls.clear()
    with pytest.raises(ValueError, match='演示终点'):
        grasp.start({'plan_id':'plan'},skip_grasp=True)

    pose={'x':1.1,'y':-.7,'yaw':2.4}
    saved=adapter.command('save_demo_endpoint',{'map_id':'m','pose':pose})
    assert saved['demo_endpoint']==pose
    assert adapter.demo_endpoint('other') is None
    assert Adapter(adapter.client,adapter.data_root).demo_endpoint('m')==pose
    captured={}
    monkeypatch.setattr(grasp,'run',lambda job,cfg,plan: captured.update(cfg))
    monkeypatch.setattr(threading.Thread,'start',threading.Thread.run)
    grasp.start({'plan_id':'plan'},skip_grasp=True)
    assert captured['delivery']=={'map_id':'m','goal':pose}
    assert adapter.client.calls==[]

def test_multi_route_preserves_default_and_headings(adapter):
    goals=[{'x':1,'y':2,'yaw':1.5},{'x':3,'y':4,'yaw':-.7}]
    s=adapter.command('navigate',{'map_id':'m','goals':goals})
    assert s['mode']=='navigating';assert s['task']['total']==2
    assert adapter.client.routes['default']['waypoints']==[]
    tour=[c for c in adapter.client.calls if c[1].endswith('/tour/start')][-1][2]
    assert tour['waypoint_headings']=={'p_0':1.5,'p_1':-.7};assert tour['route_id']=='custom'
    adapter.command('pause',{});adapter.command('resume',{});adapter.command('cancel',{})
    assert [c[1] for c in adapter.client.calls if c[0]=='POST'][-3:]==['/api/v1/tour/pause','/api/v1/tour/resume','/api/v1/tour/stop']

def test_single_resume_and_completion(adapter):
    adapter.command('navigate',{'map_id':'m','goals':[{'x':1,'y':2,'yaw':.8}]})
    adapter.command('resume',{})
    assert ('POST','/api/v1/nav/pause',{'data':False}) in adapter.client.calls
    adapter.receive({'type':'nav.status','payload':{'state':'succeeded'}})
    assert adapter.snapshot()['goal'] is None;assert adapter.snapshot()['mode']=='ready'

def test_transition_discards_old_pose(adapter):
    adapter.receive({'type':'nav.pose','payload':{'x':2,'y':1,'yaw':0,'transition_id':'v1'}})
    assert adapter.snapshot()['pose']['x']==2
    adapter.client.runtime.update(transition_id='v2',localized=False,current_mode='localizing')
    adapter.refresh()
    adapter.receive({'type':'nav.pose','payload':{'x':99,'y':1,'yaw':0,'transition_id':'v1'}})
    assert adapter.snapshot()['pose'] is None;assert adapter.snapshot()['mode']=='localizing'

def test_goal_wrong_map_does_not_publish(adapter):
    with pytest.raises(ValueError):adapter.command('navigate',{'map_id':'other','goals':[{'x':1,'y':2}]})
    assert not any(c[0]=='POST' for c in adapter.client.calls)

def test_localization_failure_unlocks_recovery_controls(adapter):
    adapter.client.runtime.update(current_mode='error', desired_mode='navigation',
                                  localized=False, last_error='3D localization fix was lost')
    adapter.refresh()
    snapshot = adapter.snapshot()
    assert snapshot['mode'] == 'error'
    assert not snapshot['services_starting']
    adapter.pending = 'select_map'
    assert adapter.snapshot()['services_starting']

def test_http_readonly_load_and_pcd_import(adapter):
    server=Server(('127.0.0.1',0),adapter);thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
    base='http://127.0.0.1:'+str(server.server_port)
    def req(path,data=None,headers=None):
        with urlopen(Request(base+path,data=data,headers=headers or {})) as r:return r.status,r.read()
    try:
        assert req('/')[0]==200
        assert json.loads(req('/api/state')[1])['bridge']
        full_cloud = json.loads(req('/api/cloud')[1])
        first_cloud = json.loads(req('/api/cloud?map_version=')[1])
        map_version = first_cloud.pop('map_version')
        assert first_cloud == full_cloud
        delta = json.loads(req('/api/cloud?map_version='+map_version)[1])
        assert delta == {'live': full_cloud['live'], 'version': full_cloud['version'],
                         'map_version': map_version}
        assert not any(c[0]=='POST' for c in adapter.client.calls)
        with pytest.raises(HTTPError) as e:req('/api/command',b'{"op":"cancel"}')
        assert e.value.code==403
        with pytest.raises(HTTPError) as e:req('/../bxi_client.py')
        assert e.value.code==404
        token=json.loads(req('/api/session')[1])['token']
        headers={'X-CSRF-Token':token,'X-Filename':'demo.pcd'}
        raw=(HEADER+'ascii\n1 2 3 4\n-2 0 8 5\nnan 1 2 0\n').encode()
        imported=json.loads(req('/api/library/import',raw,headers)[1]);assert imported['preview_only']
        maps=json.loads(req('/api/library/maps')[1])['maps'];assert len(maps)==1;assert not maps[0]['navigable']
        cloud=json.loads(req('/api/library/cloud?id='+imported['id'])[1]);assert cloud['valid_points']==2
        with pytest.raises(HTTPError) as e:req('/api/library/import',b'broken',headers)
        assert e.value.code==400
        assert len(list(adapter.library.imports.glob('*.pcd')))==1
        assert not list(adapter.library.imports.glob('.upload-*'))
    finally:server.shutdown();server.server_close()


def test_cloud_includes_ground_plane_without_changing_world_coordinates(adapter):
    adapter.map_cloud_id = adapter.selected
    plane = [.02, 0., -1.4]
    adapter.map_preview = dict(points=[[2., 1., -.61]], floor_plane=plane)
    full = adapter.cloud('')
    assert full['floor_plane'] == plane
    assert full['map'] == [[2., 1., -.61]]
    adapter.live = [[2., 1., -1.36], [2., 1., -.61]]
    delta = adapter.cloud(full['map_version'])
    assert 'map' not in delta and delta['floor_plane'] == plane
    assert delta['live'] == [[2., 1., -.61]]
    assert adapter.pose_args(dict(x=2., y=1., z=-1.36, yaw=0.)) == dict(x=2., y=1., yaw=0.)

    adapter.runtime['current_mode'] = 'new_mapping'
    adapter.live = [[x, y, -1.2] for x in range(6) for y in range(6)]
    assert adapter.cloud()['floor_plane'] == pytest.approx([0., 0., -1.2])


def test_cloud_delta_sends_a_replaced_map_and_keeps_live_points(adapter):
    adapter.map_cloud_id = adapter.selected
    adapter.grid = [[1, 2, 3]]
    first = adapter.cloud('')
    adapter.live = [[4, 5, 6]]
    adapter.cloud_version += 1
    token = first['map_version']
    assert adapter.cloud(token) == {'live': [[4, 5, 6]], 'version': adapter.cloud_version,
                                    'map_version': token}

    adapter.grid = [[7, 8, 9]]
    replaced = adapter.cloud(token)
    assert replaced['map'] == [[7, 8, 9]]
    assert replaced['live'] == [[4, 5, 6]]
    assert replaced['map_version'] != token
    assert adapter.cloud() == {'map': [[7, 8, 9]], 'live': [[4, 5, 6]],
                               'version': adapter.cloud_version}


def test_preview_prepares_each_file_version_once(adapter, monkeypatch):
    from backend.maps import workflow as library_module

    library = adapter.library
    source = library.imports / 'demo.pcd'
    raw = (HEADER+'ascii\n1 2 3 4\n-2 0 8 5\nnan 1 2 0\n').encode()
    source.write_bytes(raw)
    library.catalog()
    calls = []
    read_xyz_original = library_module.read_xyz

    def count_read(path):
        calls.append(path)
        return read_xyz_original(path)

    monkeypatch.setattr(library_module, 'read_xyz', count_read)
    first = library.cloud('import_demo', 'thumbnail')
    assert library.cloud('import_demo', 'normal') == first
    assert library.cloud('import_demo', 'high') == first
    assert len(calls) == 1

    original = source.stat()
    replacement = source.with_suffix('.tmp')
    replacement.write_bytes(raw.replace(b'1 2 3 4', b'9 2 3 4'))
    os.replace(replacement, source)
    os.utime(source, ns=(original.st_atime_ns, original.st_mtime_ns))
    library.catalog()
    assert library.cloud('import_demo', 'thumbnail')['points'][0] == [9.0, 2.0, 3.0]
    assert len(calls) == 2


def test_tour_finished_clears_task_and_ignores_old_goal_state(adapter):
    adapter.kind='multi';adapter.goal={'x':1,'y':2};adapter.nav={'state':'pursuing'}
    adapter.client.tour={'state':'finished','total':2,'current_idx':1}
    adapter.refresh()
    snapshot=adapter.snapshot()
    assert snapshot['mode']=='ready';assert snapshot['goal'] is None
    assert snapshot['task']['arrived']==2


class MappingRobot(Robot):
    def __init__(self):
        super().__init__()
        self.runtime.update(current_mode='new_mapping',desired_mode='new_mapping',active_map_id='',localized=False)
        self.starts=0;self.status_reads=0;self.session=False

    def request(self,method,path,body=None,timeout=10):
        if path=='/api/v1/mapping/start':
            self.calls.append((method,path,body));self.starts+=1
            return {'accepted':True,'state':'waiting_for_pipeline' if self.starts<3 else 'mapping_started'}
        if path=='/api/v1/mapping/status':
            if self.starts>=3:self.status_reads+=1
            self.session=self.status_reads>=2
            return {'state':'mapping' if self.session else 'idle','session_id':'session-1' if self.session else ''}
        if path=='/api/v1/mapping/save':
            assert self.session,'Saving without an active session'
            self.calls.append((method,path,body))
            return {'accepted':True,'map_id':'saved-map'}
        return super().request(method,path,body,timeout)


def test_cold_mapping_start_waits_for_session_then_saves(tmp_path,monkeypatch):
    robot=MappingRobot();a=Adapter(robot,tmp_path/'data',tmp_path/'maps')
    monkeypatch.setattr(a.stop,'wait',lambda seconds:False)
    a.refresh()
    assert a.snapshot()['mode']=='idle'
    result=a.command('start_mapping',{})
    assert robot.starts==3  # Waiting responses retried; accepted goal is not repeated.
    assert result['mode']=='mapping'
    assert result['mapping']['session_id']=='session-1'
    assert not result['services_starting']
    a.command('save_mapping',{'name':'  测试地图  '})
    assert ('POST','/api/v1/mapping/save',{'name':'测试地图'}) in robot.calls


@pytest.mark.parametrize('name',['','  ',None])
def test_empty_map_name_explained_without_robot_request(adapter,name):
    with pytest.raises(ValueError,match='请先填写地图名称'):
        adapter.command('save_mapping',{'name':name})
    assert not any(c[1]=='/api/v1/mapping/save' for c in adapter.client.calls)


def test_mapping_start_failure_does_not_report_success(adapter):
    from backend.robot.client import ApiError
    original=adapter.client.request
    def request(method,path,body=None,timeout=10):
        if path=='/api/v1/mapping/start':raise ApiError(502,{'error':'mapping_failed'})
        return original(method,path,body,timeout)
    adapter.client.request=request
    with pytest.raises(ApiError):adapter.command('start_mapping',{})
    assert adapter.pending==''
    assert adapter.events[-1]['level']=='error'
    assert not any(e['message']=='建图会话已启动' for e in adapter.events)


def test_mapping_wait_uses_existing_timeout(adapter):
    with pytest.raises(ValueError,match='建图启动尚未完成'):
        adapter.start_mapping(timeout=0)
    assert not any(c[0]=='POST' for c in adapter.client.calls)


@pytest.mark.parametrize('op',['navigate','resume'])
def test_navigation_rechecks_localization_instead_of_cached_ready(adapter,op):
    assert adapter.snapshot()['mode']=='ready'
    adapter.client.runtime['localized']=False
    with pytest.raises(ValueError,match='定位未有效'):
        adapter.command(op,{'map_id':'m','goals':[{'x':1,'y':2}]})
    assert not any(c[0]=='POST' for c in adapter.client.calls)


def test_relocation_clears_old_visuals_and_discards_queued_pose(adapter):
    adapter.pose={'x':99,'y':99,'yaw':0};adapter.trajectory.append([99,99,0]);adapter.live=[[99,99,0]]
    adapter.path=[{'x':99,'y':99}]
    adapter.command('relocate',{'pose':{'x':1,'y':2,'yaw':0}})
    assert adapter.pose is None and not adapter.trajectory and not adapter.path and not adapter.live
    adapter.receive({'type':'nav.pose','payload':{'stamp_ms':adapter._visual_after_ms-1,'x':99,'y':99,'yaw':0}})
    assert adapter.pose is None
    adapter.receive({'type':'nav.pose','payload':{'stamp_ms':adapter._visual_after_ms+1,'x':1,'y':2,'yaw':0}})
    assert adapter.pose['x']==1


def test_disconnected_backend_does_not_claim_localization_valid(adapter):
    adapter.bridge=False
    assert adapter.snapshot()['localized_map'] is None


@pytest.mark.parametrize('mode, frame', [('navigation','map'), ('new_mapping','odom'), ('extend_mapping','map')])
def test_pose_uses_lidar_imu_z_in_display_frame(adapter, mode, frame):
    from types import SimpleNamespace
    from unittest.mock import Mock
    from tf2_ros import ExtrapolationException, LookupException
    from backend.robot.perception.transforms import FrameTransforms

    adapter.runtime['current_mode'] = mode
    adapter._visual_after_ms = 0
    tf = adapter._tf = FrameTransforms.__new__(FrameTransforms)
    def pose(z):
        return SimpleNamespace(transform=SimpleNamespace(translation=SimpleNamespace(z=z)))
    lookup = Mock(side_effect=[pose(-.066), ExtrapolationException(), pose(0.), LookupException()])
    tf.buffer = SimpleNamespace(lookup_transform=lookup)
    event = dict(type='nav.pose', payload=dict(x=2., y=1., yaw=.4, stamp_ms=1234))
    adapter.receive(event)
    target, source, stamp = lookup.call_args.args
    assert (target, source, stamp.nanoseconds) == (frame, 'base_link', 1234000000)
    assert adapter.motion_snapshot()['pose']['z'] == -.066
    assert adapter.pose_args(adapter.pose) == dict(x=2., y=1., yaw=.4)
    adapter.receive(event)
    assert lookup.call_args.args[2].nanoseconds == 0
    assert adapter.snapshot()['pose']['z'] == 0.
    adapter.receive(event)
    assert adapter.motion_snapshot()['pose']['z'] is None
    assert list(adapter.trajectory) == [[2., 1., 0]]


def test_cloud_transform_uses_measurement_time(adapter):
    adapter._visual_after_ms=0
    class Transform:
        def transform(self,points,source,target,stamp_ms=None):
            assert (source,target,stamp_ms)==('odom','map',1234)
            return points+np.array([10,20,0])
    adapter._tf=Transform()
    payload=base64.b64encode(gzip.compress(np.array([1,2,3],dtype='<f4').tobytes())).decode()
    adapter.receive({'type':'nav.cloud','payload':{'frame_id':'odom','stamp_ms':1234,'xyz_b64':payload}})
    assert adapter.live==[[11,22,3]]


def test_websocket_sends_only_application_pings(monkeypatch):
    import websocket
    from backend.robot import client as bxi_client
    clock=[0.0]
    class Socket:
        def __init__(self):self.sent=[];self.closed=False
        def settimeout(self,value):pass
        def send(self,value):self.sent.append(json.loads(value))
        def recv(self):
            clock[0]+=.25
            return '{"type":"nav.pose","payload":{}}'
        def close(self):self.closed=True
    ws=Socket()
    monkeypatch.setattr(websocket,'create_connection',lambda *a,**k:ws)
    monkeypatch.setattr(bxi_client.time,'monotonic',lambda:clock[0])
    client=bxi_client.NavigationClient.__new__(bxi_client.NavigationClient)
    client.host='localhost';client._auth=lambda:{}
    assert len(list(client.events(seconds=6)))==24
    assert ws.closed and ws.sent==[{'type':'ping'}]*6


def test_mapping_does_not_claim_previous_map_is_loaded(adapter):
    adapter.client.runtime.update(current_mode='new_mapping',desired_mode='new_mapping',active_map_id='',localized=False,transition_id='mapping')
    adapter.refresh();adapter.mapping={'state':'mapping','session_id':'session'}
    assert adapter.selected=='m'
    assert adapter.snapshot()['map'] is None
    assert adapter.snapshot()['localized_map'] is None


def test_new_mapping_uses_odom_despite_vendor_grid_label(adapter):
    adapter.runtime.update(current_mode='new_mapping',desired_mode='new_mapping')
    adapter._visual_after_ms=0
    grid=base64.b64encode(gzip.compress(bytes([100]))).decode()
    adapter.receive({'type':'nav.map','payload':{'frame_id':'map','width':1,'resolution':1,'data_b64':grid}})
    cloud=base64.b64encode(gzip.compress(np.array([1,2,3],dtype='<f4').tobytes())).decode()
    adapter.receive({'type':'nav.cloud','payload':{'frame_id':'odom','xyz_b64':cloud}})
    assert adapter.frame=='odom' and adapter.live==[[1,2,3]]
    assert adapter._tf is None


def test_motion_stream_pushes_pose_updates(adapter):
    import threading
    import time
    from urllib.request import urlopen
    from backend.server import Server
    adapter._visual_after_ms=0
    server=Server(('127.0.0.1',0),adapter)
    threading.Thread(target=server.serve_forever,daemon=True).start()
    try:
        events=[]
        def push():
            time.sleep(0.05)
            adapter.receive({'type':'nav.pose','payload':{'x':1.25,'y':2.5,'yaw':0.4}})
        threading.Thread(target=push,daemon=True).start()
        with urlopen(f'http://127.0.0.1:{server.server_port}/api/stream',timeout=3) as resp:
            assert 'text/event-stream' in resp.headers.get('Content-Type','')
            for raw in resp:
                line=raw.decode().strip()
                if line.startswith('data:'):
                    events.append(json.loads(line[5:]))
                    if events[-1]['pose'] and events[-1]['pose']['x']==1.25:
                        break
        assert any(e['pose'] and e['pose']['x']==1.25 and e['pose']['y']==2.5 for e in events)
    finally:
        adapter.stop.set()
        with adapter._stream_cond:adapter._stream_cond.notify_all()
        server.shutdown();server.server_close()


def test_estop_pauses_both_channels_never_disables_and_blocks_navigate(adapter):
    adapter.command('navigate',{'map_id':'m','goals':[{'x':2,'y':1}]})
    snap=adapter.emergency_stop()
    assert snap['estop_active'] is True
    assert not snap['pause_confirmed']
    assert snap['pause_channels']['nav']['request']=='submitted'
    adapter.ws_connected=True
    adapter.receive({'type':'nav.status','payload':{'state':'paused'}})
    assert adapter.snapshot()['pause_confirmed']
    assert ('POST','/api/v1/nav/pause',{'data':True}) in adapter.client.calls
    # Must NEVER switch runtime to idle / disable gait
    assert not any(c[1]=='/api/v1/runtime/mode' for c in adapter.client.calls)
    # Blocks new navigate while estop latched
    with pytest.raises(ValueError,match='急停'):
        adapter.command('navigate',{'map_id':'m','goals':[{'x':3,'y':4}]})
    # Resume cleanly clears estop
    snap2=adapter.command('resume',{})
    assert snap2['estop_active'] is False
    # Multi-point tour estop pauses both tour and nav channels
    adapter.command('navigate',{'map_id':'m','goals':[{'x':1,'y':2},{'x':3,'y':4}]})
    adapter.emergency_stop()
    assert ('POST','/api/v1/tour/pause',{}) in adapter.client.calls
    assert adapter.snapshot()['estop_active'] is True
    snap3=adapter.command('clear_estop',{})
    assert snap3['estop_active'] is False


def test_estop_bypasses_command_lock_and_preempts_inflight_navigate(adapter):
    import threading
    started=threading.Event();proceed=threading.Event()
    original=adapter.client.request
    def slow_goal(method,path,body=None,timeout=10):
        if path=='/api/v1/nav/goal':
            started.set()
            proceed.wait(timeout=3)
        return original(method,path,body,timeout)
    adapter.client.request=slow_goal
    nav_err=[]
    def run_nav():
        try:adapter.command('navigate',{'map_id':'m','goals':[{'x':4,'y':5}]})
        except Exception as exc:nav_err.append(exc)
    t=threading.Thread(target=run_nav);t.start()
    assert started.wait(timeout=2)
    # E-Stop MUST complete immediately without waiting for navigate to release self.commands!
    snap=adapter.emergency_stop()
    assert snap['estop_active'] is True
    proceed.set();t.join(timeout=3)
    assert nav_err and '急停' in str(nav_err[0])
    # Final POST after preempted nav/goal must be a pause
    posts=[c[1] for c in adapter.client.calls if c[0]=='POST']
    assert posts[-1] in ('/api/v1/nav/pause','/api/v1/tour/pause')


def test_pause_failure_distinguishes_nav_and_tour(adapter):
    adapter.kind='multi';adapter.tour={'state':'running'};adapter.nav={'state':'pursuing'}
    request=adapter.api
    def fail_tour(method,path,body=None,timeout=10):
        if path.endswith('/tour/pause'):raise ValueError('unavailable')
        return request(method,path,body,timeout)
    adapter.api=fail_tour
    adapter.ws_connected=True
    snap=adapter.emergency_stop()
    assert snap['pause_channels']['tour']['request']=='failed'
    adapter.receive({'type':'nav.status','payload':{'state':'paused'}})
    snap=adapter.snapshot()
    assert snap['pause_channels']['nav']['state']=='paused' and not snap['pause_confirmed']
    assert adapter.tour['state']=='running'


def test_controller_status_is_independent_of_map_and_gateway(adapter):
    adapter.receive_gait({'current':{'name':'com.bxi.basic_actions/zero_torque'}})
    assert adapter.snapshot()['mode']=='ready' and not adapter.snapshot()['armed']
    adapter.receive_gait({'current':{'name':'com.bxi.basic_actions/normal'}})
    assert adapter.snapshot()['armed']
    adapter.gait_received-=3
    assert adapter.snapshot()['gait'] is None and not adapter.snapshot()['armed']


def test_mapping_save_does_not_delay_manual_pause_or_cancel(adapter):
    from concurrent.futures import ThreadPoolExecutor

    saving, release = threading.Event(), threading.Event()
    request = adapter.client.request

    def delayed_save(method, path, body=None, timeout=10):
        if path.endswith('/mapping/save'):
            saving.set()
            assert release.wait(5)
        return request(method, path, body, timeout)

    adapter.client.request = delayed_save
    adapter.control_state = {'manual': True}
    adapter.goal = {'x': 1, 'y': 1}
    with ThreadPoolExecutor(2) as pool:
        save = pool.submit(adapter.command, 'save_mapping', {'name': 'demo'})
        try:
            assert saving.wait(2)
            assert not adapter.commands.locked()
            with adapter.commands:
                adapter._pause_manual()
            assert adapter._manual_pause_done
            assert pool.submit(adapter.command, 'cancel', {}).result(2)['operation'] == 'save_mapping'
            assert not save.done()
        finally:
            release.set()
        assert save.result(2)['operation'] == ''


@pytest.mark.parametrize('op', ['stop_services', 'relocate'])
def test_scan_can_be_interrupted_without_waiting_for_recenter(adapter, op):
    from concurrent.futures import ThreadPoolExecutor
    from types import SimpleNamespace

    started, release = threading.Event(), threading.Event()

    def scan(allowed, observe, *, finished):
        assert allowed() and not finished()
        started.set()
        assert release.wait(5)
        assert finished()

    adapter.head_scan = SimpleNamespace(sweep=scan)
    adapter.client.runtime.update(current_mode='localizing', localized=False)
    adapter.ws_connected = True
    adapter.receive_gait({'current': {'name': 'com.bxi.basic_actions/normal'}})
    with ThreadPoolExecutor(2) as pool:
        sweep = pool.submit(adapter.command, 'demo_localize_scan', {'map_id': 'm', 'transition_id': 'v1'})
        try:
            assert started.wait(2)
            assert adapter.snapshot()['operation'] == 'demo_localize_scan'
            with pytest.raises(ValueError, match='正在扫描'):
                adapter.command('demo_plan', {})
            result = pool.submit(adapter.command, op, {'pose': {'x': 1, 'y': 2}}).result(2)
            assert result['last_result']['accepted'] and not sweep.done()
            assert adapter.scan_cancel.is_set()
        finally:
            release.set()
        with pytest.raises(ValueError, match='扫描已取消'):
            sweep.result(2)
    assert adapter.snapshot()['operation'] == ''
    assert adapter.last_result == {'accepted': True}


@pytest.mark.parametrize('outcome', ['complete', 'canceled', 'missing', 'changed'])
def test_demo_starts_with_a_fresh_scan(adapter, tmp_path, monkeypatch, outcome):
    from unittest.mock import Mock
    from backend.demo import workbench

    config = tmp_path/'demo.json'
    config.write_text('{"delivery":true}')
    task = workbench.WorkbenchGrasp(adapter, config)
    endpoint = dict(x=2., y=3., yaw=1.)
    adapter.command('save_demo_endpoint', dict(map_id='m', pose=endpoint))
    adapter.demo_plan = {'id': 'old', 'map_id': 'm'}
    scans, executions = [], []

    def scan(op, args):
        assert task.snapshot()['stage'] == 'scanning'
        scans.append(op)
        if outcome == 'canceled':
            task.cancel()
            assert adapter.scan_cancel.is_set()
        if outcome == 'missing':
            raise ValueError('未找到小桌')
        return {'demo_plan': {'id': 'fresh', 'map_id': 'other' if outcome == 'changed' else 'm'}}

    async def execute(job, settings, plan_id, result, directory):
        executions.append((plan_id, settings['delivery'], settings['skip_grasp']))
        result['stage'] = 'complete'

    monkeypatch.setattr(threading.Thread, 'start', threading.Thread.run)
    monkeypatch.setattr(adapter, 'command', scan)
    monkeypatch.setattr(task, 'execute', execute)
    monkeypatch.setattr(workbench, 'subprocess', Mock())
    with pytest.raises(ValueError, match='完成定位'):
        task.start({'map_id': 'other'}, scan=True, skip_grasp=True)
    result = task.start({'map_id': 'm', 'plan_id': 'old'}, scan=True, skip_grasp=True)
    assert scans == ['demo_plan'] and not result['active']
    if outcome == 'complete':
        assert executions == [('fresh', {'map_id': 'm', 'goal': endpoint}, True)]
        assert result['stage'] == 'complete'
    else:
        assert not executions
        assert {'canceled':'任务已取消','missing':'未找到小桌','changed':'定位地图已变化'}[outcome] in result['error']
