from pathlib import Path
import sys
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from bxi_example_py_elf3.motion_velocity_selector import MotionVelocitySelector
from test_adapter import Robot
from backend.navigation.state import Adapter


class Ownership:
    def __init__(self,adapter):
        self.adapter=adapter;self.selector=MotionVelocitySelector();self.tokens=[]
        self.notify()
    def notify(self):self.adapter.receive_ownership(self.selector.state())
    def hand(self,velocity):
        result=self.selector.select('remote_controller',velocity);self.notify();return result
    def release(self,token):
        self.tokens.append(token);self.selector.release(token);self.notify()


@pytest.fixture
def manual(tmp_path):
    a=Adapter(Robot(),tmp_path/'data',tmp_path/'maps');a.refresh()
    a.ownership=Ownership(a)
    a.command('navigate',{'map_id':'m','goals':[{'x':1,'y':2}]})
    a.ownership.hand((1,0,0))
    return a


def test_takeover_pauses_single_and_neutral_stays_paused(manual):
    a=manual
    with a.commands:a._pause_manual()
    assert ('POST','/api/v1/nav/pause',{'data':True}) in a.client.calls
    a.ownership.hand((0,0,0))
    assert a.snapshot()['mode']=='paused'
    assert a.ownership.selector.select('base_link',(1,0,0))==(0,0,0)
    a.command('resume',{})
    assert not a.snapshot()['control']['manual']
    assert a.ownership.selector.select('base_link',(.2,0,0))==(.2,0,0)


def test_active_stick_resume_does_not_send_resume(manual):
    with pytest.raises(ValueError,match='松开'):manual.command('resume',{})
    assert ('POST','/api/v1/nav/pause',{'data':False}) not in manual.client.calls


def test_manual_tour_pause_preserves_progress_and_resume_endpoint(manual):
    a=manual;a.kind='multi';a.tour=a.client.tour={'state':'running','current_idx':2,'total':5}
    with a.commands:a._pause_manual()
    assert ('POST','/api/v1/tour/pause',{}) in a.client.calls
    assert a.snapshot()['task']['arrived']==2
    a.ownership.hand((0,0,0));a.command('resume',{})
    assert ('POST','/api/v1/tour/resume',{}) in a.client.calls
    assert a.tour['current_idx']==2


def test_resume_rest_failure_keeps_manual_and_never_releases(manual):
    a=manual;a.ownership.hand((0,0,0));original=a.client.request
    def failing(method,path,body=None,timeout=10):
        if path=='/api/v1/nav/pause' and body=={'data':False}:raise ValueError('backend failed')
        return original(method,path,body,timeout)
    a.client.request=failing
    with pytest.raises(ValueError,match='backend failed'):a.command('resume',{})
    assert not a.ownership.tokens and a.control_state['manual']


def test_new_takeover_during_rest_resume_cannot_be_overridden(manual):
    a=manual;a.ownership.hand((0,0,0));original=a.client.request
    def racing(method,path,body=None,timeout=10):
        if path=='/api/v1/nav/pause' and body=={'data':False}:
            a.ownership.hand((0,1,0));a.ownership.hand((0,0,0))
        return original(method,path,body,timeout)
    a.client.request=racing
    with pytest.raises(ValueError,match='状态已变化'):a.command('resume',{})
    assert a.control_state['manual']
    assert [c for c in a.client.calls if c[0]=='POST'][-1]==('POST','/api/v1/nav/pause',{'data':True})


def test_stale_callback_cannot_repause_after_successful_release(manual):
    a=manual;a.ownership.hand((0,0,0));stale=dict(a.control_state)
    a.command('resume',{});a.receive_ownership(stale)
    count=len(a.client.calls)
    with a.commands:a._pause_manual()
    assert len(a.client.calls)==count
    assert not a.control_state['manual']


def test_pause_failure_retries_without_releasing_motion(manual):
    a=manual;original=a.client.request
    def failing(*args,**kwargs):raise ValueError('offline')
    a.client.request=failing
    with pytest.raises(ValueError):a._pause_manual()
    assert not a._manual_pause_done
    a.ownership.hand((0,0,0));assert a.ownership.selector.select('base_link',(1,0,0))==(0,0,0)
    a.client.request=original;a._pause_manual();assert a._manual_pause_done


def test_idle_manual_can_start_new_goal_without_replaying_old_task(manual):
    a=manual;a.ownership.hand((0,0,0));a.goal=None;a.kind=None;a.nav={'state':'idle'}
    assert a.snapshot()['mode']=='ready'
    a.command('navigate',{'map_id':'m','goals':[{'x':3,'y':4}]})
    assert not a.control_state['manual'];assert a.goal['x']==3


def test_restarted_web_receives_latched_manual_and_pauses_existing_tour(tmp_path):
    a=Adapter(Robot(),tmp_path/'data',tmp_path/'maps')
    a.client.tour={'state':'running','current_idx':1,'total':3};a.refresh()
    s=MotionVelocitySelector();s.select('remote_controller',(1,0,0));s.select('remote_controller',(0,0,0))
    a.receive_ownership(s.state());a._pause_manual()
    assert ('POST','/api/v1/tour/pause',{}) in a.client.calls


def test_restarted_web_shows_existing_single_task_during_takeover(tmp_path):
    adapter=Adapter(Robot(),tmp_path/'data',tmp_path/'maps')
    adapter.refresh()
    adapter.receive({'type':'nav.status','payload':{'state':'pursuing'}})
    adapter.ownership=Ownership(adapter)
    adapter.ownership.hand((1,0,0))
    adapter._pause_manual()
    adapter.receive({'type':'nav.status','payload':{'state':'paused'}})
    snapshot=adapter.snapshot()
    assert snapshot['mode']=='paused'
    assert snapshot['task']==dict(total=1,arrived=0,status='paused')
    assert ('POST','/api/v1/nav/pause',{'data':True}) in adapter.client.calls


@pytest.mark.parametrize('operation', ['pause', 'resume', 'navigate'])
def test_rejected_navigation_request_preserves_manual_ownership(manual, operation):
    manual.ownership.hand((0, 0, 0))
    original = manual.client.request
    rejected = {
        'pause': ('/api/v1/nav/pause', {'data': True}),
        'resume': ('/api/v1/nav/pause', {'data': False}),
        'navigate': ('/api/v1/nav/goal', None),
    }

    def request(method, path, body=None, timeout=10):
        route, payload = rejected[operation]
        if method == 'POST' and path == route and (payload is None or body == payload):
            return {'accepted': False, 'message': '后台拒绝'}
        return original(method, path, body, timeout)

    manual.client.request = request
    with pytest.raises(ValueError, match='后台拒绝'):
        if operation == 'pause':
            manual._pause_manual()
        else:
            manual.command(operation, {'map_id': 'm', 'goals': [{'x': 4, 'y': 5}]})
    assert not manual.ownership.tokens
    assert manual.control_state['manual']
    if operation == 'pause':
        assert not manual._manual_pause_done
