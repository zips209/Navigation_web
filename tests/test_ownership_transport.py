"""Check the real ROS message contract without creating DDS sockets."""
from concurrent.futures import Future
from pathlib import Path
import sys
from types import SimpleNamespace
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from backend.robot.ownership import ControlOwnership


def make_bridge(result=None,ready=True):
    from rcl_interfaces.msg import SetParametersResult
    from rcl_interfaces.srv import SetParametersAtomically
    states=[];requests=[];future=Future()
    future.set_result(SetParametersAtomically.Response(result=result or SetParametersResult(successful=True)))
    bridge=ControlOwnership.__new__(ControlOwnership);bridge.receive=states.append
    def call(request):requests.append(request);return future
    bridge.client=SimpleNamespace(wait_for_service=lambda **_:ready,call_async=call)
    return bridge,states,requests


def test_success_with_empty_reason_still_applies_acknowledged_revision():
    bridge,states,requests=make_bridge();bridge.release('session:3')
    assert states==[dict(session='session',revision=4,token='session:4',manual=False,stick_active=False)]
    p=requests[0].parameters[0]
    assert p.name=='navigation_release_token' and p.value.string_value=='session:3'


def test_rejected_release_does_not_report_gateway_ownership():
    from rcl_interfaces.msg import SetParametersResult
    bridge,states,_=make_bridge(SetParametersResult(successful=False,reason='new takeover'))
    with pytest.raises(ValueError,match='new takeover'):bridge.release('session:3')
    assert not states


def test_missing_controller_does_not_send_release():
    bridge,states,requests=make_bridge(ready=False)
    with pytest.raises(ValueError,match='未连接'):bridge.release('session:3')
    assert not states and not requests
