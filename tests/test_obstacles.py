from types import SimpleNamespace

import pytest

from obstacles import ObstacleMonitor


def monitor():
    return ObstacleMonitor(dict(base_frame_id='base_link', source_timeout=.8,
                                FrontStop=dict(points=[.2, -.3, .6, -.3, .75, 0., .6, .3, .2, .3])))


def scan(*ranges):
    return SimpleNamespace(header=SimpleNamespace(frame_id='base_link'), range_min=.2, range_max=12.,
                           ranges=ranges, angle_min=0., angle_increment=.1)


def test_laser_hits_do_not_imply_stop_feedback():
    reader = monitor()
    reader.receive_scan(scan(.45, .5, .9, .05, float('inf'), float('nan')))
    info = reader.snapshot()
    assert info['status'] is None
    assert info['scan']['hits'] == [[.45, 0.], [.498, .05]]
    assert info['scan']['nearest'] == pytest.approx(.45)
    assert info['scan']['nearby'] == [[.882, .179]]
    reader.receive_status(SimpleNamespace(data=0))
    assert reader.snapshot()['status'] == 0
    reader.receive_status(SimpleNamespace(data=1))
    reader.receive_scan(scan(.8))
    assert reader.snapshot()['scan']['hits'] == []
    assert reader.snapshot()['scan']['nearest'] is None
    assert reader.snapshot()['status'] == 1


def test_wrong_frame_and_stale_data_do_not_leave_phantom_obstacles(monkeypatch):
    now = 10.
    monkeypatch.setattr('obstacles.time.monotonic', lambda: now)
    reader = monitor()
    msg = scan(.5)
    msg.header.frame_id = 'laser'
    reader.receive_scan(msg)
    assert reader.snapshot()['scan'] is None
    reader.receive_status(SimpleNamespace(data=1))
    now += .5
    reader.receive_scan(scan(.5))
    now += .4
    assert reader.snapshot()['status'] is None
    assert reader.snapshot()['scan']['hits']
    now += .5
    assert reader.snapshot() == dict(scan=None, status=None)


def test_panel_uses_approach_scan_and_its_own_feedback_until_expiry(monkeypatch):
    now = 10.
    monkeypatch.setattr('obstacles.time.monotonic', lambda: now)
    reader = monitor()
    reader.approach = monitor()
    reader.approach.receive_scan(scan(.95))
    now += .5
    reader.receive_scan(scan(.45))
    reader.receive_status(SimpleNamespace(data=1))
    assert reader.snapshot()['approach']
    assert reader.snapshot()['scan']['hits'] == []
    assert reader.snapshot()['status'] is None
    now += .4
    assert reader.snapshot()['scan']['hits'] == [[.45, 0.]]
    assert reader.snapshot()['status'] == 1
