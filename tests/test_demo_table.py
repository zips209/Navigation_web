import asyncio
import math
import time
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from backend.demo.table_detection import approach_goals, imu_edge_distance
import numpy as np


FOOTPRINT = [[-.08,-.14],[.383,-.14],[.383,.14],[-.08,.14]]


@pytest.mark.parametrize('bearing', [0, math.pi / 2, math.pi, -math.pi / 2])
def test_approach_tries_robot_side_then_faces_table_from_reachable_side(bearing):
    table = dict(x=2., y=-1., outline=[[1.6,-1.3],[2.4,-1.3],[2.4,-.7],[1.6,-.7]])
    robot = dict(x=2 + 5 * math.cos(bearing), y=-1 + 5 * math.sin(bearing))
    candidates = []

    def planner(x, y, yaw, *, start):
        candidates.append((x, y))
        assert start is None
        if len(candidates) > 1:
            return x + .02, y  # Nav2 may return a nearby free cell.

    alignment, goal = approach_goals(table, robot, planner, .05)
    radius = (1.4 if abs(math.cos(bearing)) > .5 else 1.3)
    assert candidates[0] == pytest.approx((2 + radius * math.cos(bearing), -1 + radius * math.sin(bearing)))
    assert (alignment['x'], alignment['y']) == candidates[1]
    assert len(candidates) == 2
    assert imu_edge_distance(table['outline'], np.array(candidates[1])) == pytest.approx(1.)
    assert alignment['yaw'] == goal['yaw']
    forward = np.array([math.cos(goal['yaw']), math.sin(goal['yaw'])])
    point = np.array([goal['x'], goal['y']])
    assert point - candidates[1] == pytest.approx(forward * math.dist(candidates[1], point))
    assert imu_edge_distance(table['outline'], point) == pytest.approx(.225)
    assert goal['yaw'] == pytest.approx(math.atan2(-1 - goal['y'], 2 - goal['x']))


@pytest.mark.parametrize('first_status', ['succeeded', 'failed', 'canceled'])
def test_table_approach_requires_confirmed_alignment(tmp_path, first_status, monkeypatch):
    from unittest.mock import Mock
    from backend.demo import workbench
    from types import SimpleNamespace
    from backend.navigation.state import Adapter
    from backend.demo.workbench import WorkbenchNavigation
    from test_adapter import Robot

    robot = Robot()
    robot.user_id, robot.sn, robot.host, robot._key = 1, 'demo', 'localhost', b''
    adapter = Adapter(robot, tmp_path/'data', tmp_path/'maps')
    adapter.refresh()
    alignment = dict(x=1., y=0., yaw=0.)
    goal = dict(x=1.7, y=0., yaw=0.)
    adapter.demo_plan = dict(id='p', map_id='m', alignment=alignment, goal=goal)
    result = dict(stage='navigation')
    navigation = WorkbenchNavigation(None, adapter, dict(arrival_timeout_s=2, approach_timeout_s=2), 'p',
                                     SimpleNamespace(normal=lambda: True), result)

    approached = []
    adapter.ownership = SimpleNamespace(node=object())

    monitor = Mock()

    async def advance(node, plan, check, progress, timeout):
        check()
        assert progress['stage'] == 'table_approach'
        approached.append(plan['goal'])
        adapter.control_state['manual'] = True
        with pytest.raises(RuntimeError, match='手柄接管'):
            check()
        adapter.control_state['manual'] = False
        adapter.demo_plan = None
        with pytest.raises(RuntimeError, match='定位变化'):
            check()
        adapter.demo_plan = plan
        navigation.cancel = SimpleNamespace(is_set=lambda: True)
        with pytest.raises(asyncio.CancelledError):
            check()
        navigation.cancel = None

    monkeypatch.setattr(workbench, 'motion_monitor', monitor)
    monkeypatch.setattr(workbench, 'approach_table', advance)

    async def run():
        async def reach_table():
            arrival = await navigation.navigate_to_table()
            result['stage'] = 'table_approach'
            await navigation.approach_table(arrival)
        task = asyncio.create_task(reach_table())
        while not task.done() and (adapter.goal is None or adapter.pending):
            await asyncio.sleep(.01)
        if task.done():
            await task
        assert adapter.goal == alignment and result['stage'] == 'navigation'
        for state in ('pursuing', first_status):
            adapter.receive(dict(type='nav.status', payload=dict(state=state, stamp_ms=time.time_ns()//1_000_000 + 1)))
        if first_status != 'succeeded':
            with pytest.raises(RuntimeError, match='桌前对齐'):
                await task
        else:
            await task

    asyncio.run(run())
    submitted = [body for _, path, body in robot.calls if path.endswith('/nav/goal')]
    monitor.assert_not_called()
    assert submitted == [alignment]
    assert approached == ([goal] if first_status == 'succeeded' else [])
    assert not any(path.endswith('/tour/start') for _, path, _ in robot.calls)


def test_no_goal_when_no_side_is_reachable():
    with pytest.raises(ValueError, match='可达目标'):
        approach_goals(dict(x=0., y=0., outline=[[-.4,-.3],[.4,-.3],[0,.3]]), dict(x=1., y=0.), lambda x, y, yaw, *, start: (x+.2,y), .05)


def test_match_table_uses_the_present_table_and_handles_ambiguous_scans():
    import numpy as np
    from backend.demo.table_detection import match_table

    x, y = np.mgrid[-3:3:.09, -3:3:.09]
    floor = np.column_stack([x.ravel(), y.ravel(), np.zeros(x.size)])
    x, y = np.mgrid[-.36:.37:.04, -.4:.41:.04]
    top = np.column_stack([x.ravel(), y.ravel(), np.full(x.size, .75)])
    angle, z = np.mgrid[0:2*math.pi:.3, .08:.7:.05]
    column = np.column_stack([.07*np.cos(angle.ravel()), .07*np.sin(angle.ravel()), z.ravel()])
    table = np.vstack([top, column])
    for cx, cy in [(-1, 1), (2, -2)]:
        scene = np.vstack([floor, table + [cx, cy, 0]])
        result = match_table([scene[i::4] for i in range(4)])
        assert (result['x'], result['y']) == pytest.approx((cx, cy), abs=.04)
    with pytest.raises(ValueError, match='未匹配'):
        match_table([floor])
    with pytest.raises(ValueError, match='多张'):
        match_table([floor, table, table + [2, 1, 0]])


@pytest.mark.parametrize('visible_from', [.08, .30])
def test_partial_round_top_uses_post_axis_and_restores_unseen_edge(visible_from):
    from backend.demo.table_detection import match_table, InsufficientTableScan

    x, y = np.mgrid[-3:3:.09, -3:3:.09]
    floor = np.column_stack([x.ravel(), y.ravel(), np.zeros(x.size)])
    x, y = np.mgrid[-.4:.41:.025, visible_from:.41:.025]
    visible = x*x + y*y <= .40**2
    top = np.column_stack([x[visible], y[visible], np.full(visible.sum(), .75)])
    angle, z = np.mgrid[0:2*math.pi:.4, .1:.66:.04]
    post = np.column_stack([.026*np.cos(angle.ravel()), .026*np.sin(angle.ravel()), z.ravel()])
    table = np.vstack([top, post])
    result = match_table([floor, table + [1., -1., 0.]])
    assert (result['x'], result['y']) == pytest.approx((1., -1.), abs=.02)
    assert result['width'] == result['length'] == pytest.approx(.8)
    assert imu_edge_distance(result['outline'], np.array([1., -2.])) == pytest.approx(.6, abs=.02)
    with pytest.raises(InsufficientTableScan):
        match_table([floor, top])
    with pytest.raises(InsufficientTableScan):
        match_table([floor, top, post + [.25, 0., 0.]])
    with pytest.raises(ValueError, match='多张'):
        match_table([floor, table, table + [2., 1., 0.]])


def test_distant_round_table_with_scattered_heights_needs_matching_post_and_rim():
    from backend.demo.table_detection import InsufficientTableScan, match_table

    x, y = np.mgrid[-5:5:.12, -5:5:.12]
    floor = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))
    # Simulate a noisy partial tabletop about 4 m away. Small neighborhoods
    # no longer provide reliable horizontal normals.
    rng = np.random.default_rng(42)
    angles = rng.uniform(-1.45, 1.45, 260)
    radii = rng.uniform(.2, .4, len(angles))
    top = np.column_stack((-radii * np.cos(angles), radii * np.sin(angles),
                           rng.normal(.75, .035, len(angles))))
    z = np.linspace(.15, .60, 40)
    post = np.column_stack((.025 * np.cos(z * 80), .025 * np.sin(z * 80), z))
    offset = np.array([4., 1., 0.])
    far = np.vstack((top, post)) + offset
    result = match_table([floor, far])
    assert (result['x'], result['y'], result['height']) == pytest.approx((4., 1., .75), abs=.02)
    assert imu_edge_distance(result['outline'], np.array([3., 1.])) == pytest.approx(.6, abs=.02)

    with pytest.raises(InsufficientTableScan):
        match_table([floor, top + offset])
    with pytest.raises(InsufficientTableScan):
        match_table([floor, top + offset, post + offset + [0, .25, 0]])
    with pytest.raises(InsufficientTableScan):
        match_table([floor, top * [.65, .65, 1.] + offset, post + offset])
    # A second table with a clean, flat top must not hide the distant one.
    near = top.copy()
    near[:, 2] = .75
    with pytest.raises(ValueError, match='多张'):
        match_table([floor, far, near, post])


@pytest.fixture
def registered_cloud():
    from types import SimpleNamespace
    stream = SimpleNamespace(receive=None)
    def subscribe(receive):
        assert stream.receive is None
        stream.receive = receive
        return receive
    def destroy(subscription):
        assert subscription is stream.receive
        stream.receive = None
    stream.subscribe_registered = subscribe
    stream.node = SimpleNamespace(destroy_subscription=destroy)
    yield stream
    assert stream.receive is None


def test_registered_cloud_uses_acquisition_time_and_map_frame(monkeypatch):
    from types import SimpleNamespace
    from backend.robot.perception.transforms import FrameTransforms

    tf = FrameTransforms.__new__(FrameTransforms)
    tf.node = SimpleNamespace(create_subscription=lambda msg, topic, callback, qos: (topic, callback))
    monkeypatch.setitem(sys.modules, 'rclpy.qos', SimpleNamespace(qos_profile_sensor_data=object()))
    monkeypatch.setitem(sys.modules, 'sensor_msgs.msg', SimpleNamespace(PointCloud2=object()))
    def read_xyz(msg, field_names):
        assert field_names == ['x', 'y', 'z']
        return np.array([[1., 2., 3.], [np.nan, 0., 0.]])
    monkeypatch.setitem(sys.modules, 'sensor_msgs_py.point_cloud2', SimpleNamespace(read_points_numpy=read_xyz))
    def transform(points, source, target, stamp_ms):
        assert (source, target, stamp_ms) == ('odom', 'map', 1234)
        return points + [10, 20, 0]
    tf.transform = transform
    frames = {}
    topic, callback = tf.subscribe_registered(frames.__setitem__)
    assert topic == '/cloud_registered'
    stamp = SimpleNamespace(sec=1, nanosec=234567890)
    callback(SimpleNamespace(header=SimpleNamespace(frame_id='odom', stamp=stamp)))
    np.testing.assert_array_equal(frames[1234], [[11., 22., 3.]])


def test_rescan_updates_preview_and_dispatch_uses_it_without_scanning(tmp_path, monkeypatch, registered_cloud):
    import base64
    import gzip
    import numpy as np
    from backend.demo import table_detection as demo_table
    from backend.navigation.state import Adapter
    from test_adapter import Robot
    from types import SimpleNamespace

    robot = Robot()
    adapter = Adapter(robot, tmp_path/'data', tmp_path/'maps')
    adapter._tf = registered_cloud
    adapter.refresh()
    adapter.pose = dict(x=0, y=0, yaw=0)
    adapter.demo_planner = SimpleNamespace(plan=lambda x, y, yaw, *, start: (x, y), footprint=lambda: FOOTPRINT)
    locations = iter([1., 4.])

    def collect(_seconds):
        start = adapter.demo_capture['start_ms']
        points = np.array([[99., 0, .75]], dtype='<f4')
        registered_cloud.receive(start-1, points)
        adapter.receive(dict(type='nav.cloud', payload=dict(
            xyz_b64=base64.b64encode(gzip.compress(points.tobytes())).decode(),
            frame_id='map', stamp_ms=start+2)))
        assert adapter.live == points.tolist()
        registered_cloud.receive(start+1, np.array([[next(locations), 0, .75]]))
        registered_cloud.receive(start+1, points)

    def recognize(frames):
        if not frames:
            raise ValueError('无实时扫描')
        assert len(frames) == 1
        x = float(frames[0][0, 0])
        return dict(x=x, y=0, outline=[[x-.4,-.3],[x+.4,-.3],[x+.4,.3],[x-.4,.3]])

    monkeypatch.setattr(adapter.scan_cancel, 'wait', collect)
    monkeypatch.setattr(demo_table, 'match_table', recognize)
    preview = adapter.command('demo_plan', {})['demo_plan']
    revised = adapter.command('demo_plan', {})['demo_plan']
    assert preview['table']['x'] == 1 and revised['table']['x'] == 4
    assert revised['id'] != preview['id']
    with pytest.raises(ValueError, match='桌前目标已更新'):
        adapter.command('demo_navigate', dict(plan_id=preview['id']))
    assert not any(path.endswith('/nav/goal') for _, path, _ in robot.calls)
    executed = adapter.command('demo_navigate', dict(plan_id=revised['id']))['demo_plan']
    assert executed == revised
    goals = [body for method, path, body in robot.calls if path.endswith('/nav/goal')]
    assert goals == [executed['alignment']]


def test_extra_scans_only_after_insufficient_geometry(tmp_path, monkeypatch, registered_cloud):
    from backend.demo import table_detection as demo_table
    from backend.navigation.state import Adapter
    from test_adapter import Robot
    from types import SimpleNamespace

    adapter = Adapter(Robot(), tmp_path/'data', tmp_path/'maps')
    adapter._tf = registered_cloud
    adapter.refresh()
    adapter.pose = dict(x=0, y=0, yaw=0)
    adapter.demo_planner = SimpleNamespace(footprint=lambda: FOOTPRINT, plan=lambda x, y, yaw, *, start: (x,y))
    waits = []
    def collect(seconds):
        waits.append(seconds)
        registered_cloud.receive(adapter.demo_capture['start_ms']+len(waits), np.array([[1., 0., .75]]))
    def recognize(frames):
        if len(frames) == 1:
            raise demo_table.InsufficientTableScan('稀疏')
        return dict(x=1., y=0., outline=[[.6,-.3],[1.4,-.3],[1.4,.3],[.6,.3]])
    monkeypatch.setattr(adapter.scan_cancel, 'wait', collect)
    monkeypatch.setattr(demo_table, 'match_table', recognize)
    p = adapter.command('demo_plan', {})['demo_plan']
    assert waits == [3., 7.]
    assert p['imu_edge_distance'] == pytest.approx(.225)
    assert p['goal']['x'] == pytest.approx(.6-.225)
    adapter.ws_connected = True
    assert adapter.snapshot()['table_clearance'] == pytest.approx(.6)


def test_localization_scan_is_once_per_transition_and_stops_when_localized(tmp_path):
    from types import SimpleNamespace
    from backend.navigation.state import Adapter
    from test_adapter import Robot

    robot = Robot()
    adapter = Adapter(robot, tmp_path)
    adapter.ws_connected = True
    adapter.receive_gait({'current': {'name': 'com.bxi.basic_actions/normal'}})
    attempts = []

    def sweep(allowed, observe, *, finished):
        assert allowed() and not finished()
        attempts.append(True)
        robot.runtime.update(current_mode='navigation', localized=True)
        adapter.refresh()
        assert finished() and allowed()  # Stop scanning but still allow re-centering.
        adapter.control_state['stick_active'] = True
        assert not allowed()
        adapter.control_state.clear()

    adapter.head_scan = SimpleNamespace(sweep=sweep)
    args = dict(map_id='m', transition_id='v1')
    adapter.command('demo_localize_scan', args)
    assert not attempts
    robot.runtime.update(current_mode='localizing', localized=False)
    with pytest.raises(ValueError):
        adapter.command('demo_localize_scan', dict(args, transition_id='old'))
    adapter.command('demo_localize_scan', args)
    robot.runtime.update(current_mode='localizing', localized=False)
    adapter.command('demo_localize_scan', args)
    assert len(attempts) == 1
    assert all(method == 'GET' for method, _, _ in robot.calls)


def test_scan_slews_yaw_only_and_returns_to_center(monkeypatch):
    from types import SimpleNamespace
    from backend.robot.head_scan import HeadScan
    from backend.robot import head_scan

    clock = [100.]
    sent = []
    actual = [.06]
    monkeypatch.setattr(head_scan, 'time', SimpleNamespace(
        monotonic=lambda: clock[0], sleep=lambda dt: clock.__setitem__(0,clock[0]+dt)))
    scan = HeadScan.__new__(HeadScan)
    scan.yaw = lambda: actual[0]
    scan.node = SimpleNamespace(
        count_publishers=lambda topic: 1,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None)))
    msg = SimpleNamespace(header=SimpleNamespace())
    def publish(m):
        actual[0]=m.pos[0]
        sent.append(actual[0])
    views=[]
    for target in (scan.look_angle,-scan.look_angle,0.):
        scan._look(SimpleNamespace(publish=publish),msg,target,lambda: True,views.append)
    assert views==[scan.look_angle,-scan.look_angle,0.]
    assert sent[-1]==pytest.approx(0.)
    assert max(np.abs(np.diff(sent)))<=scan.yaw_speed*.04+1e-8
    with pytest.raises(ValueError,match='控制状态'):
        scan._look(SimpleNamespace(publish=publish),msg,.2,lambda: False,views.append)

    # Localization succeeds midway through the first turn. Only recenter afterwards.
    import sys
    sent.clear()
    views.clear()
    monkeypatch.setitem(sys.modules, 'communication.msg', SimpleNamespace(ActuatorCmds=lambda: msg))
    scan.qos = None
    scan.node.count_publishers = lambda topic: int(hasattr(scan.node, 'publisher'))
    def create_publisher(*args):
        scan.node.publisher = SimpleNamespace(publish=publish)
        return scan.node.publisher
    scan.node.create_publisher = create_publisher
    scan.node.destroy_publisher = lambda publisher: delattr(scan.node, 'publisher')
    scan.sweep(lambda: True, views.append, finished=lambda: actual[0] >= .2)
    assert views == [0.] and .2 <= max(sent) < scan.look_angle
    assert sent[-1] == pytest.approx(0.) and not hasattr(scan.node, 'publisher')


@pytest.mark.parametrize('success_at', [2, 3, 4, None])
def test_table_match_receives_clouds_between_head_turnarounds(tmp_path, monkeypatch, registered_cloud, success_at):
    import time
    from types import SimpleNamespace
    from backend.demo import table_detection as demo_table
    from backend.navigation.state import Adapter
    from test_adapter import Robot

    adapter = Adapter(Robot(), tmp_path/'data', tmp_path/'maps')
    adapter._tf = registered_cloud
    adapter.refresh()
    adapter.pose = dict(x=0, y=0, yaw=0)
    adapter.ws_connected = True
    adapter.receive_gait({'current': {'name': 'com.bxi.basic_actions/normal'}})
    adapter.demo_planner = SimpleNamespace(footprint=lambda: FOOTPRINT, plan=lambda x, y, yaw, *, start: (x,y))
    clock = [time.time()]
    monkeypatch.setattr(time, 'time', lambda: clock[0])
    sent = []
    def frame_after(delay):
        clock[0] += delay
        point = np.array([[len(sent)+1, 0., .75]], dtype='<f4')
        if len(sent) == 4:
            assert not adapter.demo_capture['extending']
            registered_cloud.receive(sent[-1], np.array([[99., 0., .75]]))
        sent.append(int(clock[0]*1000))
        registered_cloud.receive(int(clock[0]*1000), point)
    def sweep(allowed, reached, *, finished):
        assert allowed()
        for target in (1., -1., 0.):
            frame_after(2.)
            reached(target)
        adapter.pose_received=time.monotonic()
    calls = []
    def recognize(frames):
        calls.append([p[0, 0] for p in frames])
        if len(calls) != success_at:
            raise demo_table.InsufficientTableScan('稀疏')
        return dict(x=1., y=0., outline=[[.6,-.3],[1.4,-.3],[1.4,.3],[.6,.3]])
    adapter.head_scan = SimpleNamespace(sweep=sweep)
    monkeypatch.setattr(adapter.scan_cancel, 'wait', frame_after)
    monkeypatch.setattr(demo_table, 'match_table', recognize)
    if success_at is None:
        with pytest.raises(demo_table.InsufficientTableScan, match='稀疏'):
            adapter.command('demo_plan', {})
        assert adapter.demo_plan is None
    else:
        plan = adapter.command('demo_plan', {})['demo_plan']
        assert plan['scan_ms'] == sent[-1]
    assert calls == [[1], [1, 2, 3, 4], [5], [5, 6, 7, 8]][:success_at]
    assert sum('自动重试' in e['message'] for e in adapter.events) == int(success_at != 2)


def test_stop_services_interrupts_table_capture(tmp_path, registered_cloud, monkeypatch):
    import threading
    from concurrent.futures import ThreadPoolExecutor
    from backend.navigation.state import Adapter
    from test_adapter import Robot

    adapter = Adapter(Robot(), tmp_path)
    adapter._tf = registered_cloud
    adapter.refresh()
    adapter.pose = dict(x=0, y=0, yaw=0)
    capturing = threading.Event()
    wait = adapter.scan_cancel.wait

    def collect(seconds):
        capturing.set()
        return wait(seconds)

    monkeypatch.setattr(adapter.scan_cancel, 'wait', collect)
    with ThreadPoolExecutor(2) as pool:
        plan = pool.submit(adapter.command, 'demo_plan', {})
        assert capturing.wait(2)
        pool.submit(adapter.command, 'stop_services', {}).result(2)
        with pytest.raises(ValueError, match='扫描已取消'):
            plan.result(2)
    assert adapter.demo_plan is None and adapter.demo_capture is None
    assert adapter.snapshot()['operation'] == ''
