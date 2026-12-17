import asyncio
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from plugins.bxi_table_grasp.approach import Approach, TableApproach, TableScene, approach_table
from tools.motion_probe import Elf3Simulation, PREFIX


OBSTACLE = [[.7, .1, .5], [.7, .1, .65]]


@pytest.fixture(autouse=True)
def step_config(tmp_path, monkeypatch):
    path = tmp_path / "approach_step.yaml"
    monkeypatch.setattr("plugins.bxi_table_grasp.approach.STEP_CONFIG", path)
    return path


def scene(reference=(), edge=1.):
    floor = [[x, y, 0.] for x in np.arange(-1., 2., .2) for y in np.arange(-1., 1., .2)]
    top = [] if edge is None else [[edge, y, .75] for y in np.arange(-.35, .35, .03)]
    geometry = np.array([[1., -.4], [1.8, -.4], [1.8, .4], [1., .4], [1.4, 0.]])
    plan = dict(table=dict(height=.75), footprint=[[-.08, -.18], [.383, .18]])
    return TableScene(plan, geometry, np.array([*floor, *top, *reference]), np.zeros(2))


@pytest.mark.parametrize("edge", [None, 1.12])
def test_planned_outline_does_not_require_a_visible_or_matching_rim(edge):
    table = scene(edge=edge)
    assert table.outline[:, 0].min() == 1.
    np.testing.assert_allclose(table.center, [1.4, 0.])


def test_prefilter_preserves_full_table_polygon():
    angles = np.arange(96) * np.pi / 48
    rim = .4 * np.column_stack((np.cos(angles), np.sin(angles))) + [1.4, 0.]
    floor = np.array([[x, y, 0.] for x in range(5) for y in range(5)])
    plan = dict(table=dict(height=.75), footprint=[[-.08, -.18], [.383, .18]])
    table = TableScene(plan, np.vstack((rim, [1.4, 0.])), floor, np.zeros(2))
    points = np.vstack((rim, np.random.default_rng(1).normal(size=(1200, 2)) + [1.4, 0.]))
    expected = np.all(points @ table.hull[:, :2].T + table.hull[:, 2] <= .03, axis=1)
    np.testing.assert_array_equal(table.inside(points), expected)


def test_initial_corridor_check_without_visible_rim():
    table = scene(reference=OBSTACLE, edge=None)
    assert "通道有障碍" in table.obstacle
    assert table.reference is None
    table.prepare(np.array([[1.4, 0., .35]]), np.zeros(2))
    assert table.obstacle is None
    assert table.reference.n == 1


def test_isolated_returns_do_not_stop_approach_or_change_monitor_scan():
    table = scene(reference=[[.7, 0., .5]], edge=None)
    assert table.obstacle is None
    # Same bearing, but separated in 3D from each other and the previous point.
    ranges = table.scan(np.array([[.7, 0., .9], [.7, 0., 1.3]]), np.zeros(2), 0., 1.)
    assert table.obstacle is None
    assert ranges[360] == pytest.approx(.7)


def test_repeated_sparse_return_stops_until_clear_in_odom():
    table = scene(edge=None)
    point = np.array([[.7, 0., .5]])
    table.scan(point, np.zeros(2), 0., 1.)
    assert table.obstacle is None
    table.scan(point, np.array([.22, 0.]), 0., .78)
    assert table.obstacle
    table.scan(np.array([[2., 0., .5]]), np.array([.22, 0.]), 0., .78)
    assert table.obstacle is None
    table.scan(point, np.array([.22, 0.]), 0., .78)
    assert table.obstacle is None


@pytest.mark.parametrize("sign", [-1, 1])
def test_turn_settle_and_realign(tmp_path, monkeypatch, sign):
    config = tmp_path / "approach.yaml"
    config.write_text("heading_tolerance_deg: 10\nalignment_tolerance_deg: 2\n")
    monkeypatch.setattr("plugins.bxi_table_grasp.approach.CONFIG", config)
    table = scene()
    controller = TableApproach()

    def update(t, offset, grounded=True):
        error = table.heading_error(np.zeros(2), 2*np.pi - np.deg2rad(sign * offset))
        return controller.update(t, 1., error, .08, grounded)

    assert update(0., 18, False) == (0., 0.)
    assert update(.1, 18) == (0., sign * .8)
    assert update(.4, 7) == (0., sign * .8)
    assert update(.6, -.5) == (0., 0.)
    for t in np.arange(.65, 1.65, .05):
        assert update(t, 1, False) == (0., 0.)
    assert update(1.65, 1) == (0., 0.)
    assert update(1.7, 8) == (.27, 0.)
    assert update(1.75, 11) == (0., 0.)
    for t in np.arange(1.8, 2.6, .05):
        assert update(t, 11) == (0., 0.)
    assert update(2.65, 11)[1] * sign > 0


def test_turn_pulse_stops_and_rechecks_when_pose_does_not_change():
    controller = TableApproach()
    controller.tolerance = np.deg2rad(3)
    error = np.deg2rad(5)
    assert controller.update(0., 1., error, .1, True) == (0., .4)
    assert controller.update(.5, 1., error, .1, True) == (0., 0.)
    for stamp in np.arange(.55, 1.4, .05):
        assert controller.update(stamp, 1., error, .1, True) == (0., 0.)
    assert controller.update(1.45, 1., error, .1, True) == (0., .4)


@pytest.mark.parametrize("angle, accepted", [(15, True), (-15, True), (15.1, False), (-15.1, False)])
def test_arrival_rechecks_heading_after_forward_stop(angle, accepted):
    controller = TableApproach()
    controller.update(0., 1., np.deg2rad(15), .1, True)
    assert controller.update(.05, 1., 0., .1, True) == (.27, 0.)
    error = np.deg2rad(angle)
    assert controller.update(.1, .30, 0., .1, True) == (0., 0.)
    for stamp in np.arange(.15, 1.05, .05):
        assert controller.update(stamp, .30, error, .1, True) == (0., 0.)
    assert controller.done == accepted
    if not accepted:
        assert controller.update(1.05, .30, error, .1, True)[1] * angle > 0


@pytest.fixture
def approach_io(monkeypatch):
    from geometry_msgs.msg import TransformStamped
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from plugins.bxi_table_grasp import approach

    node = Mock()
    callbacks = {}
    node.create_subscription.side_effect = lambda _, topic, cb, qos: callbacks.update({topic: cb})
    scan, velocity = Mock(), Mock()
    node.create_publisher.side_effect = [scan, velocity]
    transform = TransformStamped()
    transform.transform.rotation.w = 1.
    buffer = Mock(lookup_transform=Mock(return_value=transform))
    monkeypatch.setattr("tf2_ros.Buffer", lambda: buffer)
    monkeypatch.setattr("tf2_ros.TransformListener", Mock())
    monkeypatch.setattr(approach, "StepFeedback", Mock())
    io = SimpleNamespace(now=0, points=np.array([[2., 0., .75]]), result={}, velocity=velocity, scan=scan,
                         buffer=buffer, transform=transform)
    monkeypatch.setattr("sensor_msgs_py.point_cloud2.read_points_numpy", lambda *a, **kw: io.points)
    node.get_clock().now.side_effect = lambda: Time(nanoseconds=io.now * 1_000_000)
    monkeypatch.setattr(approach, "time", SimpleNamespace(monotonic=lambda: io.now / 1000))
    table = scene()
    plan = dict(table=dict(outline=table.outline.tolist(), x=1.4, y=0., height=.75),
                footprint=[[-.08, -.18], [.383, .18]])

    def run(frames, check=lambda: None):
        async def feed(delay):
            if delay == .1:
                return
            stamp, io.now, status = next(frames)
            msg = PointCloud2()
            msg.header.frame_id = "odom"
            msg.header.stamp = Time(nanoseconds=stamp * 1_000_000).to_msg()
            callbacks["/cloud_registered"](msg)
            if status is not None:
                callbacks[approach.APPROACH_STATUS](SimpleNamespace(data=status))

        monkeypatch.setattr(approach.asyncio, "sleep", feed)
        asyncio.run(approach_table(node, plan, check, io.result, 600.))

    io.run = run
    return io


@pytest.mark.parametrize("blocked", [False, True])
def test_slow_initialization_discards_buffered_clouds_but_live_timeout_still_stops(monkeypatch, approach_io, blocked):
    from rclpy.time import Time
    from plugins.bxi_table_grasp import approach
    io = approach_io
    table = scene(reference=OBSTACLE if blocked else [])

    def build(*args):
        io.now += 350  # Simulate synchronous initialization on a frame already 80 ms old.
        return table

    monkeypatch.setattr(approach, "TableScene", build)
    # The first frame starts setup immediately. Discard the queued 2400 ms frame.
    def frames():
        yield from [(2000, 2080, None), (2400, 2480, None), (2450, 2530, None),
                    (2500, 2580, 0), (2550, 2630, 0), (2550, 2751, 0)]
        assert "已停车" in io.result["approach_phase"]
        yield 2600, 2850, 0  # Still stale. Do not repeat zero at the polling rate.
        yield 2850, 2900, 0  # Require monitor feedback after the first fresh scan.
        yield 2900, 2950, None
        yield 2950, 3000, 0
        yield 3000, 3050, 0
        raise asyncio.CancelledError

    with pytest.raises(asyncio.CancelledError):
        io.run(frames())
    stamps = [Time.from_msg(c.args[0].header.stamp).nanoseconds // 1_000_000
              for c in io.scan.publish.call_args_list]
    # When blocked, reference setup finishes at 2530 ms and discards the 2500 ms frame.
    assert stamps == ([2550] if blocked else [2450, 2500, 2550]) + [2850, 2900, 2950, 3000]
    speeds = [c.args[0].linear.x for c in io.velocity.publish.call_args_list]
    assert speeds == ([0., 0., 0.] if blocked else [0., 0., .27, 0.]) + [0., 0., 0., .27, 0.]


def test_new_frame_precedes_old_watchdog_and_tf_can_catch_up(monkeypatch, approach_io):
    from tf2_ros import ExtrapolationException
    from rclpy.time import Time
    io = approach_io
    monkeypatch.setattr("plugins.bxi_table_grasp.approach.TableScene", Mock(return_value=scene()))

    def lookup(target, source, stamp):
        ms = stamp.nanoseconds // 1_000_000
        if (ms == 1400 and io.now < 1490) or ms >= 1450:
            raise ExtrapolationException()
        return io.transform

    io.buffer.lookup_transform.side_effect = lookup

    def frames():
        yield 1000, 1030, None
        yield 1050, 1080, 0
        yield 1100, 1299, 0
        yield 1250, 1307, 0  # Old frame 207 ms, new frame 57 ms.
        yield 1400, 1430, 0
        yield 1450, 1490, 0  # Only the preceding 1400 ms cloud has matching TF.
        yield 1600, 1601, 0  # No usable pair remains.
        assert "已停车" in io.result["approach_phase"]
        raise asyncio.CancelledError

    with pytest.raises(asyncio.CancelledError):
        io.run(frames())
    assert [Time.from_msg(c.args[0].header.stamp).nanoseconds // 1_000_000
            for c in io.scan.publish.call_args_list] == [1050, 1100, 1250, 1400]
    assert [c.args[0].linear.x for c in io.velocity.publish.call_args_list] == [0., .27, .27, .27, 0., 0.]


@pytest.mark.parametrize("stage", ["scan", "control"])
def test_expiry_during_processing_only_sends_zero(monkeypatch, approach_io, stage):
    io = approach_io
    table = scene()
    monkeypatch.setattr("plugins.bxi_table_grasp.approach.TableScene", Mock(return_value=table))
    scan = table.scan

    def slow_scan(*args):
        if stage == "scan" and io.now == 1130:
            io.now += 180
        return scan(*args)

    def check():
        if stage == "control" and io.scan.publish.call_count == 2:
            io.now += 180

    def frames():
        yield 1000, 1030, None
        yield 1050, 1080, 0
        yield 1100, 1130, 0
        assert "已停车" in io.result["approach_phase"]
        assert io.scan.publish.call_count == (1 if stage == "scan" else 2)
        raise asyncio.CancelledError

    monkeypatch.setattr(table, "scan", slow_scan)
    with pytest.raises(asyncio.CancelledError):
        io.run(frames(), check)
    assert all(c.args[0].linear.x == c.args[0].angular.z == 0. for c in io.velocity.publish.call_args_list)


@pytest.mark.parametrize("source", ["point", "monitor"])
def test_obstacle_at_start_and_during_walk_resumes_then_times_out(approach_io, source):
    io = approach_io
    floor = [[x, y, 0.] for x in np.arange(-1., 2., .2) for y in np.arange(-1., 1., .2)]

    def frames():
        io.points = np.array([*floor, *OBSTACLE])
        yield 1000, 1030, None
        assert "等待障碍消失" in io.result["approach_phase"]
        io.points = np.array(floor)
        yield 1050, 1080, None
        yield 1100, 1130, 0
        yield 1150, 1180, 0
        io.points = np.array(OBSTACLE)
        yield 1200, 1230, 0
        io.points = np.array([[2., 0., .75]])
        yield 1250, 1280, 1
        yield 1300, 1330, 0
        assert [c.args[0].linear.x for c in io.velocity.publish.call_args_list] == [0., 0., .27, 0., 0., .27]
        if source == "point":
            io.points = np.array(OBSTACLE)
        for stamp in range(1350, 31500, 100):
            yield stamp, stamp + 30, int(source == "monitor")

    with pytest.raises(TimeoutError, match="连续受阻 30 秒"):
        io.run(frames())
    assert io.now == 31380
    assert all(c.args[0].linear.x == c.args[0].angular.z == 0.
               for c in io.velocity.publish.call_args_list[6:])


def test_private_scan_recognizes_table_plane_without_hiding_new_obstacles():
    known = [[1.25, .05, .9], [1.4, 0., .35]]
    table = scene(known)
    p = np.array([.7, 0.])
    ranges = table.scan(np.array([*known, [1.16, .1, .75], [1.10, 0., 0.]]), p, 0., .3)
    assert np.isinf(ranges).all()
    # A new return above the tabletop and one below it remain visible.
    for z in (.95, .40):
        ranges = table.scan(np.array([[1.17, 0., z]]), p, 0., .3)
        assert ranges[360] == pytest.approx(.47)


@pytest.mark.parametrize("point", [[1.01, .1, .35], [.94, 0., .75], [.70, .29, 1.25]])
def test_swept_body_checks_low_legs_rim_and_arm_height(point):
    table = scene()
    table.scan(np.array([point, np.add(point, [0., 0., .1])]), np.zeros(2), 0., 1.)
    assert "通道有障碍" in table.obstacle


def test_even_known_table_cannot_intrude_into_the_body():
    table = scene()
    table.scan(np.array([[1., 0., .75], [1., .1, .75]]), np.array([.76, 0.]), 0., .24)
    assert "通道有障碍" in table.obstacle


def test_latency_changes_braking_and_zero_latches_until_stable_landing():
    early, late = Approach(), Approach()
    for drive in (early, late):
        assert drive.update(0., .49, .06, True) == .27
    assert early.update(.3, .425, .06, True) == .27
    assert late.update(.3, .425, .12, False) == 0.
    assert late.update(.35, .44, .06, False) == 0.
    for stamp in np.arange(.4, 1.6, .05):
        assert late.update(stamp, .30, .06, False) == 0.
    assert not late.done
    assert late.update(1.6, .30, .06, True) == 0.
    assert late.done


@pytest.mark.parametrize("distance, warning", [(.19, True), (.20, False), (.35, False), (.351, True), (.41, True)])
def test_stop_outside_range_warns_and_finishes(monkeypatch, approach_io, distance, warning):
    io = approach_io
    monkeypatch.setattr("plugins.bxi_table_grasp.approach.TableScene", Mock(return_value=scene()))
    monkeypatch.setattr("plugins.bxi_table_grasp.approach.imu_edge_distance",
                        lambda *_: .30 if io.now < 1200 else distance)
    io.run((stamp, stamp + 30, 0) for stamp in range(1000, 4500, 50))
    speeds = [c.args[0].linear.x for c in io.velocity.publish.call_args_list]
    if distance > .35:
        assert 16 <= speeds.count(.28) <= 18
        assert io.now >= 3500
    else:
        assert not any(speeds)
    assert io.result["edge_distance"] == distance
    assert ("approach_warning" in io.result) == warning
    if warning:
        assert "超出 20～35 厘米范围" in io.result["approach_warning"]


def test_step_speed_reloads_only_when_starting_a_correction(step_config):
    for speed in (.29, .31):
        drive = TableApproach()
        drive.update(0., 1., 0., .03, True)
        assert drive.update(.05, 1., 0., .03, True) == (.27, 0.)
        for t in np.arange(.1, .95, .05):
            assert drive.update(t, .38, 0., .03, True) == (0., 0.)
        step_config.write_text(f"step_speed_mps: {speed}\n")
        assert drive.update(.95, .38, 0., .03, True) == (speed, 0.)
        step_config.write_text("step_speed_mps: 0.25\n")
        assert drive.update(1., .38, 0., .03, True) == (speed, 0.)


@pytest.mark.parametrize("distance, grounded", [(.33, False), (.30, True)])
def test_single_correction_brakes_on_lift_or_target_and_settles(distance, grounded):
    drive = TableApproach()
    for t in np.arange(0., .9, .05):
        assert drive.update(t, .3737, 0., .03, True) == (0., 0.)
    assert drive.update(.9, .3737, 0., .03, True) == (.28, 0.)
    assert drive.phase == "向前补走一步"
    assert drive.update(.95, distance, 0., .03, grounded) == (0., 0.)
    for t in np.arange(1., 1.8, .05):
        assert drive.update(t, .31, 0., .03, True) == (0., 0.)
        assert not drive.done
    assert drive.update(1.8, .31, 0., .03, True) == (0., 0.)
    assert drive.done


@pytest.mark.skipif(not (PREFIX / "share/bxi_example_py_elf3").exists(), reason="ELF3 assets unavailable")
@pytest.mark.parametrize("start, delay_ms, angle", [
    (.85, 76, 0), (1., 60, 0), (1.15, 120, 0), (1., 100, 18), (1., 80, -16)])
def test_delayed_elf3_closed_loop(start, delay_ms, angle):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    sim = Elf3Simulation()
    drive = TableApproach() if angle else Approach()
    command = np.zeros(3, np.float32)
    speed = turn = 0.
    samples = []
    errors = []
    for i, (t, pos, heading, _) in enumerate(sim.samples(command, 35000 if angle else 7000, 2000,
                                                       reference_site="head_lidar_mount")):
        if i == 0:
            bearing = heading + np.deg2rad(angle) if angle else 0.
            center = pos + (start + .4) * np.array([np.cos(bearing), np.sin(bearing)])
        samples.append(np.linalg.norm(center - pos) - .4)
        errors.append(np.arctan2(*(center - pos)[::-1]) - heading)
        # MuJoCo integrates every 2 ms, lidar delivers every 50 ms.
        if i % 25 == 0 and i*2 >= delay_ms:
            distance = samples[i-delay_ms//2]
            if angle:
                speed, turn = drive.update(t-delay_ms/1000, distance, errors[i-delay_ms//2], delay_ms/1000, True)
                assert not (speed and turn)
            else:
                speed = drive.update(t-delay_ms/1000, distance, delay_ms/1000, True)
            if drive.done:
                break
        if i % 10 == 0:
            # 50 Hz gateway, normalized positive x and 8/s slew, immediate zero.
            command[0] = min(speed/1.2, command[0]+.16)
            command[2] = np.clip(turn, command[2]-.16, command[2]+.16) if turn else 0.
    assert drive.done and speed == turn == 0.
    if angle:
        assert abs(errors[-1]) <= drive.tolerance
    assert min(samples) >= .25
    assert samples[-1] == pytest.approx(.30, abs=.05)
