import asyncio
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from plugins.bxi_table_grasp.approach import Approach, TableApproach, TableScene, approach_table
from tools.motion_probe import Elf3Simulation, PREFIX


GEOMETRY = np.array([[1., -.4], [1.8, -.4], [1.8, .4], [1., .4], [1.4, 0.]])


@pytest.fixture(autouse=True)
def step_config(tmp_path, monkeypatch):
    path = tmp_path / "approach_step.yaml"
    monkeypatch.setattr("plugins.bxi_table_grasp.approach.STEP_CONFIG", path)
    return path


@pytest.mark.parametrize("sign", [-1, 1])
def test_turn_settle_and_realign(tmp_path, monkeypatch, sign):
    config = tmp_path / "approach.yaml"
    config.write_text("heading_tolerance_deg: 10\nalignment_tolerance_deg: 2\n")
    monkeypatch.setattr("plugins.bxi_table_grasp.approach.CONFIG", config)
    table = TableScene(GEOMETRY)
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
    velocity = node.create_publisher.return_value
    transform = TransformStamped()
    transform.transform.rotation.w = 1.
    buffer = Mock(lookup_transform=Mock(return_value=transform))
    monkeypatch.setattr("tf2_ros.Buffer", lambda: buffer)
    monkeypatch.setattr("tf2_ros.TransformListener", Mock())
    monkeypatch.setattr(approach, "StepFeedback", Mock())
    io = SimpleNamespace(now=0, points=np.array([[2., 0., .75]]), result={}, velocity=velocity, node=node, callbacks=callbacks,
                         buffer=buffer, transform=transform)
    monkeypatch.setattr("sensor_msgs_py.point_cloud2.read_points_numpy", lambda *a, **kw: io.points)
    node.get_clock().now.side_effect = lambda: Time(nanoseconds=io.now * 1_000_000)
    monkeypatch.setattr(approach, "time", SimpleNamespace(monotonic=lambda: io.now / 1000))
    plan = dict(table=dict(outline=GEOMETRY[:-1].tolist(), x=1.4, y=0.))

    def run(frames, check=lambda: None):
        async def feed(delay):
            if delay == .1:
                return
            stamp, io.now = next(frames)
            msg = PointCloud2()
            msg.header.frame_id = "odom"
            msg.header.stamp = Time(nanoseconds=stamp * 1_000_000).to_msg()
            callbacks["/cloud_registered"](msg)

        monkeypatch.setattr(approach.asyncio, "sleep", feed)
        asyncio.run(approach_table(node, plan, check, io.result, 600.))

    io.run = run
    return io


def test_approach_sends_directly_to_gateway_without_obstacle_input(approach_io):
    io = approach_io

    def frames():
        for stamp in range(1000, 1600, 50):
            # Intermittent returns inside FrontStop and the former 3D corridor.
            io.points = np.array([[.6, .07, .5], [.6, .07, .6]]) if stamp % 100 == 0 else np.array([[2., 0., .75]])
            yield stamp, stamp + 30
        raise asyncio.CancelledError

    with pytest.raises(asyncio.CancelledError):
        io.run(frames())
    assert list(io.callbacks) == ["/cloud_registered"]
    io.node.create_publisher.assert_called_once()
    assert io.node.create_publisher.call_args.args[1] == "/cmd_vel_safe"
    assert [c.args[0].linear.x for c in io.velocity.publish.call_args_list] == [0.] + [.27] * 10 + [0.]
    io.node.destroy_publisher.assert_called_once_with(io.velocity)


def test_live_timeout_stops_once_and_recovers_with_fresh_pose(approach_io):
    io = approach_io

    def frames():
        yield from [(2000, 2080), (2050, 2130), (2100, 2180), (2100, 2301)]
        assert "已停车" in io.result["approach_phase"]
        yield 2150, 2400  # Still stale. Do not repeat zero at the polling rate.
        yield 2400, 2450
        yield 2450, 2500
        raise asyncio.CancelledError

    with pytest.raises(asyncio.CancelledError):
        io.run(frames())
    speeds = [c.args[0].linear.x for c in io.velocity.publish.call_args_list]
    assert speeds == [0., .27, 0., 0., .27, 0.]


def test_new_frame_precedes_old_watchdog_and_tf_can_catch_up(approach_io):
    from tf2_ros import ExtrapolationException
    io = approach_io
    matched = []

    def lookup(target, source, stamp):
        ms = stamp.nanoseconds // 1_000_000
        if (ms == 1400 and io.now < 1490) or ms >= 1450:
            raise ExtrapolationException()
        if source == "base_link":
            matched.append(ms)
        return io.transform

    io.buffer.lookup_transform.side_effect = lookup

    def frames():
        yield 1000, 1030
        yield 1050, 1080
        yield 1100, 1299
        yield 1250, 1307  # Old frame 207 ms, new frame 57 ms.
        yield 1400, 1430
        yield 1450, 1490  # Only the preceding 1400 ms cloud has matching TF.
        yield 1600, 1601  # No usable pair remains.
        assert "已停车" in io.result["approach_phase"]
        raise asyncio.CancelledError

    with pytest.raises(asyncio.CancelledError):
        io.run(frames())
    assert matched == [1000, 1050, 1100, 1250, 1400]
    assert [c.args[0].linear.x for c in io.velocity.publish.call_args_list] == [0., .27, .27, .27, 0., 0.]


@pytest.mark.parametrize("stage", ["distance", "control"])
def test_expiry_during_processing_only_sends_zero(monkeypatch, approach_io, stage):
    io = approach_io

    def distance(*args):
        if stage == "distance" and io.now == 1130:
            io.now += 180
        return 1.

    def check():
        if stage == "control" and io.now == 1130 and io.result.get("approach_phase") == "直线接近":
            io.now += 180

    def frames():
        yield 1000, 1030
        yield 1050, 1080
        yield 1100, 1130
        assert "已停车" in io.result["approach_phase"]
        raise asyncio.CancelledError

    monkeypatch.setattr("plugins.bxi_table_grasp.approach.imu_edge_distance", distance)
    with pytest.raises(asyncio.CancelledError):
        io.run(frames(), check)
    assert all(c.args[0].linear.x == c.args[0].angular.z == 0. for c in io.velocity.publish.call_args_list)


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
    monkeypatch.setattr("plugins.bxi_table_grasp.approach.imu_edge_distance",
                        lambda *_: .30 if io.now < 1200 else distance)
    io.run((stamp, stamp + 30) for stamp in range(1000, 4500, 50))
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
