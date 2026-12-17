import numpy as np
import pytest

from plugins.bxi_table_grasp.approach import Approach, TableScene
from tools.motion_probe import Elf3Simulation, PREFIX


def scene(reference=(), edge=1.):
    floor = [[x, y, 0.] for x in np.arange(-1., 2., .2) for y in np.arange(-1., 1., .2)]
    top = [[edge, y, .75] for y in np.arange(-.35, .35, .03)]
    geometry = np.array([[1., -.4], [1.8, -.4], [1.8, .4], [1., .4], [1.4, 0.]])
    plan = dict(table=dict(height=.75), footprint=[[-.08, -.18], [.383, .18]])
    return TableScene(plan, geometry, np.array([*floor, *top, *reference]), np.zeros(2))


def test_confirm_rim_before_driving():
    with pytest.raises(RuntimeError, match="计划桌沿"):
        scene(edge=1.12)


@pytest.mark.parametrize("sign", [-1, 1])
def test_heading_tolerance_uses_initial_distance(tmp_path, monkeypatch, sign):
    config = tmp_path / "approach.yaml"
    config.write_text("heading_tolerance_deg: 10\n")
    monkeypatch.setattr("plugins.bxi_table_grasp.approach.CONFIG", config)
    table = scene()
    heading = np.deg2rad(sign * 10)
    table.check_heading(np.zeros(2), heading)
    table.check_heading(.6 * np.array([np.cos(heading), np.sin(heading)]), heading)
    with pytest.raises(RuntimeError, match="偏离桌心"):
        table.check_heading(np.zeros(2), np.deg2rad(sign * 10.1))
    config.write_text("heading_tolerance_deg: 8\n")
    with pytest.raises(RuntimeError, match="偏离桌心"):
        scene().check_heading(np.zeros(2), heading)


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
    with pytest.raises(RuntimeError, match="通道有障碍"):
        scene().scan(np.array([point]), np.zeros(2), 0., 1.)


def test_even_known_table_cannot_intrude_into_the_body():
    with pytest.raises(RuntimeError, match="通道有障碍"):
        scene().scan(np.array([[1., 0., .75]]), np.array([.76, 0.]), 0., .24)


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


def test_stop_outside_grasp_range_is_not_arrival():
    drive = Approach()
    with pytest.raises(RuntimeError, match="超出抓取范围"):
        for stamp in np.arange(0., 1.5, .05):
            drive.update(stamp, .38, .06, True)


@pytest.mark.skipif(not (PREFIX / "share/bxi_example_py_elf3").exists(), reason="ELF3 assets unavailable")
@pytest.mark.parametrize("start, delay_ms", [(.85, 76), (1., 60), (1.15, 120)])
def test_delayed_elf3_closed_loop(start, delay_ms):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    sim = Elf3Simulation()
    drive = Approach()
    command = np.zeros(3, np.float32)
    speed = 0.
    samples = []
    for i, (t, pos, _, _) in enumerate(sim.samples(command, 7000, 2000, reference_site="head_lidar_mount")):
        if i == 0:
            center = pos + [start + .4, 0.]
        samples.append(np.linalg.norm(center - pos) - .4)
        # MuJoCo integrates every 2 ms, lidar delivers every 50 ms.
        if i % 25 == 0 and i*2 >= delay_ms:
            distance = samples[i-delay_ms//2]
            speed = drive.update(t-delay_ms/1000, distance, delay_ms/1000, True)
            if drive.done:
                break
        if i % 10 == 0:
            # 50 Hz gateway, normalized positive x and 8/s slew, immediate zero.
            command[0] = min(speed/1.2, command[0]+.16)
    assert drive.done and speed == 0.
    assert min(samples) >= .25
    assert samples[-1] == pytest.approx(.30, abs=.05)
