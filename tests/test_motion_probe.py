from math import radians
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools.motion_probe import Elf3Simulation, PREFIX, measure, run, summary


def pose(ms, x, y, deg=0., feet=(0., 0.)):
    return ms / 1000, np.array([x, y]), radians(deg), np.array(feet)


def trial(*samples):
    return measure("forward", .48, 200, 1, 2000, iter(samples))


def test_body_frame_and_motion_after_stop():
    result = trial(pose(0, 1, 2, 90), pose(200, 1, 2.04, 90),
                   pose(300, 1, 2.08, 92), pose(600, .98, 2.06, 90),
                   pose(2200, .98, 2.06, 90, (-.02, .05)))
    assert result.status == "complete"
    assert result.peak_cm == pytest.approx(8)
    assert (result.x_cm, result.y_cm) == pytest.approx((6, 2))
    assert (result.foot_center_x_cm, result.foot_center_y_cm) == pytest.approx((5, 2))
    assert result.stop_x_cm == pytest.approx(4)
    assert result.after_stop_cm == pytest.approx(8**.5)
    assert result.settle_ms == 400
    assert "左向偏移 +2.00 cm" in summary([result])


def test_side_step_reports_forward_drift():
    poses = [pose(0, 0, 0), pose(200, .01, -.03), pose(2200, .03, -.05)]
    result = measure("right", .48, 200, 1, 2000, iter(poses))
    assert "目标方向 5.00 ± 0.00 cm" in summary([result])
    assert "前向偏移 +3.00 cm" in summary([result])


def test_sway_is_not_a_step():
    result = trial(pose(0, 0, 0), pose(200, .10, 0), pose(2200, 0, 0))
    assert result.peak_cm == 10
    assert result.x_cm == result.foot_center_x_cm == 0
    assert result.after_stop_cm == 10


@pytest.mark.parametrize("when", [100, 220, 2200])
def test_radial_limit_includes_diagonal_and_braking(when):
    samples = [pose(0, 0, 0)]
    if when > 200:
        samples.append(pose(200, .06, 0))
    samples.append(pose(when, .08, .061))
    rejected = trial(*samples)
    assert rejected.status == "limit"
    assert rejected.x_cm is None
    accepted = trial(pose(0, 0, 0), pose(200, .03, 0), pose(2200, .03, 0))
    assert "3.00 ± 0.00 cm" in summary([accepted, rejected])


def test_turn_past_30_degrees_and_wrap():
    result = trial(pose(0, 0, 0, 170), pose(200, 0, 0, -150), pose(2200, 0, 0, -140))
    assert result.stop_yaw_deg == pytest.approx(40)
    assert result.yaw_deg == pytest.approx(50)
    assert result.after_stop_deg == pytest.approx(10)


@pytest.mark.skipif(not (PREFIX / 'share/bxi_example_py_elf3').exists(), reason="ELF3 assets unavailable")
def test_installed_elf3_policy_and_overshoot():
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    sim = Elf3Simulation()
    # Longer forward pulses can overshoot after the command has gone to zero.
    rejected = run(sim, "forward", .48, 400, 1)
    assert rejected.status == "limit"
    forward = run(sim, "forward", .48, 300, 1)
    assert 0 < forward.x_cm <= forward.peak_cm <= 10
    assert forward.foot_center_x_cm > 0
    turn = run(sim, "turn-right", 1., 1200, 1)
    assert turn.yaw_deg < -30 and turn.peak_cm <= 10
