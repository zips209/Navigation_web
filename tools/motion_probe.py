"""Offline ELF3 motion probe. No ROS nodes, network clients or hardware commands."""

import argparse
import csv
from dataclasses import asdict, dataclass
from math import atan2, cos, degrees, hypot, isfinite, sin
from pathlib import Path
from statistics import mean, pstdev
import sys

import numpy as np


PREFIX = Path("/opt/bxi/bxi_rl_controller_ros2_example")
CONTROL_MS = 20
LIMIT_M = 0.10
OBSERVE_MS = 2000
TAIL_MS = 200
# Direction in the initial torso frame, policy input magnitude, pulse lengths in ms.
PROFILES = {
    "forward": ("前进", (1, 0, 0), .48, (200, 280, 300, 320)),
    "backward": ("后退", (-1, 0, 0), .48, (200, 300, 380, 420)),
    "left": ("左移", (0, 1, 0), .48, (100, 160, 200, 260)),
    "right": ("右移", (0, -1, 0), .48, (100, 160, 200, 260)),
    "turn-left": ("左转", (0, 0, 1), 1., (200, 400, 600, 1000, 1200)),
    "turn-right": ("右转", (0, 0, -1), 1., (200, 400, 600, 1000, 1200)),
}


@dataclass
class Result:
    direction: str
    amplitude: float
    pulse_ms: int
    trial: int
    warmup_ms: int
    status: str
    peak_cm: float
    x_cm: float | None = None
    y_cm: float | None = None
    yaw_deg: float | None = None
    foot_center_x_cm: float | None = None
    foot_center_y_cm: float | None = None
    stop_x_cm: float | None = None
    stop_y_cm: float | None = None
    stop_yaw_deg: float | None = None
    after_stop_cm: float | None = None
    after_stop_deg: float | None = None
    settle_ms: int | None = None
    tail_sway_cm: float | None = None


def relative_xy(delta, yaw):
    x, y = delta
    return 100 * (x*cos(yaw) + y*sin(yaw)), 100 * (y*cos(yaw) - x*sin(yaw))


def measure(direction, amplitude, pulse_ms, trial, warmup_ms, samples):
    """Samples include the initial pose, then one pose per accepted physics step."""
    t0, origin, heading, feet = next(samples)
    result = Result(direction, amplitude, pulse_ms, trial, warmup_ms, "limit", 0.)
    previous = heading
    angle = 0.
    braking = []
    for t, xy, yaw, foot_center in samples:
        delta = xy - origin
        radius = hypot(*delta)
        # Reject the first out-of-range prediction, including during braking.
        # Never turn a truncated run into a successful 10 cm measurement.
        if radius > LIMIT_M:
            return result
        result.peak_cm = max(result.peak_cm, 100 * radius)
        angle += degrees(atan2(sin(yaw - previous), cos(yaw - previous)))
        previous = yaw
        elapsed_ms = round((t - t0) * 1000)
        if elapsed_ms >= pulse_ms:
            braking.append((elapsed_ms - pulse_ms, xy, angle, foot_center))

    _, stop_xy, stop_yaw, _ = braking[0]
    tail = [row for row in braking if row[0] >= OBSERVE_MS - TAIL_MS]
    _, final, yaw_end, foot_end = (np.mean(values, axis=0) for values in zip(*tail))
    result.status = "complete"
    result.x_cm, result.y_cm = relative_xy(final - origin, heading)
    result.yaw_deg = yaw_end
    result.foot_center_x_cm, result.foot_center_y_cm = relative_xy(foot_end - feet, heading)
    result.stop_x_cm, result.stop_y_cm = relative_xy(stop_xy - origin, heading)
    result.stop_yaw_deg = stop_yaw
    result.after_stop_cm = 100 * hypot(*(final - stop_xy))
    result.after_stop_deg = yaw_end - stop_yaw
    result.tail_sway_cm = 100 * max(hypot(*(xy - final)) for _, xy, _, _ in tail)
    # Descriptive metric only: start of the last stretch within 1 cm and 1 degree.
    for ms, xy, yaw, _ in reversed(braking):
        if hypot(*(xy - final)) > .01 or abs(yaw - yaw_end) > 1:
            break
        result.settle_ms = ms
    return result


class Elf3Simulation:
    def __init__(self):
        import mujoco
        sys.path.append(str(PREFIX / f"lib/python{sys.version_info.major}.{sys.version_info.minor}/site-packages"))
        from bxi_example_py_elf3.framework.inference.api import InferenceFrame
        from bxi_example_py_elf3.framework.joints import JointStateView
        from bxi_example_py_elf3.policies.amp import ELF3_ISAAC_PARAMETERS, HumanoidGaitPolicyLiteIsaaclab

        self.mj = mujoco
        self.frame_type = InferenceFrame
        self.joints_type = JointStateView
        self.params = ELF3_ISAAC_PARAMETERS
        share = PREFIX / "share/bxi_example_py_elf3"
        self.policy = HumanoidGaitPolicyLiteIsaaclab(
            str(share / "mods/com.bxi.basic_actions/assets/amp_terrain.onnx"), backend="onnxruntime")
        m = self.model = mujoco.MjModel.from_xml_path(str(share / "data/mujoco_simulation/elf3.xml"))
        self.substeps = round(CONTROL_MS / (1000 * m.opt.timestep))
        names = self.params.layout.names + ("head_y_joint", "head_z_joint")
        self.q = np.array([m.joint(name).qposadr[0] for name in names])
        self.v = np.array([m.joint(name).dofadr[0] for name in names])
        self.act = np.array([m.actuator(name).id for name in names])
        self.feet = [m.geom(side + "_foot4_collision").id for side in ("l", "r")]

    def samples(self, command, pulse_ms, warmup_ms, *, reference_site=None):
        mj, m = self.mj, self.model
        d = mj.MjData(m)
        d.qpos[self.q[:-2]] = self.params.default_position
        mj.mj_forward(m, d)
        # Start with the foot capsules on the flat spawn surface.
        d.qpos[2] -= min(d.geom_xpos[self.feet, 2] - m.geom_size[self.feet, 0])
        mj.mj_forward(m, d)
        zero = np.zeros(3, dtype=np.float32)
        joints = self.joints_type(self.params.layout, self.params.default_position.copy(),
                                  np.zeros_like(self.params.default_position))
        frame = self.frame_type(joints, d.qpos[3:7], d.qvel[3:6], zero)
        self.policy.reset(frame)
        # Head defaults from the deployed ELF3 joint resolver.
        target = np.zeros(m.nu)
        kp, kd = np.full(m.nu, 16.747), np.full(m.nu, 1.066)

        def sample():
            w, x, y, z = d.qpos[3:7]
            yaw = atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
            origin = d.site(reference_site).xpos if reference_site else d.qpos
            return d.time, origin[:2].copy(), yaw, d.geom_xpos[self.feet, :2].mean(axis=0)

        for ms in range(-warmup_ms, pulse_ms + OBSERVE_MS, CONTROL_MS):
            joints.position[:] = d.qpos[self.q[:-2]]
            joints.velocity[:] = d.qvel[self.v[:-2]]
            frame.command = command if 0 <= ms < pulse_ms else zero
            output = self.policy.step(frame, CONTROL_MS / 1000).joints
            target[:-2], kp[:-2], kd[:-2] = output.position, output.kp, output.kd
            for _ in range(self.substeps):
                # Sample after forward kinematics and before integrating this step.
                mj.mj_step1(m, d)
                if ms >= 0:
                    yield sample()
                d.ctrl[self.act] = kp * (target - d.qpos[self.q]) - kd * d.qvel[self.v]
                mj.mj_step2(m, d)
        mj.mj_forward(m, d)
        yield sample()


def run(sim, direction, amplitude, pulse_ms, trial):
    axis = PROFILES[direction][1]
    command = np.array(axis, dtype=np.float32) * amplitude
    # Vary the start time in the standing gait instead of repeating an identical reset.
    warmup_ms = 2000 + 140 * (trial - 1)
    return measure(direction, amplitude, pulse_ms, trial, warmup_ms,
                   sim.samples(command, pulse_ms, warmup_ms))


def summary(rows):
    direction = rows[0].direction
    label, (x, y, turn), _, _ = PROFILES[direction]
    valid = [r for r in rows if r.status == "complete"]
    text = f"{label} {rows[0].pulse_ms:4d} ms  完成 {len(valid)}/{len(rows)}"
    if valid:
        values = [turn*r.yaw_deg if turn else x*r.x_cm + y*r.y_cm for r in valid]
        unit = "°" if turn else " cm"
        text += f"  目标方向 {mean(values):.2f} ± {pstdev(values):.2f}{unit}"
        if not turn:
            feet = mean(x*r.foot_center_x_cm + y*r.foot_center_y_cm for r in valid)
            text += f"  双脚中心 {feet:.2f} cm"
            if x:
                text += f"  左向偏移 {mean(r.y_cm for r in valid):+.2f} cm"
            else:
                text += f"  前向偏移 {mean(r.x_cm for r in valid):+.2f} cm"
        text += f"  最大平移 {max(r.peak_cm for r in valid):.2f} cm"
    if len(valid) < len(rows):
        text += f"  {len(rows)-len(valid)} 次预测超出 10 cm，已中止并排除"
    return text


def main():
    parser = argparse.ArgumentParser(description="ELF3 正常步态运动能力测试（仅 MuJoCo 仿真）")
    parser.add_argument("--direction", choices=PROFILES, help="默认测试全部六个方向")
    parser.add_argument("--amplitude", type=float, help="步态策略输入幅值，设为 0 可测静止漂移")
    parser.add_argument("--pulse-ms", type=int, nargs="+", help="指令持续时间，单位毫秒，按 20 ms 递增")
    parser.add_argument("--repeat", type=int, default=3, help="每种指令的重复次数")
    parser.add_argument("--output", type=Path, default=Path("validation/motion-probe.csv"))
    args = parser.parse_args()
    if args.amplitude is not None and (not isfinite(args.amplitude) or args.amplitude < 0):
        parser.error("输入幅值须为非负有限数值")
    if args.repeat < 1 or any(t <= 0 or t % CONTROL_MS for t in args.pulse_ms or []):
        parser.error("重复次数须为正整数，持续时间须为 20 ms 的正整数倍")
    sim = Elf3Simulation()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(Result.__annotations__))
        writer.writeheader()
        for direction in [args.direction] if args.direction else PROFILES:
            _, _, amplitude, pulses = PROFILES[direction]
            if args.amplitude is not None:
                amplitude = args.amplitude
            for ms in args.pulse_ms or pulses:
                rows = [run(sim, direction, amplitude, ms, i+1) for i in range(args.repeat)]
                writer.writerows(asdict(r) for r in rows)
                stream.flush()
                print(summary(rows), flush=True)
    print(f"仿真明细已保存到 {args.output}")


if __name__ == "__main__":
    main()
