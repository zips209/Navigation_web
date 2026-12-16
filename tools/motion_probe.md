# ELF3 小幅运动测试

在导航项目根目录运行。工具使用本机 `/opt/bxi/bxi_rl_controller_ros2_example` 中的 ELF3 模型、正常步态策略和 `amp_terrain.onnx`，依赖 MuJoCo 和 ONNX Runtime。全程离线仿真，不连接真机。

```bash
# 六个方向，26 组参数，每组 3 次
.venv/bin/python tools/motion_probe.py

# 单独比较侧移的几个时长，保存到独立文件
.venv/bin/python tools/motion_probe.py --direction left --pulse-ms 160 200 260 --repeat 3 --output validation/left.csv

# 测量零输入时的自然晃动
.venv/bin/python tools/motion_probe.py --direction forward --amplitude 0 --pulse-ms 300 --output validation/rest.csv
```

- 方向可选 `forward`、`backward`、`left`、`right`、`turn-left`、`turn-right`。持续时间按 20 ms 递增。`--amplitude` 是步态策略的输入幅值，平移默认 0.48，旋转默认 1.0，不能直接换算为实际速度或距离。
- 每轮单独复位，首轮先站立 2 秒，后续每轮增加 140 ms，改变开始运动的时刻。指令结束后输入归零，继续观察 2 秒，以最后 200 ms 的均值计算终点。
- 从指令开始到观察结束，每个物理步都检查躯干相对起点的水平直线距离，包括旋转漂移。预测超过 10 cm 就中止该轮并标记 `limit`，保留越界前的峰值，终点留空。角度可超过 30°。这项仿真检查无法保证真机停在 10 cm 内。

## 如何读结果

终端显示完成轮次的目标方向均值 ± 总体标准差。平移还显示双脚中心沿目标方向的位移和躯干在另一条水平轴上的偏移。例如，左移时“目标方向 4.83 cm，前向偏移 +2.98 cm”表示机器人同时向桌子靠近了约 3 cm（假设正对桌子）。比较躯干和双脚中心的位移可以区分晃动和迈步。

默认每次覆盖 `validation/motion-probe.csv`，每行对应一轮。以开始时的朝向为准，前方为 X 正向，左方为 Y 正向，左转为正角度。

| 字段 | 含义 |
| --- | --- |
| `peak_cm` | 全程已接受样本中，躯干距离起点的最大水平距离 |
| `x_cm`、`y_cm`、`yaw_deg` | 躯干最终净位移和累计转角 |
| `foot_center_x_cm`、`foot_center_y_cm` | 左右脚中心连线中点的净位移 |
| `stop_*` | 指令归零瞬间的躯干位移和累计转角 |
| `after_stop_cm`、`after_stop_deg` | 从指令归零到终点的水平直线距离和转角变化 |
| `settle_ms` | 归零后到持续保持在终点 1 cm、1° 范围内的时间，未达到则留空，仅用于统计 |
| `tail_sway_cm` | 最后 200 ms 内躯干距终点均值的最大水平距离 |
