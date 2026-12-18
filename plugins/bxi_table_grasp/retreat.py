"""Walk straight backwards with rear clearance checks until the navigation front zone clears."""

import asyncio
from contextlib import asynccontextmanager, suppress
from math import atan2, cos, sin, sqrt
import os
from pathlib import Path
import tempfile
import time

import numpy as np
import yaml


REVERSE_COMMAND = "/bxi/table_grasp/reverse_cmd_vel"


@asynccontextmanager
async def motion_monitor(node, check_control):
    from ament_index_python.packages import get_package_prefix
    from lifecycle_msgs.srv import ChangeState

    nav_root = Path(get_package_prefix("nav"))
    config_path = nav_root / "share/nav/config/collision_monitor_params.yaml"
    executable = nav_root / "lib/nav/collision_monitor_with_status"
    config = yaml.safe_load(config_path.read_text())["collision_monitor"]["ros__parameters"]
    monitor_node = "table_grasp_reverse_monitor"
    config["polygons"] = [name for name in config["polygons"] if name != "FrontStop"]
    if not any(config[name]["action_type"] == "approach" and config[name].get("enabled", True)
               for name in config["polygons"]):
        raise RuntimeError("原避障配置缺少启用的近身预测保护")
    config["cmd_vel_in_topic"] = REVERSE_COMMAND
    # Keep the existing gateway input, with its manual-control and watchdog handling.
    client = node.create_client(ChangeState, f"/{monitor_node}/change_state")

    async def wait_until(ready):
        deadline = time.monotonic() + 5.
        while not ready():
            check_control()
            if process.returncode is not None or time.monotonic() >= deadline:
                raise RuntimeError("后退专用避障进程未就绪")
            await asyncio.sleep(.05)

    try:
        with tempfile.TemporaryDirectory(prefix="bxi-reverse-monitor-") as directory:
            params = Path(directory) / "monitor.yaml"
            params.write_text(yaml.safe_dump({monitor_node: {"ros__parameters": config}}))
            libraries = os.pathsep.join(filter(None, (str(nav_root / "lib"), os.getenv("LD_LIBRARY_PATH"))))
            process = await asyncio.create_subprocess_exec(
                str(executable), "--ros-args", "-r", f"__node:={monitor_node}",
                "-r", "/nav/obstacle_state:=/bxi/table_grasp/reverse_obstacle_state",
                "--params-file", str(params), env={**os.environ, "LD_LIBRARY_PATH": libraries})
            try:
                await wait_until(client.service_is_ready)
                for transition in (1, 3):  # Configure, then activate the lifecycle node.
                    request = ChangeState.Request()
                    request.transition.id = transition
                    reply = client.call_async(request)
                    await wait_until(reply.done)
                    if not reply.result().success:
                        raise RuntimeError("后退专用避障进程启动失败")

                def check_monitor():
                    check_control()
                    if process.returncode is not None:
                        raise RuntimeError("后退专用避障进程已退出")

                yield check_monitor
            finally:
                if process.returncode is None:
                    with suppress(ProcessLookupError):
                        process.terminate()
                    try:
                        await asyncio.wait_for(process.wait(), timeout=2.)
                    except asyncio.TimeoutError:
                        with suppress(ProcessLookupError):
                            process.kill()
                        await process.wait()
    finally:
        node.destroy_client(client)


def rotation(yaw):
    return np.array([[cos(yaw), -sin(yaw)], [sin(yaw), cos(yaw)]])


def yaw(quaternion):
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    return atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def convex_outline(points):
    points = sorted(set(map(tuple, points)))

    def half(sequence):
        outline = []
        for point in sequence:
            while len(outline) > 1:
                a, b = outline[-2:]
                if (b[0]-a[0])*(point[1]-a[1]) > (b[1]-a[1])*(point[0]-a[0]):
                    break
                outline.pop()
            outline.append(point)
        return outline[:-1]

    return np.array(half(points) + half(reversed(points)))


def swept(footprint, points, distance, margin):
    # At every lateral coordinate a convex footprint spans a single interval.
    # A straight reverse extends that interval backwards by the retreat distance.
    edges = np.roll(footprint, -1, axis=0) - footprint
    normals = np.stack((-edges[:, 1], edges[:, 0]), axis=1)
    if np.sum(normals * (footprint.mean(axis=0) - footprint)) < 0:
        normals *= -1
    limits = np.sum(normals * footprint, axis=1)
    limits -= np.maximum(0., normals[:, 0]) * distance + margin * np.linalg.norm(normals, axis=1)
    lateral = points[:, 1]
    return ((lateral >= footprint[:, 1].min() - margin)
            & (lateral <= footprint[:, 1].max() + margin)
            & np.all(points @ normals.T >= limits, axis=1))


class RetreatCorridor:
    def __init__(self, footprint, grid, position, heading):
        self.footprint = convex_outline(footprint)
        if len(self.footprint) < 3:
            raise RuntimeError("后退机身轮廓无法构成多边形")
        self.resolution = grid.metadata.resolution
        self.anchor = self.origin(grid)
        self.margin = self.resolution / sqrt(2)
        points, costs = self.occupied(grid)
        local = (points - position) @ rotation(heading)
        front = (local[:, 0] > self.margin) & (costs != 255)
        initial = front & swept(self.footprint, local, 0., self.margin)
        # Rolling costmaps move their origin in whole cells. Keep the exception
        # tied to the original world cells throughout this backwards segment.
        self.front_contacts = set(map(tuple, self.cell_ids(points[initial])))

    @staticmethod
    def origin(grid):
        p = grid.metadata.origin.position
        return np.array([p.x, p.y])

    def cell_ids(self, points):
        return np.rint((points - self.anchor) / self.resolution - .5).astype(int)

    def occupied(self, grid):
        m = grid.metadata
        cells = np.asarray(grid.data).reshape(m.size_y, m.size_x)
        rows, cols = np.where(cells >= 253)
        return self.origin(grid) + m.resolution * (np.column_stack((cols, rows)) + .5), cells[rows, cols]

    def blocker(self, grid, position, heading, distance):
        m = grid.metadata
        if m.resolution != self.resolution:
            return "后退过程中局部地图分辨率变化"
        turn = rotation(heading)
        outline = np.concatenate((self.footprint, self.footprint - [distance, 0.])) @ turn.T + position
        origin = self.origin(grid)
        if np.any(outline.min(axis=0) - self.margin < origin) or np.any(
                outline.max(axis=0) + self.margin >= origin + self.resolution * np.array([m.size_x, m.size_y])):
            return "后退通道超出局部代价地图范围"
        points, costs = self.occupied(grid)
        ids = self.cell_ids(points)
        self.front_contacts.intersection_update(map(tuple, ids[costs != 255]))
        local = (points - position) @ turn
        in_footprint = swept(self.footprint, local, 0., self.margin)
        # Receding from a front-edge cost inflation already under the current
        # footprint adds no occupied cells to the path behind the robot.
        front_inflation = (costs == 253) & (local[:, 0] > self.margin) & in_footprint
        hits = swept(self.footprint, local, distance, self.margin) & ~front_inflation
        for cell, xy, cost in zip(ids[hits], local[hits], costs[hits]):
            if cost == 255 or xy[0] <= self.margin or tuple(cell) not in self.front_contacts:
                kind = "未知格" if cost == 255 else "占用格"
                return f"后退通道命中{kind}，机身坐标 x={xy[0]:.2f} m、y={xy[1]:.2f} m（代价 {cost}）"
        return None

    def clear(self, grid, position, heading, distance):
        return self.blocker(grid, position, heading, distance) is None


class OdometrySampleError(RuntimeError):
    pass


def table_outside_zone(table, zone, position, heading):
    # Separating-axis test for the two convex outlines in base_link.
    table = (table - position) @ rotation(heading)
    for polygon in (table, zone):
        edges = np.roll(polygon, -1, axis=0) - polygon
        axes = np.stack((-edges[:, 1], edges[:, 0]))
        a, b = table @ axes, zone @ axes
        if np.any(a.max(axis=0) < b.min(axis=0)) or np.any(b.max(axis=0) < a.min(axis=0)):
            return True
    return False


async def reverse_until_clear(node, check_control, table_outline, obstacles, timeout, report):
    from geometry_msgs.msg import PolygonStamped, Twist
    from nav2_msgs.srv import GetCostmap
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener
    table = convex_outline(table_outline)
    zone = np.asarray(obstacles.zone)

    footprint_msg = None

    def footprint_callback(message):
        nonlocal footprint_msg
        footprint_msg = message

    listener_buffer = Buffer()
    listener = TransformListener(listener_buffer, node)
    sub = node.create_subscription(PolygonStamped, "/local_costmap/published_footprint", footprint_callback, 1)
    costmap = node.create_client(GetCostmap, "/local_costmap/get_costmap")
    publisher = node.create_publisher(Twist, REVERSE_COMMAND, 10)
    sent = False

    async def read_costmap():
        future = costmap.call_async(GetCostmap.Request())
        until = time.monotonic() + .8
        while not future.done():
            check_control()
            if time.monotonic() >= until:
                raise TimeoutError("未取得后退所需的局部代价地图")
            await asyncio.sleep(.02)
        grid = future.result().map
        if grid.header.frame_id != "odom" or grid.metadata.resolution <= 0.:
            raise RuntimeError("后退局部代价地图坐标系或分辨率无效")
        return grid

    last_stamp = 0

    def get_pose():
        nonlocal last_stamp
        try:
            transform = listener_buffer.lookup_transform("odom", "base_link", Time())
        except TransformException as exc:
            raise OdometrySampleError("未收到后退的里程计变换") from exc
        stamp = Time.from_msg(transform.header.stamp).nanoseconds
        age = node.get_clock().now().nanoseconds - stamp
        if stamp < last_stamp or age < -500_000_000:
            raise RuntimeError("后退的里程计时间戳异常")
        last_stamp = stamp
        if age > 500_000_000:
            raise OdometrySampleError(f"后退的里程计变换已过期（{age / 1e6:.0f} ms）")
        pose = transform.transform
        position, heading = np.array([pose.translation.x, pose.translation.y]), yaw(pose.rotation)
        if not np.isfinite([*position, heading]).all():
            raise RuntimeError("后退的里程计位姿无效")
        return position, heading

    async def checked_pose(grid):
        nonlocal sent
        check_control()
        try:
            position, heading = get_pose()
        except OdometrySampleError:
            publisher.publish(Twist())
            sent = True
            deadline = time.monotonic() + .8
        else:
            return position, heading, grid

        while time.monotonic() < deadline:
            previous = last_stamp
            await asyncio.sleep(.02)
            check_control()
            try:
                get_pose()
                if last_stamp <= previous:
                    continue
                grid = await read_costmap()
                check_control()
                position, heading = get_pose()
            except OdometrySampleError:
                continue
            if time.monotonic() < deadline:
                return position, heading, grid
        raise TimeoutError("后退已停车，等待有效的新里程计和局部地图超时")

    try:
        until = time.monotonic() + 3.
        while True:
            check_control()
            footprint = footprint_msg
            try:
                if (footprint and costmap.service_is_ready()
                        and publisher.get_subscription_count()):
                    pose_at_footprint = listener_buffer.lookup_transform(
                        "base_link", footprint.header.frame_id, Time.from_msg(footprint.header.stamp))
                    break
            except TransformException:
                pass
            if time.monotonic() >= until:
                raise RuntimeError("后退所需的机身轮廓、局部地图或速度通道未就绪")
            await asyncio.sleep(.05)
        points = np.array([(p.x, p.y) for p in footprint.polygon.points])
        offset = pose_at_footprint.transform
        points = points @ rotation(yaw(offset.rotation)).T + [offset.translation.x, offset.translation.y]
        if len(points) < 3 or not np.isfinite(points).all():
            raise RuntimeError("后退机身轮廓无效")
        grid = await read_costmap()
        start, heading, grid = await checked_pose(grid)
        forward = rotation(heading)[:, 0]
        corridor = RetreatCorridor(points, grid, start, heading)
        until = time.monotonic() + timeout
        reverse = Twist()
        # The installed gait policy lifts its feet at this command on the
        # flat-ground simulation. The former 0.12 m/s command stayed in stance.
        reverse.linear.x = -.27
        lookahead = abs(reverse.linear.x) * 2.  # Existing NearStop prediction horizon, in seconds.
        while time.monotonic() < until:
            current, angle, grid = await checked_pose(grid)
            if time.monotonic() >= until:
                break
            traveled = max(0., float((start - current) @ forward))
            report(traveled)
            if cos(angle - heading) <= 0.:
                raise RuntimeError("机器人朝向已改变，无法确认直线后退")
            scan = obstacles.snapshot()["scan"]
            if scan is not None and not scan["hits"] and table_outside_zone(table, zone, current, angle):
                return traveled
            if scan is None:
                publisher.publish(Twist())
            else:
                blocked = corridor.blocker(grid, current, angle, lookahead)
                if blocked:
                    raise RuntimeError(blocked)
                publisher.publish(reverse)
            sent = True
            await asyncio.sleep(.06)
            grid = await read_costmap()
        raise TimeoutError("后退超时，未确认前方避障区已清空")
    finally:
        try:
            if sent:
                publisher.publish(Twist())
                await asyncio.sleep(.1)
        finally:
            listener.unregister()
            node.destroy_subscription(sub)
            node.destroy_client(costmap)
            node.destroy_publisher(publisher)
