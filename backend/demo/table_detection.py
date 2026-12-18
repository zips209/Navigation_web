"""Find the small pedestal table in current registered lidar scans and plan a facing approach."""
import json
import math
import threading
import time
import uuid

import numpy as np
from scipy.optimize import brentq
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import ConvexHull, cKDTree

from backend.config import load_workflow
from backend.robot.perception.ground import floor_plane


# Geometry of merged_80x75.glb, in metres. The post tapers below the top.
TOP_RADIUS = .40
TOP_HEIGHT = .75
POST_RADIUS = .036
VOXEL = .03


class InsufficientTableScan(ValueError):
    """More views of the current scene may resolve this match."""


def _round_table_center(top, support):
    # A partial scan biases the tabletop mean toward the visible edge.
    # Locate the narrow vertical post and check the rim around its axis.
    if not len(support) or np.ptp(support[:, 2]) < 2 * POST_RADIUS:
        return None
    center = np.median(support[:, :2], axis=0)
    if np.median(np.linalg.norm(support[:, :2] - center, axis=1)) > POST_RADIUS:
        return None
    radii = np.linalg.norm(top[:, :2] - center, axis=1)
    if abs(np.quantile(radii, .95) - TOP_RADIUS) <= VOXEL:
        return center


def match_table(frames):
    if not frames:
        raise ValueError('本次未收到已对齐的实时雷达点云，请检查雷达和定位。')
    points = np.concatenate(frames)
    # A voxel gets one vote even when many scans observe the same surface.
    _, keep = np.unique(np.floor(points / VOXEL).astype(np.int32), axis=0, return_index=True)
    points = points[np.sort(keep)]
    plane = floor_plane(points)
    if plane is None:
        raise InsufficientTableScan('这次扫描未识别出地面，请让雷达同时看到地面和小桌。')
    height = points[:, 2] - (points[:, :2] @ plane[:2] + plane[2])
    # The observed top is about 0.75 m high.
    band = points[(height > .65) & (height < .85)]
    if len(band) < 14:
        raise InsufficientTableScan('当前扫描中未匹配到小桌台面。')
    distances, indices = cKDTree(points).query(band, k=14)
    neighbors = points[indices]
    neighbors -= neighbors.mean(axis=1, keepdims=True)
    values, vectors = np.linalg.eigh(neighbors.transpose(0, 2, 1) @ neighbors)
    flat = band[(abs(vectors[:, 2, 0]) > .93) & (values[:, 0] < .13 * values[:, 1])
                & (distances[:, -1] < .38)]
    below = points[(height > .15) & (height < .60)]
    matches = _table_candidates(flat, below, plane, round_only=False)

    # At range the local normals scatter. Check the known tabletop height
    # relative to the floor, requiring both a narrow post and its circular rim.
    level = points[np.abs(height - TOP_HEIGHT) < VOXEL]
    for table in _table_candidates(level, below, plane, round_only=True):
        if not any(math.hypot(table['x'] - m['x'], table['y'] - m['y']) < TOP_RADIUS for m in matches):
            matches.append(table)
    if not matches:
        raise InsufficientTableScan('当前扫描中未找到小桌，请让雷达看到桌面和桌柱后重新匹配。')
    if len(matches) > 1:
        raise ValueError('当前扫描中有多张相似的小桌，无法确定目标。')
    return matches[0]


def _table_candidates(surface, below, plane, *, round_only):
    pairs = cKDTree(surface * [1, 1, 3]).query_pairs(.25, output_type='ndarray')
    edges = coo_matrix((np.ones(len(pairs)), pairs.T), shape=(len(surface), len(surface)))
    count, labels = connected_components(edges, directed=False)
    matches = []
    for label in range(count):
        top = surface[labels == label]
        if len(top) < 14:
            continue
        axes = np.linalg.eigh(np.cov(top[:, :2].T))[1]
        width, length = np.sort(np.ptp(top[:, :2] @ axes, axis=0))
        if length > 1.05:
            continue
        # A visible arc can be shorter than the minimum span of a full table.
        center = top[:, :2].mean(axis=0)
        radius = np.linalg.norm(below[:, :2] - center, axis=1)
        post = _round_table_center(top, below[radius < TOP_RADIUS])
        if post is not None:
            center = post
            width = length = 2 * TOP_RADIUS
            angles = np.linspace(0, 2 * np.pi, 96, endpoint=False)
            outline = center + TOP_RADIUS * np.column_stack((np.cos(angles), np.sin(angles)))
        else:
            # Preserve the observed outline for other supported tabletop shapes.
            if round_only or length < .60 or not .50 <= width <= .95:
                continue
            support = radius[radius < width / 2]
            if not len(support) or np.median(support) > width / 3:
                continue
            outline = top[ConvexHull(top[:, :2]).vertices, :2]
        matches.append(dict(x=float(center[0]), y=float(center[1]),
                            height=float(np.median(top[:, 2]) - center @ plane[:2] - plane[2]),
                            width=float(width), length=float(length),
                            outline=outline.tolist()))
    return matches


def nearest_edge(outline, point):
    starts = np.asarray(outline)
    segments = np.roll(starts, -1, axis=0) - starts
    fraction = np.sum((point - starts) * segments, axis=1) / np.sum(segments**2, axis=1)
    projections = starts + np.clip(fraction, 0, 1)[:, None] * segments
    return projections[np.argmin(np.linalg.norm(point - projections, axis=1))]


def imu_edge_distance(outline, position):
    """Horizontal distance from the IMU origin to the scanned convex tabletop."""
    polygon = np.asarray(outline)
    edges = np.roll(polygon, -1, axis=0) - polygon
    relative = position - polygon
    if np.all(edges[:, 0]*relative[:, 1] >= edges[:, 1]*relative[:, 0]):
        return 0.
    return float(np.linalg.norm(position - nearest_edge(polygon, position)))


def approach_goals(table, robot, plan, resolution):
    """Choose one approach ray for both the heading alignment and final stop."""
    settings = load_workflow()
    alignment_distance = settings['table_detection']['alignment_edge_distance_m']
    target_distance = settings['approach']['target_edge_distance_m']
    center = np.array([table['x'], table['y']])
    polygon = np.asarray(table['outline'])
    outer = np.linalg.norm(polygon-center, axis=1).max() + 2 * alignment_distance
    bearing = math.atan2(robot['y'] - table['y'], robot['x'] - table['x'])
    for offset in (0, 1, -1, 2, -2, 3, -3, 4):
        angle = bearing + offset * math.pi / 4
        direction = np.array([math.cos(angle), math.sin(angle)])
        yaw = math.atan2(-direction[1], -direction[0])
        goals = []
        for distance in (alignment_distance, target_distance):
            radius = brentq(lambda r: imu_edge_distance(polygon, center + r*direction) - distance,
                            0, outer)
            x, y = center + radius * direction
            if distance == alignment_distance:
                # Only the staging pose is a Nav2 goal.
                end = plan(x, y, yaw, start=None)
                if end is None or math.dist(end, (x, y)) > resolution / math.sqrt(2) + 1e-6:
                    break
            goals.append(dict(x=float(x), y=float(y), yaw=yaw))
        else:
            return goals
    raise ValueError('规划器未找到距桌沿 1 米的可达目标。')


class DemoPlanner:
    def __init__(self, node):
        from nav2_msgs.action import ComputePathToPose
        from rclpy.action import ActionClient
        from rcl_interfaces.srv import GetParameters
        self.parameters = node.create_client(GetParameters, '/local_costmap/local_costmap/get_parameters')
        self.action = ComputePathToPose
        self.client = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')

    @staticmethod
    def response(future, timeout):
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            raise ValueError('全局规划器未返回结果，请检查导航服务后重试。')
        return future.result()

    def footprint(self):
        from rcl_interfaces.srv import GetParameters
        if not self.parameters.wait_for_service(timeout_sec=3):
            raise ValueError('无法读取导航使用的机身轮廓。')
        result = self.response(self.parameters.call_async(GetParameters.Request(names=['footprint'])), 3)
        return json.loads(result.values[0].string_value)

    @staticmethod
    def _set_pose(target, x, y, yaw):
        target.header.frame_id = 'map'
        target.pose.position.x = x
        target.pose.position.y = y
        target.pose.orientation.z = math.sin(yaw / 2)
        target.pose.orientation.w = math.cos(yaw / 2)

    def plan(self, x, y, yaw, *, start=None):
        from action_msgs.msg import GoalStatus
        if not self.client.wait_for_server(timeout_sec=3):
            raise ValueError('全局规划器尚未就绪。')
        request = self.action.Goal()
        self._set_pose(request.goal, x, y, yaw)
        request.planner_id = 'SmacPlanner'
        request.use_start = start is not None
        if start is not None:
            self._set_pose(request.start, **start)
        # The ownership node already spins on a separate executor thread.
        handle = self.response(self.client.send_goal_async(request), 5)
        if not handle.accepted:
            raise ValueError('全局规划器未受理路径请求。')
        result = self.response(handle.get_result_async(), 10)
        if result.status == GoalStatus.STATUS_SUCCEEDED and result.result.path.poses:
            endpoint = result.result.path.poses[-1].pose.position
            return endpoint.x, endpoint.y
        return None


def plan_demo_table(adapter):
    config = load_workflow()["table_detection"]
    with adapter.lock:
        adapter.demo_plan = None
    adapter.refresh()
    with adapter.lock:
        identifier = adapter.runtime.get('active_map_id')
        transition = adapter.runtime.get('transition_id')
        robot = adapter.pose
    adapter.require_localized(identifier)
    if not identifier or robot is None:
        raise ValueError('正在等待机器人在当前地图中的定位。')
    # Use the full registered stream for matching. nav.cloud is throttled for preview.
    capture = dict(start_ms=int(time.time() * 1000), frames={}, extending=False, head_phase='')
    def receive_frame(stamp, xyz):
        with adapter.lock:
            if adapter.demo_capture is capture and capture['frames'] is not None and stamp > capture['start_ms']:
                capture['frames'].setdefault(stamp, xyz)

    with adapter.lock:
        tf = adapter._cloud_transforms()
        subscription = tf.subscribe_registered(receive_frame)
        adapter.demo_capture = capture
    try:
        def can_sweep():
            with adapter.lock:
                return adapter.demo_capture is capture and adapter._can_sweep(epoch)
        def reached(yaw):
            nonlocal sweep_end_ms
            with adapter.lock:
                capture['head_phase']='向右扫视' if yaw>0 else '转回正前方' if yaw<0 else '已回正'
                if yaw==0:
                    sweep_end_ms=int(time.time()*1000)
        def match_capture():
            with adapter.lock:
                if adapter.scan_cancel.is_set():
                    raise ValueError('桌面扫描已取消。')
                if adapter.demo_capture is not capture:
                    raise ValueError('采集期间定位已变化，请重新匹配。')
                frames = capture['frames'].copy()
            if sweep_end_ms is not None:
                sweep_count=sum(sweep_start_ms <= stamp <= sweep_end_ms for stamp in frames)
                adapter.note(f'本轮匹配使用 {len(frames)} 帧，其中 {sweep_count} 帧采于转头扫视期间。')
            return match_table(list(frames.values())), max(frames)

        epoch=adapter._estop_epoch
        sweep_start_ms=None
        for scan in range(2):
            sweep_end_ms=None
            adapter.scan_cancel.wait(config["stationary_scan_s"])
            try:
                table, scan_ms = match_capture()
                break
            except InsufficientTableScan:
                with adapter.lock:
                    capture.update(extending=True, head_phase='')
            if adapter.head_scan and can_sweep():
                sweep_start_ms=int(time.time()*1000)
                with adapter.lock:capture['head_phase']='向左扫视'
                adapter.head_scan.sweep(can_sweep, reached, finished=adapter.scan_cancel.is_set)
            else:
                adapter.scan_cancel.wait(config["extended_scan_s"])
            try:
                table, scan_ms = match_capture()
                break
            except InsufficientTableScan:
                if scan == 1:
                    raise
                with adapter.lock:
                    capture.update(start_ms=int(time.time()*1000), frames={}, extending=False,
                                   head_phase='未找到小桌，正在重新扫描')
                adapter.note('首轮补扫后未找到小桌，自动重试一次。')
        with adapter.lock:capture['frames']=None
        if sweep_start_ms is not None:
            with adapter.lock:
                if adapter.pose is None or time.monotonic()-adapter.pose_received>1.25 or not can_sweep():
                    raise ValueError('头部扫描后未取得回正时的定位，请重新预览。')
                robot=adapter.pose
        if adapter.demo_planner is None:
            adapter.demo_planner = DemoPlanner(adapter.ownership.node)
        cell = next((m.get('resolution', .05) for m in adapter.maps if m['id']==identifier), .05)
        footprint = adapter.demo_planner.footprint()
        alignment, goal = approach_goals(table, robot, adapter.demo_planner.plan, cell)
        position = np.array([goal['x'], goal['y']])
        edge_distance = imu_edge_distance(table['outline'], position)
        if adapter.scan_cancel.is_set():
            raise ValueError('桌面扫描已取消。')
        adapter.refresh()
        with adapter.lock:
            if (adapter.scan_cancel.is_set() or adapter.demo_capture is not capture or adapter.runtime.get('transition_id') != transition
                    or adapter.runtime.get('active_map_id') != identifier):
                raise ValueError('定位已变化，请重新生成桌前目标。')
            adapter.demo_plan = dict(id=uuid.uuid4().hex, map_id=identifier, table=table, alignment=alignment, goal=goal,
                                  imu_edge_distance=edge_distance, footprint=footprint, scan_ms=scan_ms)
            return adapter.demo_plan
    finally:
        with adapter.lock:
            adapter.demo_capture = None
        tf.node.destroy_subscription(subscription)
