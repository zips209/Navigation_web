"""Read the navigation laser and stop feedback without publishing commands."""
from pathlib import Path
import time

import numpy as np
import yaml


class ObstacleMonitor:
    def __init__(self, config):
        self.frame = config['base_frame_id']
        self.timeout = config['source_timeout']
        polygon = np.asarray(config['FrontStop']['points'], dtype=float).reshape(-1, 2)
        self.zone = polygon.tolist()
        self.edges = list(zip(polygon, np.roll(polygon, -1, axis=0)))
        self.extent = float(polygon[:, 0].max()) * 2
        self.scan = self.feedback = (0., None)
        self.approach = None

    @classmethod
    def subscribe(cls, node):
        from ament_index_python.packages import get_package_share_directory
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import UInt8
        from plugins.bxi_table_grasp.retreat import APPROACH_SCAN, APPROACH_STATUS

        path = Path(get_package_share_directory('nav')) / 'config/collision_monitor_params.yaml'
        config = yaml.safe_load(path.read_text())['collision_monitor']['ros__parameters']
        monitor = cls(config)
        node.create_subscription(LaserScan, config['scan']['topic'], monitor.receive_scan, qos_profile_sensor_data)
        node.create_subscription(UInt8, '/nav/obstacle_state', monitor.receive_status, qos_profile_sensor_data)
        monitor.approach = cls(config)
        node.create_subscription(LaserScan, APPROACH_SCAN, monitor.approach.receive_scan, qos_profile_sensor_data)
        node.create_subscription(UInt8, APPROACH_STATUS, monitor.approach.receive_status, qos_profile_sensor_data)
        return monitor

    def receive_status(self, msg):
        self.feedback = time.monotonic(), msg.data

    def receive_scan(self, msg):
        if msg.header.frame_id != self.frame:
            return
        r = np.asarray(msg.ranges)
        angles = msg.angle_min + np.arange(r.size) * msg.angle_increment
        keep = np.isfinite(r) & (r >= msg.range_min) & (r <= min(msg.range_max, self.extent))
        r, angles = r[keep], angles[keep]
        x, y = r * np.cos(angles), r * np.sin(angles)
        inside = np.zeros(len(r), dtype=bool)
        for (x0, y0), (x1, y1) in self.edges:
            if y0 != y1:
                inside ^= ((y0 > y) != (y1 > y)) & (x < x0 + (y-y0) * (x1-x0) / (y1-y0))
        points = np.column_stack((x, y)).round(3)
        self.scan = time.monotonic(), dict(zone=self.zone, hits=points[inside].tolist(),
                                           nearby=points[~inside].tolist(),
                                           nearest=float(r[inside].min()) if inside.any() else None)

    def snapshot(self):
        if self.approach:
            current = self.approach.snapshot()
            if current["scan"] is not None:
                return dict(current, approach=True)
        now = time.monotonic()
        scan_at, scan = self.scan
        status_at, status = self.feedback
        return dict(scan=scan if now - scan_at < self.timeout else None,
                    status=status if now - status_at < self.timeout else None)
