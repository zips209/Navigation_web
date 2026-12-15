"""Exercise sensor -> mapping -> save -> idle against a running SLAM manager.

Run in an isolated ROS_DOMAIN_ID, with the same OS permissions as the service.
No navigation goals or motion commands are sent.
"""
import json
import time
import uuid
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import OccupancyGrid
from bxi_nav_interfaces.action import BuildMap
from bxi_nav_interfaces.srv import SaveMap, SetRuntimeMode


def main():
    rclpy.init()
    node = rclpy.create_node("bxi_static_mapping_validation")
    report = {"point_cloud_frames": 0, "known_cells": 0}

    def cloud(msg):
        report["point_cloud_frames"] += 1
        report["last_cloud_points"] = msg.width * msg.height

    def grid(msg):
        report["known_cells"] = sum(x >= 0 for x in msg.data)
        report["grid"] = [msg.info.width, msg.info.height]

    node.create_subscription(PointCloud2, "/cloud_registered", cloud, qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid, "/map", grid, 1)
    mode = node.create_client(SetRuntimeMode, "/slam/runtime/set_mode")
    save = node.create_client(SaveMap, "/mapping/save")
    build = ActionClient(node, BuildMap, "/mapping/build")

    def await_result(future, timeout=90):
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError("ROS operation did not finish")
        return future.result()

    def set_mode(value):
        if not mode.wait_for_service(timeout_sec=15):
            raise RuntimeError("SLAM runtime service unavailable")
        result = await_result(mode.call_async(SetRuntimeMode.Request(
            request_id=uuid.uuid4().hex, mode=value)))
        if not result.accepted:
            raise RuntimeError(result.message)

    try:
        set_mode(1)
        if not build.wait_for_server(timeout_sec=30):
            raise RuntimeError("Mapping action unavailable")
        name = "deployment_check_" + time.strftime("%Y%m%d_%H%M%S")
        goal = await_result(build.send_goal_async(BuildMap.Goal(
            map_name=name, session_id=uuid.uuid4().hex)))
        if not goal.accepted:
            raise RuntimeError("Mapping action rejected")
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.5)
            if report["point_cloud_frames"] >= 20 and report["known_cells"] > 0:
                break
        if report["known_cells"] == 0:
            raise RuntimeError("No observed cells in live map")
        if not save.wait_for_service(timeout_sec=10):
            raise RuntimeError("Map saving service unavailable")
        result = await_result(save.call_async(SaveMap.Request(map_name=name)), timeout=180)
        if not result.success:
            raise RuntimeError(result.message)
        report["files"] = {}
        for key in ("map_pgm_path", "map_yaml_path", "map_pcd_path"):
            path = Path(getattr(result, key))
            report["files"][key] = {"path": str(path), "bytes": path.stat().st_size}
        report["success"] = True
    finally:
        try:
            set_mode(0)
        finally:
            node.destroy_node()
            rclpy.shutdown()
    print(json.dumps(report, indent=2), flush=True)


if __name__ == "__main__":
    main()
