"""Read fresh ROS camera images for prompt selection and post-STOP verification."""

import argparse
import asyncio
import base64
import io
import json
import math
import os
import shlex
import subprocess
import time


def holding(state, connection, session, stop_id):
    ack = state.get("last_command") or {}
    return (state.get("active") is True and state.get("connected") is True
            and state.get("connection_id") == connection and state.get("session_id") == session
            and state.get("phase") == "holding"
            and ack.get("request_id") == stop_id and ack.get("ok") is True)


def jpeg(msg):
    from PIL import Image

    if msg.encoding not in ("rgb8", "bgr8") or msg.width <= 0 or msg.height <= 0:
        raise ValueError(f"不支持的相机图像格式：{msg.encoding}")
    if msg.step < msg.width * 3 or len(msg.data) != msg.height * msg.step:
        raise ValueError("相机图像行步长错误")
    image = Image.frombytes("RGB", (msg.width, msg.height), bytes(msg.data),
                            "raw", msg.encoding[:3].upper(), msg.step, 1)
    image.thumbnail((848, 480))
    with io.BytesIO() as buffer:
        image.save(buffer, format="JPEG", quality=92)
        return base64.b64encode(buffer.getvalue()).decode("ascii")


async def prompt_images(node, config):
    """Use the running workbench executor for one fresh frame per camera."""
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    topics = config["camera_topics"]
    cameras = {"head": topics["head"], "left": topics.get("left", "/hardware/left_wrist_camera/color/image_raw"),
               "right": topics["right"]}
    loop = asyncio.get_running_loop()
    ready = asyncio.Event()
    start = node.get_clock().now().nanoseconds
    frames = {}
    subscriptions = []

    def receive(msg, name):
        stamp = msg.header.stamp
        if stamp.sec * 1_000_000_000 + stamp.nanosec >= start and name not in frames:
            frames[name] = msg
            if len(frames) == len(cameras):
                loop.call_soon_threadsafe(ready.set)

    try:
        for name, topic in cameras.items():
            subscriptions.append(node.create_subscription(
                Image, topic, lambda msg, name=name: receive(msg, name), qos_profile_sensor_data))
        await asyncio.wait_for(ready.wait(), config["camera_timeout_s"])
    except asyncio.TimeoutError:
        raise TimeoutError(f"提示词选择未收到相机新帧：{', '.join(cameras.keys() - frames.keys())}") from None
    finally:
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
    return await asyncio.to_thread(lambda: {name: jpeg(frames[name]) for name in cameras})


def grasp_pose(state, received_ns):
    values = state.get("state")
    joint_time = state.get("joint_mono")
    gripper_times = state.get("gripper_mono") or ()
    if (not isinstance(values, list) or len(values) != 33 or len(gripper_times) != 2
            or not all(type(value) in (int, float) and math.isfinite(value)
                       for value in (*values, joint_time, *gripper_times))):
        return None
    return {
        "recorded_at_ns": received_ns,
        "connection_id": state["connection_id"],
        "session_id": state["session_id"],
        "stop_request_id": state["last_command"]["request_id"],
        "joint_mono": joint_time,
        "gripper_mono": list(gripper_times),
        "state": values,
    }


def take_snapshot(connection, session, stop_id, topics, timeout):
    environment = subprocess.run(["systemctl", "show", "-p", "Environment", "--value",
                                  "ros_elf_launch.service"], capture_output=True, text=True, timeout=2)
    for entry in shlex.split(environment.stdout):
        key, _, value = entry.partition("=")
        if key in ("ROS_DOMAIN_ID", "RMW_IMPLEMENTATION", "ROS_LOCALHOST_ONLY", "CYCLONEDDS_URI"):
            os.environ[key] = value
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    rclpy.init(args=[])
    node = rclpy.create_node("bxi_table_grasp_snapshot")
    frames = {}
    pose = None
    confirmed_ns = None
    changed = False

    def control(msg):
        nonlocal confirmed_ns, changed, pose
        state = json.loads(msg.data)
        if holding(state, connection, session, stop_id):
            if confirmed_ns is None:
                confirmed_ns = node.get_clock().now().nanoseconds
            if not topics:
                pose = grasp_pose(state, time.time_ns())
        elif confirmed_ns is not None:
            changed = True

    def camera(msg, name):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if confirmed_ns is not None and stamp >= confirmed_ns:
            frames[name] = (stamp, msg)

    try:
        node.create_subscription(String, "/model_deployment/control", control, 1)
        for name, topic in topics.items():
            node.create_subscription(Image, topic, lambda msg, name=name: camera(msg, name), qos_profile_sensor_data)
        until = time.monotonic() + timeout
        while time.monotonic() < until and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if changed:
                raise RuntimeError("取帧期间机器人退出本次保持会话")
            if pose is not None:
                return pose
            if len(frames) == 2:
                return {name: {"stamp_ns": stamp, "jpeg": jpeg(msg)} for name, (stamp, msg) in frames.items()}
        if not topics:
            raise TimeoutError("未收到本次抓取的关节和夹爪反馈")
        raise TimeoutError("未收到本次 STOP 对应的保持状态和两路新帧")
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("connection")
    parser.add_argument("session")
    parser.add_argument("stop_id", type=int)
    parser.add_argument("timeout", type=float)
    parser.add_argument("head_topic")
    parser.add_argument("right_topic")
    parser.add_argument("--pose-only", action="store_true")
    args = parser.parse_args()
    topics = {} if args.pose_only else {"head": args.head_topic, "right": args.right_topic}
    print(json.dumps(take_snapshot(args.connection, args.session, args.stop_id, topics, args.timeout)))


if __name__ == "__main__":
    main()
