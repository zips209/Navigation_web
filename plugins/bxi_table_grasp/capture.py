"""Fresh ROS frames for prompt selection and concurrent wrist checks."""

import asyncio
import base64
import io


def wrist_topic(config, side):
    return config["camera_topics"].get(side, f"/hardware/{side}_wrist_camera/color/image_raw")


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

    cameras = {"head": config["camera_topics"]["head"], "left": wrist_topic(config, "left"),
               "right": wrist_topic(config, "right")}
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


async def wrist_frames(node, config, side):
    """Keep only the latest frame while Qwen is busy."""
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    loop = asyncio.get_running_loop()
    ready = asyncio.Event()
    latest = None
    last_stamp = node.get_clock().now().nanoseconds - 1

    def receive(msg):
        nonlocal latest
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp > last_stamp and (latest is None or stamp > latest[0]):
            latest = (stamp, msg)
            if not ready.is_set():
                loop.call_soon_threadsafe(ready.set)

    subscription = node.create_subscription(Image, wrist_topic(config, side), receive, qos_profile_sensor_data)
    try:
        while True:
            await asyncio.wait_for(ready.wait(), config["camera_timeout_s"])
            ready.clear()
            stamp, msg = latest
            if stamp > last_stamp:
                last_stamp = stamp
                yield {"stamp_ns": stamp, "jpeg": await asyncio.to_thread(jpeg, msg)}
    finally:
        node.destroy_subscription(subscription)
