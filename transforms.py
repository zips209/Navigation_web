"""Read-only TF conversion for cloud frames; never publishes robot commands."""
import threading
import numpy as np


class FrameTransforms:
    def __init__(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from tf2_ros import Buffer,TransformListener
        self.context=Context();rclpy.init(context=self.context)
        self.node=Node('bxi_navigation_web_tf',context=self.context)
        self.buffer=Buffer(node=self.node);self.listener=TransformListener(self.buffer,self.node)
        self.executor=SingleThreadedExecutor(context=self.context);self.executor.add_node(self.node)
        threading.Thread(target=self.executor.spin,daemon=True).start()

    def imu_z(self, frame, stamp_ms):
        """Point-LIO's body_raw and base_link share the lidar IMU origin."""
        from rclpy.time import Time
        from tf2_ros import ExtrapolationException, TransformException

        stamp = Time(nanoseconds=int(stamp_ms * 1_000_000)) if stamp_ms is not None else Time()
        try:
            try:
                pose = self.buffer.lookup_transform(frame, 'base_link', stamp)
            except ExtrapolationException:
                # The gateway can timestamp a pose ahead of the newest lidar frame.
                pose = self.buffer.lookup_transform(frame, 'base_link', Time())
        except TransformException:
            return None
        return pose.transform.translation.z

    def subscribe_registered(self, receive):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import PointCloud2
        from sensor_msgs_py.point_cloud2 import read_points_numpy

        def on_cloud(msg):
            stamp = msg.header.stamp.sec * 1000 + msg.header.stamp.nanosec // 1000000
            xyz = read_points_numpy(msg, field_names=['x', 'y', 'z'])
            xyz = xyz[np.isfinite(xyz).all(axis=1)]
            if msg.header.frame_id != 'map':
                xyz = self.transform(xyz, msg.header.frame_id, 'map', stamp_ms=stamp)
            if xyz is not None and len(xyz):
                receive(stamp, xyz)

        return self.node.create_subscription(
            PointCloud2, '/cloud_registered', on_cloud, qos_profile_sensor_data)

    def transform(self,points,source,target,stamp_ms=None):
        from rclpy.time import Time
        from tf2_ros import TransformException
        stamp=Time(nanoseconds=int(stamp_ms*1000000)) if stamp_ms is not None else Time()
        try:t=self.buffer.lookup_transform(target,source,stamp).transform
        except TransformException:return None
        q=t.rotation;x,y,z,w=q.x,q.y,q.z,q.w
        rotation=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
            [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
            [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
        return points@rotation.T+np.array([t.translation.x,t.translation.y,t.translation.z])
