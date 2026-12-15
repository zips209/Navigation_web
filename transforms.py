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
