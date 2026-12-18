"""Stationary head sweep for localization and table search."""
import math
import time


class HeadScan:
    yaw_joint = 'head_z_joint'
    # Use the installed basic-actions head gains and the clutch yaw slew rate.
    yaw_speed = .5
    look_angle = math.radians(60)

    def __init__(self, node):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        self.node = node
        self.feedback = None
        self.qos = qos_profile_sensor_data
        self.subscription = node.create_subscription(
            JointState, '/hardware/joint_states', self._receive, self.qos)

    def _receive(self, msg):
        if self.yaw_joint in msg.name:
            index = msg.name.index(self.yaw_joint)
            if index < len(msg.position) and math.isfinite(msg.position[index]):
                self.feedback = (time.monotonic(), msg.position[index])

    def yaw(self):
        sample = self.feedback
        if sample is None or time.monotonic() - sample[0] > .3:
            raise ValueError('头部角度反馈中断，请检查头部关节。')
        return sample[1]

    def sweep(self, allowed, observe, *, finished=None):
        from communication.msg import ActuatorCmds
        topic = '/hardware/actuators_cmds_override'
        if self.node.count_publishers(topic):
            raise ValueError('其他控制器正在使用关节覆盖接口。')
        publisher = self.node.create_publisher(ActuatorCmds, topic, self.qos)
        msg = ActuatorCmds()
        msg.actuators_name = [self.yaw_joint]
        msg.kp, msg.kd = [16.747], [1.066]
        try:
            for angle in (self.look_angle, -self.look_angle):
                if not self._look(publisher, msg, angle, allowed, observe, finished):
                    break
        finally:
            try:
                if allowed() and self.node.count_publishers(topic) == 1:
                    self._look(publisher, msg, 0., allowed, observe)
            finally:
                # The controller blends this expiring named-joint command back
                # into its active gait. Never send an all-joint release.
                self.node.destroy_publisher(publisher)

    def _look(self, publisher, msg, target, allowed, observe, finished=None):
        start = self.yaw()
        begin = time.monotonic()
        travel = abs(target-start)/self.yaw_speed
        settled = None
        while True:
            now = time.monotonic()
            if not allowed() or self.node.count_publishers('/hardware/actuators_cmds_override') != 1:
                raise ValueError('控制状态已变化，已结束头部扫描。')
            if finished and finished():
                return False
            measured = self.yaw()
            amount = min(abs(target-start), (now-begin)*self.yaw_speed)
            msg.pos = [start + math.copysign(amount, target-start)]
            msg.header.stamp = self.node.get_clock().now().to_msg()
            publisher.publish(msg)
            if now-begin >= travel and abs(measured-target) <= .025:
                if settled is None:
                    settled = now
                    observe(target)
                # Reverse at the side angles. Only wait at center for the
                # stationary base pose used to plan the approach.
                if target != 0. or now-settled >= 1.25:
                    return True
            else:
                settled = None
            if now-begin > travel+4:
                raise ValueError('头部未到达扫描角度，请检查关节反馈。')
            time.sleep(.04)
