"""ROS ownership status and acknowledged, revision-checked navigation release."""
import json
import threading


class ControlOwnership:
    def __init__(self, receive, receive_gait=None):
        import rclpy
        from rclpy.context import Context
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from std_msgs.msg import String
        from rcl_interfaces.srv import SetParametersAtomically
        self.receive = receive
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = Node('bxi_navigation_web_ownership', context=self.context)
        self.subscription = self.node.create_subscription(
            String, '/bxi/control/ownership', self._receive,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if receive_gait is not None:
            self.gait_subscription = self.node.create_subscription(
                String, '/hardware/state_machine_info',
                lambda msg: receive_gait(json.loads(msg.data)), QoSProfile(depth=1))
        self.client = self.node.create_client(
            SetParametersAtomically, '/bxi_example_py_elf3_demo/set_parameters_atomically')
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def _receive(self, message):
        self.receive(json.loads(message.data))

    def release(self, token):
        from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
        from rcl_interfaces.srv import SetParametersAtomically
        if not self.client.wait_for_service(timeout_sec=3):
            raise ValueError('主控接管接口未连接，尚未恢复导航。')
        request = SetParametersAtomically.Request(parameters=[Parameter(
            name='navigation_release_token',
            value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=token))])
        future = self.client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(3):
            raise ValueError('未收到主控恢复确认，请检查接管状态。')
        result = future.result().result
        if not result.successful:
            raise ValueError(result.reason)
        # Apply the acknowledged revision before processing a queued pause.
        # rclpy clears the callback's reason on a successful parameter update.
        # A successful CAS consumes exactly this token and increments it once.
        session, revision = token.rsplit(':', 1)
        revision = int(revision) + 1
        self.receive(dict(session=session, revision=revision,
                          token=f'{session}:{revision}', manual=False,
                          stick_active=False))

    def close(self):
        self.executor.shutdown()
        self.thread.join()
        self.node.destroy_node()
        self.context.shutdown()
