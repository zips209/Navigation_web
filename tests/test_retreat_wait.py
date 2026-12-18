import asyncio
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped
from nav2_msgs.msg import Costmap
from rclpy.time import Time

from backend.demo import retreat


@pytest.mark.parametrize("cost", [253, 255])
@pytest.mark.parametrize("clears", [True, False])
def test_retreat_waits_at_zero_until_map_clears_or_timeout(monkeypatch, cost, clears):
    node = Mock()
    clock = SimpleNamespace(now=1.)
    monkeypatch.setattr(retreat, "time", SimpleNamespace(monotonic=lambda: clock.now))

    async def sleep(seconds):
        clock.now += seconds

    monkeypatch.setattr(retreat.asyncio, "sleep", sleep)
    footprint = PolygonStamped()
    footprint.header.frame_id = "base_link"
    footprint.polygon.points = [Point32(x=x, y=y) for x, y in
                                [(-.1, -.1), (.1, -.1), (.1, .1), (-.1, .1)]]
    node.create_subscription.side_effect = lambda _, topic, cb, qos: cb(footprint)
    publisher = node.create_publisher.return_value
    publisher.get_subscription_count.return_value = 1
    buffer = Mock()

    def transform(*args):
        pose = TransformStamped()
        pose.header.stamp = Time(seconds=clock.now).to_msg()
        pose.transform.rotation.w = 1.
        return pose

    buffer.lookup_transform.side_effect = transform
    monkeypatch.setattr("tf2_ros.Buffer", lambda: buffer)
    monkeypatch.setattr("tf2_ros.TransformListener", Mock())
    node.get_clock().now.side_effect = lambda: Time(seconds=clock.now)

    def read_grid(_):
        grid = Costmap()
        grid.header.frame_id = "odom"
        grid.metadata.size_x = grid.metadata.size_y = 40
        grid.metadata.resolution = .05
        grid.metadata.origin.position.x = grid.metadata.origin.position.y = -1.
        grid.data = [0] * 1600
        if not clears or clock.now < 1.12:
            grid.data[20 * 40 + 14] = cost
        return Mock(done=lambda: True, result=lambda: SimpleNamespace(map=grid))

    node.create_client.return_value.call_async.side_effect = read_grid
    obstacles = Mock(zone=[[.2, -.2], [.7, -.2], [.7, .2], [.2, .2]])
    obstacles.snapshot.side_effect = lambda: {"scan": {"hits": [1] if clock.now < 1.18 else []}}
    table = np.array([[1., -.3], [1.4, -.3], [1.4, .3], [1., .3]])
    task = retreat.reverse_until_clear(node, lambda: None, table, obstacles, .17 if not clears else 1., Mock())
    if clears:
        asyncio.run(task)
    else:
        with pytest.raises(TimeoutError, match="等待障碍消失超时"):
            asyncio.run(task)
    speeds = [call.args[0].linear.x for call in publisher.publish.call_args_list]
    assert speeds[:2] == [0., 0.]
    assert any(v < 0 for v in speeds) == clears
    assert speeds[-1] == 0.
