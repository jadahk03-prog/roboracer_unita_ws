"""assume_static: a box never moves, whatever localisation jitter suggests."""

import pytest
import rclpy
from rclpy.parameter import Parameter
from f110_msgs.msg import Obstacle, ObstacleArray

from perception.tracking_node import TrackingNode


@pytest.fixture
def node():
    rclpy.init()
    n = TrackingNode()
    n.track_length = 20.0
    n.sent = []
    n.obstacle_pub = type("P", (), {"publish": lambda _, m: n.sent.append(m)})()
    yield n
    n.destroy_node()
    rclpy.shutdown()


def feed(node, positions):
    for i, s in enumerate(positions):
        m = ObstacleArray()
        m.header.stamp.sec, m.header.stamp.nanosec = 100 + i // 20, (i % 20) * 50_000_000
        if s is not None:
            m.obstacles = [Obstacle(s_center=s, s_start=s - .1, s_end=s + .1,
                                    d_left=.1, d_right=-.1, size=.2)]
        node._obstacles_cb(m)
    return [m.obstacles[0] for m in node.sent if m.obstacles]


DRIFT = [5.0, 5.1, 5.2, 5.3] + [None] * 5


def test_static_from_the_first_frame_and_does_not_coast(node):
    node.set_parameters([Parameter("assume_static", value=True)])
    out = feed(node, DRIFT)
    assert all(o.is_static and o.vs == 0.0 and o.vd == 0.0 for o in out)
    assert out[-1].s_center == pytest.approx(out[3].s_center)


def test_off_by_default_and_still_coasts(node):
    out = feed(node, DRIFT)
    assert not any(o.is_static for o in out)
    assert out[-1].s_center > out[3].s_center + 0.1


def approach(node, near_weighting):
    """The car closes in while the measured d converges from 0.10 to 0.40."""
    node.set_parameters([Parameter("assume_static", value=True),
                         Parameter("near_weighting", value=near_weighting)])
    for i in range(16):
        node.car_s = 1.0 + 0.2 * i                # box at s=5: 4 m down to 1 m
        d = 0.40 if i >= 12 else 0.10
        m = ObstacleArray()
        m.header.stamp.sec, m.header.stamp.nanosec = 100, i * 50_000_000
        m.obstacles = [Obstacle(s_center=5.0, s_start=4.9, s_end=5.1, d_center=d,
                                d_left=d + .1, d_right=d - .1, size=.2)]
        node._obstacles_cb(m)
    return node.sent[-1].obstacles[0]


def test_near_weighting_follows_the_close_measurements(node):
    out = approach(node, True)
    assert out.d_center > 0.30
    assert out.s_center == pytest.approx(5.0)


def test_the_median_is_still_the_default(node):
    assert node.get_parameter("near_weighting").value is False
    assert approach(node, False).d_center == pytest.approx(0.10)


def test_near_weighting_without_odometry_falls_back_to_the_median(node):
    node.set_parameters([Parameter("assume_static", value=True),
                         Parameter("near_weighting", value=True)])
    out = feed(node, [5.0, 5.1, 5.2])
    assert out[-1].s_center == pytest.approx(5.1)
