"""The pose on /pf/pose/odom carries the time of the scan it came from."""
from types import SimpleNamespace

from builtin_interfaces.msg import Time
import numpy as np
from particle_filter.particle_filter import ParticleFiler

NOW = Time(sec=200, nanosec=5)


def publish(stamp):
    """Run publish_tf on a bare instance and return the odometry it sent."""
    sent = []
    clock = SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: NOW))
    pf = SimpleNamespace(
        PUBLISH_TF=False, PUBLISH_ODOM=True, MAP_FRAME='map',
        BASE_FRAME='base', LASER_FRAME='laser', current_speed=1.0,
        particles=np.random.default_rng(0).normal(size=(50, 3)),
        weights=np.full(50, 1 / 50),
        odom_pub=SimpleNamespace(publish=sent.append),
        get_clock=lambda: clock, _ensure_bl2laser=lambda: False)
    ParticleFiler.publish_tf(pf, np.array([1.0, 2.0, 0.1]), stamp)
    return sent[0]


def test_the_scan_stamp_is_used():
    stamp = Time(sec=100, nanosec=7)
    assert publish(stamp).header.stamp == stamp


def test_without_a_stamp_it_is_now():
    assert publish(None).header.stamp == NOW
