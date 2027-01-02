"""simple_mux with the limiter on: stops, mode changes and the joystick.

The node is built but never spun, and its publisher is replaced by a list, so
nothing is ever sent - not even on a machine with the car attached.
"""
import importlib.util
from pathlib import Path

import pytest
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from sensor_msgs.msg import Joy

SCRIPT = Path(__file__).parents[2] / 'stack_master/scripts/simple_mux_node.py'
B, LB, RB = 1, 4, 5


class Sent(list):
    def publish(self, msg):
        self.append(msg.drive.speed)


@pytest.fixture
def mux():
    spec = importlib.util.spec_from_file_location('simple_mux_node', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    rclpy.init()
    node = module.SimpleMuxNode()
    node.drive_pub = Sent()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def limit(node, **values):
    return node.set_parameters(
        [Parameter(f'limiter_{k}', value=v) for k, v in values.items()])


def press(node, button, stick=0.0):
    joy = Joy(axes=[0.0, stick, 0.0, 0.0], buttons=[0] * 8)
    node._handle_joy(joy)
    joy.buttons[button] = 1
    node._handle_joy(joy)


def feed(node, speed, measured=0.0):
    now = node.get_clock().now().to_msg()
    cmd, odom = AckermannDriveStamped(), Odometry()
    cmd.header.stamp = odom.header.stamp = now
    cmd.drive.speed = speed
    odom.twist.twist.linear.x = measured
    node._drive_cb(cmd)
    node._odom_cb(odom)


def test_off_by_default_the_command_is_untouched(mux):
    press(mux, RB)
    feed(mux, 6.0)
    mux._loop()
    assert mux.drive_pub == [6.0]


def test_on_it_ramps_the_autonomous_command(mux):
    limit(mux, enabled=True, max_accel=2.0)
    press(mux, RB)
    feed(mux, 6.0)
    for _ in range(3):
        mux._loop()
    assert all(speed < 1.0 for speed in mux.drive_pub)


def test_b_stops_at_once(mux):
    limit(mux, enabled=True, max_accel=2.0, max_decel=0.1)
    press(mux, RB)
    feed(mux, 6.0, measured=6.0)
    mux._loop()
    assert mux.drive_pub[-1] > 5.0
    press(mux, B)
    assert mux.drive_pub[-1] == 0.0
    mux._loop()
    assert mux.drive_pub[-1] == 0.0


def test_a_controller_stop_passes_at_once(mux):
    """The behaviour watchdog and the emergency gap both command 0."""
    limit(mux, enabled=True, max_accel=2.0, max_decel=0.1)
    press(mux, RB)
    feed(mux, 6.0, measured=6.0)
    mux._loop()
    feed(mux, 0.0, measured=6.0)
    mux._loop()
    assert mux.drive_pub[-1] == 0.0


def test_a_stale_command_stops_at_once(mux):
    limit(mux, enabled=True, max_accel=2.0, max_decel=0.1)
    press(mux, RB)
    feed(mux, 6.0, measured=6.0)
    mux._loop()
    mux.autodrive.header.stamp.sec -= 5
    mux._loop()
    assert mux.drive_pub[-1] == 0.0


def test_an_estop_wins_over_the_limiter(mux):
    limit(mux, enabled=True, max_accel=2.0, max_decel=0.1)
    press(mux, RB)
    feed(mux, 6.0, measured=6.0)
    mux._loop()

    class Stop:
        def should_stop(self, scan, odom, cmd):
            cmd.drive.speed = 0.0
            return cmd

    mux.use_estop, mux.estop = True, Stop()
    mux._loop()
    assert mux.drive_pub[-1] == 0.0
    assert mux.limiter._speed is None


def test_the_joystick_is_never_limited(mux):
    limit(mux, enabled=True, max_accel=0.1, max_jerk=0.1)
    press(mux, LB, stick=1.0)
    mux._loop()
    assert mux.drive_pub[-1] == pytest.approx(mux.max_speed)


def test_a_mode_change_forgets_the_ramp(mux):
    limit(mux, enabled=True, max_accel=2.0)
    press(mux, RB)
    feed(mux, 6.0, measured=6.0)
    mux._loop()
    press(mux, LB)
    assert mux.limiter._speed is None
    press(mux, RB)
    feed(mux, 6.0, measured=1.0)
    mux._loop()
    assert mux.drive_pub[-1] == pytest.approx(1.0)


def test_the_stamp_is_kept_so_before_and_after_can_be_matched(mux):
    limit(mux, enabled=True, max_accel=2.0)
    press(mux, RB)
    feed(mux, 6.0)
    sent = []
    mux.drive_pub.publish = sent.append
    mux._loop()
    assert sent[0].header.stamp == mux.autodrive.header.stamp
    assert mux.autodrive.drive.speed == 6.0


@pytest.mark.parametrize('bad', [-1.0, float('nan'), float('inf')])
def test_a_nonsense_limit_is_refused(mux, bad):
    result = limit(mux, max_accel=bad)[0]
    assert not result.successful
    assert mux.limiter.max_accel == 0.0
