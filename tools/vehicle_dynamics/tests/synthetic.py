"""A made-up car with known answers, as Bag objects or as a real bag on disk."""
import numpy as np

from vdyn.bag import Bag

G = 9.80665


def drive(accel=4.0, brake=3.0, laps=5, v_top=5.0, dt=0.01, rest=2.0,
          mounting_deg=-90.0, turn=0.0):
    """Straight launches and stops. `mounting_deg`: the yaw the IMU REALLY has."""
    v, cmd, now = [0.0] * int(rest / dt), [0.0] * int(rest / dt), 0.0
    for _ in range(laps):
        while now < v_top:
            now += accel * dt
            v.append(now), cmd.append(v_top + 2)
        while now > 0.0:
            now = max(now - brake * dt, 0.0)
            v.append(now), cmd.append(0.0)
        v += [0.0] * 50
        cmd += [0.0] * 50
    v, cmd = np.array(v), np.array(cmd)
    t = 100.0 + dt * np.arange(len(v))
    a = np.gradient(v, dt)
    wz = np.where(v > 0.5, turn, 0.0)
    return make_bag(t, v, a, wz, cmd, mounting_deg=mounting_deg)


def make_bag(t, v, a, wz, cmd, steer=None, mounting_deg=-90.0, gain=4425.0):
    rng = np.random.default_rng(0)
    yaw = np.radians(mounting_deg)
    forward = a - wz ** 2 * 0.202
    left = v * wz + np.gradient(wz, t) * 0.202
    # body vector seen from a sensor turned by yaw
    sx = np.cos(yaw) * forward + np.sin(yaw) * left
    sy = -np.sin(yaw) * forward + np.cos(yaw) * left
    noise = lambda s: rng.normal(0, s, len(t))
    zero = np.zeros(len(t))
    current = np.where(a > 0.1, 40.0, np.where(a < -0.1, -20.0, 0.0))
    topics = dict(
        core=dict(t=t, erpm=v * gain + noise(5), current=current,
                  current_in=np.abs(current) * 0.2, voltage=12.0 - 0.01 * np.abs(current)),
        cmd=dict(t=t, speed=cmd, steer=zero if steer is None else steer),
        imu=dict(t=t, ax=sx + noise(0.05), ay=sy + noise(0.05), az=G + noise(0.05),
                 gx=noise(0.002), gy=noise(0.002), gz=wz + noise(0.002)),
        imu_frame='imu')
    bag = Bag('synthetic', topics)
    half = np.radians(-90.0) / 2           # what the URDF says
    bag.transforms['imu'] = ('ego_racecar/base_link', (0.202, 0.0, 0.094),
                             (0.0, 0.0, np.sin(half), np.cos(half)))
    return bag


def write_rosbag(bag, folder, storage):
    """core, cmd and imu of a Bag as a real rosbag2 bag."""
    import rosbag2_py
    from ackermann_msgs.msg import AckermannDriveStamped
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Imu
    from vesc_msgs.msg import VescStateStamped

    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(folder), storage_id=storage),
                rosbag2_py.ConverterOptions('', ''))
    topics = {'core': ('/vesc/sensors/core', 'vesc_msgs/msg/VescStateStamped'),
              'cmd': ('/vesc/ackermann_cmd', 'ackermann_msgs/msg/AckermannDriveStamped'),
              'imu': ('/vesc/sensors/imu/raw', 'sensor_msgs/msg/Imu')}
    for i, (name, kind) in enumerate(topics.values()):
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=i, name=name, type=kind, serialization_format='cdr'))
    c, d, m = bag['core'], bag['cmd'], bag['imu']
    for k, t in enumerate(c['t']):
        ns = int(round(t * 1e9))
        core, cmd, imu = VescStateStamped(), AckermannDriveStamped(), Imu()
        for msg in (core, cmd, imu):
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10 ** 9)
        core.state.speed = float(c['erpm'][k])
        core.state.current_motor = float(c['current'][k])
        core.state.current_input = float(c['current_in'][k])
        core.state.voltage_input = float(c['voltage'][k])
        cmd.drive.speed, cmd.drive.steering_angle = (
            float(d['speed'][k]), float(d['steer'][k]))
        imu.header.frame_id = 'imu'
        for axis in 'xyz':
            setattr(imu.linear_acceleration, axis, float(m['a' + axis][k]))
            setattr(imu.angular_velocity, axis, float(m['g' + axis][k]))
        for key, msg in (('core', core), ('cmd', cmd), ('imu', imu)):
            writer.write(topics[key][0], serialize_message(msg), ns)
    del writer
