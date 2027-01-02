"""Read the topics the analysis uses out of a rosbag2 bag (MCAP or SQLite3).

Everything becomes plain numpy arrays, so nothing after this file needs ROS.
Times are header stamps where a message has one, receive times otherwise.
A topic that is missing is left out and its analysis is skipped.
"""
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml


@dataclass
class Bag:
    name: str
    topics: dict = field(default_factory=dict)   # key -> {column: array}
    transforms: dict = field(default_factory=dict)  # child -> (parent, xyz, quat)
    missing: list = field(default_factory=list)
    warnings: list = field(default_factory=list)

    def has(self, *keys):
        return all(k in self.topics for k in keys)

    def __getitem__(self, key):
        return self.topics[key]


def _stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def _yaw(q):
    return np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def _core(m):
    s = m.state
    return dict(t=_stamp(m), erpm=s.speed, current=s.current_motor,
                current_in=s.current_input, voltage=s.voltage_input,
                duty=s.duty_cycle, fault=s.fault_code)


def _imu(m):
    a, g = m.linear_acceleration, m.angular_velocity
    return dict(t=_stamp(m), ax=a.x, ay=a.y, az=a.z, gx=g.x, gy=g.y, gz=g.z)


def _ackermann(m):
    return dict(t=_stamp(m), speed=m.drive.speed, steer=m.drive.steering_angle)


def _odom(m):
    p, v = m.pose.pose, m.twist.twist
    return dict(t=_stamp(m), x=p.position.x, y=p.position.y,
                yaw=_yaw(p.orientation), vx=v.linear.x, wz=v.angular.z)


def _frenet(m):
    return dict(t=_stamp(m), s=m.pose.pose.position.x, d=m.pose.pose.position.y)


def _float(m):
    return dict(value=m.data)


def _path(wpnts, t):
    return dict(t=t, path=np.array([(w.s_m, w.d_m) for w in wpnts]).reshape(-1, 2))


def _local_wpnts(m):
    return _path(m.wpnts, _stamp(m))


def _behavior(m):
    return _path(m.local_wpnts, _stamp(m))


def _scan(m):
    return dict(t=_stamp(m), ranges=np.asarray(m.ranges, dtype=np.float32),
                angle_min=m.angle_min, angle_inc=m.angle_increment,
                range_min=m.range_min, range_max=m.range_max)


def _map(m):
    i = m.info
    return dict(grid=np.asarray(m.data, dtype=np.int8).reshape(i.height, i.width),
                resolution=i.resolution,
                x0=i.origin.position.x, y0=i.origin.position.y)


# key -> (topic, type, extractor). The types are the ones the stack publishes.
SOURCES = {
    'core': ('/vesc/sensors/core', 'vesc_msgs/msg/VescStateStamped', _core),
    'vesc_odom': ('/vesc/odom', 'nav_msgs/msg/Odometry', _odom),
    'imu': ('/vesc/sensors/imu/raw', 'sensor_msgs/msg/Imu', _imu),
    'cmd': ('/vesc/ackermann_cmd',
            'ackermann_msgs/msg/AckermannDriveStamped', _ackermann),
    'cmd_raw': ('/vesc/high_level/ackermann_cmd',
                'ackermann_msgs/msg/AckermannDriveStamped', _ackermann),
    'erpm_cmd': ('/vesc/commands/motor/speed', 'std_msgs/msg/Float64', _float),
    'brake_cmd': ('/vesc/commands/motor/brake', 'std_msgs/msg/Float64', _float),
    'ekf': ('/car_state/odom', 'nav_msgs/msg/Odometry', _odom),
    'frenet': ('/car_state/odom_frenet', 'nav_msgs/msg/Odometry', _frenet),
    'pf': ('/pf/pose/odom', 'nav_msgs/msg/Odometry', _odom),
    'local_wpnts': ('/local_waypoints', 'f110_msgs/msg/WpntArray', _local_wpnts),
    # Carries the same local path; used when /local_waypoints was not recorded.
    'behavior': ('/behavior_strategy', 'f110_msgs/msg/BehaviorStrategy', _behavior),
    'scan': ('/scan', 'sensor_msgs/msg/LaserScan', _scan),
    'map': ('/map', 'nav_msgs/msg/OccupancyGrid', _map),
}
LIDAR_ONLY = ('scan', 'map', 'pf', 'frenet', 'local_wpnts', 'behavior')
TF_TOPICS = ('/tf_static', '/tf')


def storage_of(path):
    """(uri, storage id) of a bag folder or of a single .mcap / .db3 file."""
    path = Path(path).expanduser()
    if not path.exists():
        raise FileNotFoundError(f'no such bag: {path}')
    meta = path / 'metadata.yaml'
    if path.is_dir() and meta.exists():
        info = yaml.safe_load(meta.read_text())['rosbag2_bagfile_information']
        return str(path), info['storage_identifier']
    if path.is_dir():
        # A recording that was cut off has no metadata.yaml. Its data is fine.
        files = sorted([*path.glob('*.mcap'), *path.glob('*.db3')])
        if len(files) != 1:
            raise ValueError(
                f'{path} has no metadata.yaml and {len(files)} bag files; '
                f'run `ros2 bag reindex {path}` first')
        path = files[0]
    kind = {'.mcap': 'mcap', '.db3': 'sqlite3'}.get(path.suffix)
    if kind is None:
        raise ValueError(f'{path} is neither .mcap nor .db3')
    return str(path), kind


def read_bag(path, lidar=True):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    uri, kind = storage_of(path)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=uri, storage_id=kind),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    bag = Bag(name=Path(path).expanduser().resolve().name)

    wanted = {}
    for key, (topic, kind_, extract) in SOURCES.items():
        if not lidar and key in LIDAR_ONLY:
            continue
        if topic not in types:
            bag.missing.append(topic)
        elif types[topic] != kind_:
            bag.warnings.append(f'{topic} is {types[topic]}, expected {kind_}; skipped')
        else:
            wanted[topic] = (key, extract)
    tf = [t for t in TF_TOPICS if t in types]
    bag.missing += [t for t in TF_TOPICS if t not in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=[*wanted, *tf]))
    classes = {t: get_message(types[t]) for t in [*wanted, *tf]}

    rows = {key: [] for key, _ in wanted.values()}
    while reader.has_next():
        topic, raw, received = reader.read_next()
        msg = deserialize_message(raw, classes[topic])
        if topic in TF_TOPICS:
            for tr in msg.transforms:
                # /tf_static wins; a moving frame keeps its first transform.
                if topic == '/tf_static' or tr.child_frame_id not in bag.transforms:
                    p, q = tr.transform.translation, tr.transform.rotation
                    bag.transforms[tr.child_frame_id] = (
                        tr.header.frame_id, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
            continue
        key, extract = wanted[topic]
        row = extract(msg)
        row['rx'] = received * 1e-9
        row.setdefault('t', row['rx'])
        if key == 'imu' and not rows['imu']:
            bag.topics['imu_frame'] = msg.header.frame_id
        rows[key].append(row)

    for key, found in rows.items():
        if not found:
            bag.missing.append(SOURCES[key][0])
            continue
        if key == 'map':
            bag.topics['map'] = found[-1]
            continue
        order = np.argsort([r['t'] for r in found], kind='stable')
        found = [found[i] for i in order]
        columns = {}
        for name in found[0]:
            values = [r[name] for r in found]
            columns[name] = values if name == 'path' else np.array(values)
        bag.topics[key] = columns
    return bag
