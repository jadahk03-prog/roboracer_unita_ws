"""One bag turned into aligned signals on a common time grid."""
from dataclasses import dataclass, field

import numpy as np

from . import signals as sg


@dataclass
class Run:
    name: str
    dt: float
    t: np.ndarray
    v: np.ndarray            # wheel speed [m/s]
    a: np.ndarray            # its derivative [m/s2]
    v_cmd: np.ndarray
    steer: np.ndarray
    current: np.ndarray
    current_in: np.ndarray
    voltage: np.ndarray
    brake_cmd: np.ndarray    # [A], nan when the topic was not recorded
    wz: np.ndarray           # yaw rate, bias removed
    ax_body: np.ndarray      # accelerometer, car axes, gravity and pitch removed
    ay_body: np.ndarray
    nose_up: np.ndarray      # [rad] short-term pitch, positive = nose up
    nose_up_rate: np.ndarray
    roll_rate: np.ndarray    # positive = leaning right
    wheelbase: float
    gain: float
    notes: list = field(default_factory=list)
    mounting: dict = None
    bias: dict = None
    slip: np.ndarray = None
    impact: np.ndarray = None

    @property
    def ay(self):
        return self.v * self.wz

    @property
    def usable(self):
        return np.isfinite(self.v) & np.isfinite(self.a) & ~self.slip & ~self.impact


def _mount(bag, frames):
    """Rotation and position of the IMU in the base frame, and their source."""
    name = bag.topics.get('imu_frame')
    found = bag.transforms.get(name)
    if found and found[0] == frames['base']:
        return sg.rotation(found[2]), found[1], 'tf'
    spare = frames['fallback_imu']
    return sg.rpy_rotation(*spare[3:]), spare[:3], 'config.yaml'


def remove_yaw_leak(pitch_rate, yaw_rate, moving):
    """Take out the offset and the share of the yaw rate the pitch gyro picks up.

    One degree of tilt puts 2 % of the yaw rate on this axis. Integrated through
    a corner that is degrees of pitch that never happened.
    """
    ok = moving & np.isfinite(pitch_rate) & np.isfinite(yaw_rate)
    if ok.sum() < 50:
        return pitch_rate
    A = np.column_stack([yaw_rate[ok], np.ones(ok.sum())])
    share, offset = np.linalg.lstsq(A, pitch_rate[ok], rcond=None)[0]
    return pitch_rate - share * yaw_rate - offset


def build_run(bag, vehicle, cfg, spare_bias=None):
    """Returns a Run, or raises ValueError when the bag has no motor data."""
    if not bag.has('core'):
        raise ValueError(f'{bag.name}: no /vesc/sensors/core, nothing to analyse')
    s, e = cfg['signals'], cfg['events']
    core, dt = bag['core'], s['dt']
    t = np.arange(core['t'][0], core['t'][-1], dt)
    nan = np.full(len(t), np.nan)
    at = lambda src, name: sg.resample(src['t'], src[name], t, s['max_gap'])
    filt = lambda y, d=0: sg.smooth(y, dt, s['sg_window'], s['sg_order'], d)
    notes = list(bag.warnings)

    raw_v = sg.erpm_to_speed(at(core, 'erpm'), vehicle.gain, vehicle.offset)
    v, a = filt(raw_v), filt(raw_v, 1)
    v_cmd = steer = brake = nan
    if bag.has('cmd'):
        v_cmd = sg.hold(bag['cmd']['t'], bag['cmd']['speed'], t, 0.5)
        # The command can ask for more than the servo may turn; the wheels do not.
        steer = np.clip(sg.hold(bag['cmd']['t'], bag['cmd']['steer'], t, 0.5),
                        -vehicle.steer_max, vehicle.steer_max)
    if bag.has('brake_cmd'):
        # Published only while braking: an old value means the brake is off.
        brake = np.nan_to_num(
            sg.hold(bag['brake_cmd']['t'], bag['brake_cmd']['value'], t, 0.06))

    wz = ax = ay = nose = nose_rate = roll_rate = nan
    mounting = bias = None
    if bag.has('imu'):
        imu = bag['imu']
        R, arm, source = _mount(bag, cfg['frames'])
        if source != 'tf':
            notes.append('IMU 장착 자세를 TF에서 찾지 못해 config.yaml 값을 사용했습니다.')
        acc = np.column_stack([at(imu, k) for k in ('ax', 'ay', 'az')]) @ R.T
        gyro = np.column_stack([at(imu, k) for k in ('gx', 'gy', 'gz')]) @ R.T
        still = np.zeros(len(t), dtype=bool)
        quiet = (np.abs(raw_v) < s['rest_speed']) & (
            np.abs(gyro[:, 2]) < s['rest_yaw_rate'])
        for i, j in sg.runs(quiet):
            if (j - i) * dt >= s['rest_min_time']:
                still[i:j] = True

        smooth3 = lambda m: np.column_stack([filt(m[:, k]) for k in range(3)])
        mounting = sg.check_mounting(
            smooth3(acc), a, v * gyro[:, 2], v > e['v_min'],
            cfg['imu']['min_correlation'])
        mounting['urdf_yaw_deg'] = round(np.degrees(sg.yaw_of(R)), 1)
        mounting['used_extra'] = 0
        if mounting['conclusive'] and mounting['extra'] and \
                cfg['imu']['mounting'] == 'auto':
            mounting['used_extra'] = mounting['extra']
            Z = sg.rpy_rotation(0, 0, np.radians(mounting['extra']))
            acc, gyro = acc @ Z.T, gyro @ Z.T

        bias = sg.rest_bias(acc, gyro, still)
        if bias is not None:
            bias.update(seconds=float(still.sum() * dt), source=bag.name)
        else:
            bias = spare_bias
            notes.append('정지 구간이 없어 IMU 바이어스를 '
                         + (f'{spare_bias["source"]}에서 빌려 썼습니다.' if spare_bias
                            else '0으로 두었습니다.'))
        if bias is not None:
            acc = (acc @ bias['level'].T) * bias['scale']
            gyro = (gyro - bias['gyro']) @ bias['level'].T
        wz = filt(gyro[:, 2])
        moving = v > e['v_min']
        # +y is left, so a rotation about it is nose DOWN.
        up_rate = -remove_yaw_leak(gyro[:, 1], gyro[:, 2], moving)
        nose_rate = filt(up_rate)
        roll_rate = filt(remove_yaw_leak(gyro[:, 0], gyro[:, 2], moving))
        nose = sg.leaky_integral(up_rate, dt, s['pitch_tau'])
        # The IMU sits ahead of the rear axle, so turning alone accelerates it.
        ax = filt(acc[:, 0]) + wz ** 2 * arm[0]
        ay = filt(acc[:, 1]) - filt(gyro[:, 2], 1) * arm[0]
        # Nose up tilts the forward axis towards the sky and gravity leaks in.
        ax = ax - sg.G * np.sin(nose)
        # Vibration shifts the accelerometer by a constant once the car rolls
        # (about +0.7 m/s2 here). The wheels have no such offset.
        if moving.any():
            ax = ax - np.nanmedian((ax - a)[moving])
    elif bag.has('vesc_odom'):
        wz = filt(at(bag['vesc_odom'], 'wz'))
        notes.append('IMU가 없어 yaw rate를 /vesc/odom에서 가져왔습니다. '
                     '슬립과 피칭 분석은 생략합니다.')

    run = Run(bag.name, dt, t, v, a, v_cmd, steer, at(core, 'current'),
              at(core, 'current_in'), at(core, 'voltage'), brake, wz, ax, ay,
              nose, nose_rate, roll_rate, vehicle.wheelbase, vehicle.gain, notes,
              mounting, bias)
    around = int(round(e['exclude_around'] / dt))
    with np.errstate(invalid='ignore'):
        run.slip = sg.widen(np.abs(a - ax) > e['slip_accel'], around)
        run.impact = sg.widen(np.hypot(ax, ay) > e['impact_accel'], around)
    return run
