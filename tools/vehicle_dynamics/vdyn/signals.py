"""Filtering, frames and the IMU. Numpy only."""
import numpy as np
from scipy.signal import savgol_filter

G = 9.80665


def erpm_to_speed(erpm, gain, offset):
    """[m/s], the inverse of ackermann_to_vesc's erpm = gain * v + offset."""
    return (np.asarray(erpm, dtype=float) - offset) / gain


def resample(t_src, y, t, max_gap):
    """Linear interpolation onto t, nan outside the data and across long gaps."""
    t_src, first = np.unique(t_src, return_index=True)
    y = np.asarray(y, dtype=float)[first]
    out = np.interp(t, t_src, y, left=np.nan, right=np.nan)
    after = np.clip(np.searchsorted(t_src, t, side='left'), 1, max(len(t_src) - 1, 1))
    if len(t_src) > 1:
        gap = t_src[after] - t_src[after - 1]
        on_sample = np.isclose(t, t_src[after]) | np.isclose(t, t_src[after - 1])
        out[(gap > max_gap) & ~on_sample] = np.nan
    return out


def hold(t_src, y, t, max_age):
    """The last value at each t (commands are held, not interpolated)."""
    i = np.searchsorted(t_src, t, side='right') - 1
    out = np.asarray(y, dtype=float)[np.clip(i, 0, None)]
    out[(i < 0) | (t - np.asarray(t_src)[np.clip(i, 0, None)] > max_age)] = np.nan
    return out


def runs(mask):
    """[(start, stop)] of the True stretches of a mask."""
    edges = np.flatnonzero(np.diff(np.r_[0, np.asarray(mask, dtype=np.int8), 0]))
    return list(zip(edges[::2], edges[1::2]))


def smooth(y, dt, window, order, deriv=0):
    """Savitzky-Golay, separately on each stretch without nan."""
    y = np.asarray(y, dtype=float)
    n = max(order + 2, int(round(window / dt)))
    n += 1 - n % 2
    out = np.full(len(y), np.nan)
    for a, b in runs(np.isfinite(y)):
        if b - a >= n:
            out[a:b] = savgol_filter(y[a:b], n, order, deriv=deriv, delta=dt)
    return out


def widen(mask, n):
    """True also within n samples of a True."""
    if n <= 0:
        return np.asarray(mask, dtype=bool)
    return np.convolve(mask, np.ones(2 * n + 1), mode='same') > 0


def rotation(quat):
    x, y, z, w = np.asarray(quat, dtype=float) / np.linalg.norm(quat)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rpy_rotation(roll, pitch, yaw):
    cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]])


def yaw_of(R):
    return float(np.arctan2(R[1, 0], R[0, 0]))


def correlation(a, b):
    ok = np.isfinite(a) & np.isfinite(b)
    if ok.sum() < 20 or np.std(a[ok]) < 1e-9 or np.std(b[ok]) < 1e-9:
        return float('nan')
    return float(np.corrcoef(a[ok], b[ok])[0, 1])


def rest_bias(acc, gyro, still):
    """Gyro offset, and the rotation and scale that make gravity +z at rest.

    acc, gyro: N x 3 in the car's axes. Returns None without enough rest.
    """
    acc, gyro = acc[still], gyro[still]
    ok = np.isfinite(acc).all(axis=1) & np.isfinite(gyro).all(axis=1)
    if not ok.any():
        return None
    gravity = acc[ok].mean(axis=0)
    size = np.linalg.norm(gravity)
    up, z = gravity / size, np.array([0.0, 0.0, 1.0])
    axis, c = np.cross(up, z), float(up @ z)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]],
                  [-axis[1], axis[0], 0]])
    level = np.eye(3) + K + K @ K / (1.0 + c)
    return dict(gyro=gyro[ok].mean(axis=0), level=level, scale=G / size,
                gravity=gravity, seconds=None)


def check_mounting(acc, accel, lateral, moving, min_correlation):
    """Which extra yaw on top of the URDF makes the IMU agree with the car?

    acc:      N x 3 accelerometer, already rotated by the URDF.
    accel:    wheel speed derivative. lateral: v * yaw rate (gyro z, which no
              mounting yaw can change).
    Tried in 90 degree steps: boards are mounted square.
    """
    table = {}
    for extra in (0, 90, 180, 270):
        r = np.radians(extra)
        fx = np.cos(r) * acc[:, 0] - np.sin(r) * acc[:, 1]
        fy = np.sin(r) * acc[:, 0] + np.cos(r) * acc[:, 1]
        table[extra] = (correlation(fx[moving], accel[moving]),
                        correlation(fy[moving], lateral[moving]))
    if np.nanstd(lateral[moving]) < 0.7:
        # Straight runs only: cornering says nothing, acceleration has to do.
        best = max(table, key=lambda k: np.nan_to_num(table[k][0], nan=-1))
        return dict(table=table, extra=best,
                    conclusive=bool(table[best][0] >= min_correlation))
    if not np.isfinite(list(table.values())).all():
        return dict(table=table, extra=0, conclusive=False)
    best = max(table, key=lambda k: sum(table[k]))
    return dict(table=table, extra=best,
                conclusive=min(table[best]) >= min_correlation)


def leaky_integral(rate, dt, tau):
    """Short-term angle: follows quick changes, forgets drift over tau."""
    keep, out, angle = np.exp(-dt / tau), np.zeros(len(rate)), 0.0
    for i, r in enumerate(np.nan_to_num(rate)):
        angle = angle * keep + r * dt
        out[i] = angle
    return out
