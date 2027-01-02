"""Smaller comparisons: command before/after the limiter, path error, body rates."""
import numpy as np

from .lidar import tracking_error


def body_rates(run):
    """[deg/s] rms and 99th percentile of each rate while driving, car axes."""
    moving = run.v > 0.5
    out = dict(run=run.name)
    for name, rate in (('roll', run.roll_rate), ('pitch', run.nose_up_rate),
                       ('yaw', run.wz)):
        x = np.degrees(np.abs(rate[moving & np.isfinite(rate)]))
        out[name] = dict(rms=float(np.sqrt(np.mean(x ** 2))),
                         p99=float(np.percentile(x, 99))) if len(x) else None
    return out


def commands(bag):
    """What the controller asked for against what left the mux.

    Both carry the controller's stamp, so they are paired by it. Messages the mux
    made itself (stops, joystick) have no partner and are only counted.
    """
    raw, out = bag['cmd_raw'], bag['cmd']
    _, i, j = np.intersect1d(np.round(raw['t'], 6), np.round(out['t'], 6),
                             return_indices=True)
    result = dict(run=bag.name, pairs=len(i), unpaired=len(out['t']) - len(j))
    if len(i) < 10:
        return result
    a, b, t = raw['speed'][i], out['speed'][j], raw['t'][i]
    dt = np.diff(t)
    ok = (dt > 1e-3) & (dt < 0.1)
    held = a - b
    result.update(
        held_back=float(np.mean(held > 0.01)), max_held_back=float(held.max()),
        raised=int(np.sum(held < -0.01)),
        max_rise_raw=float((np.diff(a)[ok] / dt[ok]).max()) if ok.any() else None,
        max_rise_out=float((np.diff(b)[ok] / dt[ok]).max()) if ok.any() else None)
    return result


def understeer_path_error(bags, runs, used):
    """[m] |lateral path error| inside the understeering stretches and outside."""
    by_name, out = {b.name: b for b in bags}, []
    for run in runs:
        _, error, source = tracking_error(by_name[run.name], run.t)
        if error is None:
            continue
        inside = np.zeros(len(run.t), dtype=bool)
        for other, a, b in used:
            if other is run:
                inside[a:b] = True
        moving = (run.v > 0.5) & np.isfinite(error)
        mean = lambda m: float(error[m].mean()) if m.sum() >= 5 else float('nan')
        out.append(dict(run=run.name, source=source, seconds=float(inside.sum() * run.dt),
                        understeer=mean(moving & inside), rest=mean(moving & ~inside)))
    return out
