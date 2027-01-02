"""What the car accelerates and brakes at, per speed.

One EVENT is one uninterrupted stretch of the car being asked for more than it
is doing. Statistics are over events, not samples: 50 samples of one launch are
one measurement, not fifty.
"""
import numpy as np

from . import signals as sg

LEVELS = ('unmeasured', 'low', 'medium', 'high')


def drag_accel(v, vehicle):
    """[m/s2] what the planner's drag model takes off at speed v."""
    return vehicle.drag / vehicle.mass * np.asarray(v, dtype=float) ** 2


def demand_masks(run, cfg):
    """(accelerating, braking, coasting): boolean masks on the run's grid."""
    e = cfg['events']
    with np.errstate(invalid='ignore'):
        straight = np.abs(np.nan_to_num(run.ay)) < e['straight_ay']
        ready = run.usable & (run.v > e['v_min']) & straight
        error = run.v_cmd - run.v
        drive = ready & (error > e['accel_speed_error'])
        slower = ready & (error < -e['brake_speed_error']) & (run.a < 0)
        if np.isfinite(run.brake_cmd).any():
            active = run.brake_cmd > 0
        else:
            active = run.current < -e['brake_current']
    return drive, slower & active, slower & ~active


def events_of(run, mask, cfg, settle=True):
    """[(start, stop)]. settle: drop the build-up of force at the start.

    The end is kept although smoothing already mixes in what the car did next:
    that only ever reads low, and short events are too few to shorten.
    """
    e = cfg['events']
    need = max(1, int(round(e['min_duration'] / run.dt)))
    skip = int(round(e['settle'] / run.dt)) if settle else 0
    return [(a + skip, b) for a, b in sg.runs(mask)
            if b - a >= need and b - a - skip >= 3]


def event_bins(run, events, value, cfg):
    """[(bin index, median of value in that bin, samples)] for every event."""
    width, out = cfg['events']['bin_width'], []
    for number, (a, b) in enumerate(events):
        index = np.round(run.v[a:b] / width).astype(int)
        for i in np.unique(index):
            inside = value[a:b][index == i]
            out.append((i, float(np.median(inside)), len(inside),
                        (run.name, number)))
    return out


def reproduced(values, cfg):
    """The largest value that several independent events reached.

    Not the maximum: one lucky or wrong event must not set a limit. With n
    events it is the k-th largest, k = max(min_events, a share of n).
    """
    s = cfg['statistics']
    ordered = np.sort(np.asarray(values, dtype=float))[::-1]
    k = max(s['min_events'], int(np.ceil(s['reproduced_share'] * len(ordered))))
    return float(ordered[min(k, len(ordered)) - 1])


def summarise(rows, cfg):
    """Per-speed statistics. rows: output of event_bins over all runs."""
    s, width, table = cfg['statistics'], cfg['events']['bin_width'], []
    for i in sorted({r[0] for r in rows}):
        mine = [r for r in rows if r[0] == i]
        x = np.array([r[1] for r in mine])
        n = len(x)
        half = 1.96 * x.std(ddof=1) / np.sqrt(n) if n > 1 else float('nan')
        level = 'low'
        if n >= s['min_events']:
            level = 'medium'
            if n >= s['high_events'] and half <= s['high_spread'] * abs(x.mean()):
                level = 'high'
        table.append(dict(
            v=round(i * width, 4), events=n, samples=sum(r[2] for r in mine),
            value=reproduced(x, cfg), median=float(np.median(x)),
            max=float(x.max()), std=float(x.std(ddof=1)) if n > 1 else float('nan'),
            ci95=float(half), confidence=level))
    return table


def analyse_accel(runs, vehicle, cfg):
    """ax_max_machines: measured acceleration with the drag put back.

    The planner takes min(tyre, machine) and THEN subtracts drag, so the table
    has to hold the value before drag. See csvio.check_drag_convention.
    """
    rows, events, used = [], 0, []
    for run in runs:
        found = events_of(run, demand_masks(run, cfg)[0], cfg)
        events += len(found)
        rows += event_bins(run, found, run.a + drag_accel(run.v, vehicle), cfg)
        used += [(run, a, b) for a, b in found]
    return dict(table=summarise(rows, cfg), events=events, used=used,
                ceiling=find_ceiling(used, runs))


def analyse_brake(runs, vehicle, cfg):
    """b_ax_max_machines: deceleration as a positive number, drag taken off.

    Opposite sign to the accelerating case: drag helps braking and the planner
    adds it back on.
    """
    rows, used, coast = [], [], []
    for run in runs:
        _, braking, coasting = demand_masks(run, cfg)
        found = events_of(run, braking, cfg)
        rows += event_bins(run, found, -run.a - drag_accel(run.v, vehicle), cfg)
        used += [(run, a, b) for a, b in found]
        coast += event_bins(run, events_of(run, coasting, cfg), -run.a, cfg)
    return dict(table=summarise(rows, cfg), events=len(used), used=used,
                coasting=summarise(coast, cfg), stops=stopping(runs, cfg))


def find_ceiling(used, runs):
    """Is the acceleration cut off at a fixed ERPM rate instead of by torque?

    A motor at its limit accelerates less as it speeds up. An ERPM ramp in the
    VESC gives the same rate at every speed, well below the current limit.
    """
    if not used:
        return None
    rate = np.concatenate([(run.a * run.gain)[a:b] for run, a, b in used])
    speed = np.concatenate([run.v[a:b] for run, a, b in used])
    amps = np.concatenate([run.current[a:b] for run, a, b in used])
    fast = speed > 1.5
    if fast.sum() < 50:
        return None
    peak = max(float(np.nanmax(run.current)) for run in runs)
    full = fast & (amps > 0.9 * peak)
    flat_out = [1 for run, a, b in used
                if np.sum((run.current[a:b] > 0.9 * peak) & (run.v[a:b] > 1.5)) >= 5]
    edges = np.quantile(speed[fast], [0, 1 / 3, 2 / 3, 1])
    tops = [float(np.percentile(rate[fast & (speed >= a) & (speed <= b)], 75))
            for a, b in zip(edges, edges[1:])]
    spread, usual = float(np.ptp(tops) / np.mean(tops)), float(np.median(amps[fast]))
    return dict(erpm_per_s=float(np.mean(tops)), by_speed=tops, spread=spread,
                current=usual, peak_current=peak,
                suspected=bool(spread < 0.12 and usual < 0.7 * peak),
                # What the motor did when it did get its full current.
                full_current_accel=float(np.median(rate[full]) / used[0][0].gain)
                if full.any() else None, full_current_events=len(flat_out))


def stopping(runs, cfg):
    """Dead time, distance and mean deceleration of each commanded slow-down.

    Starts when the command falls 0.15 m/s below the car, which is where the
    bridge engages the brake (brake_engage_speed_error).
    """
    out = []
    for run in runs:
        with np.errstate(invalid='ignore'):
            asked = (run.v - run.v_cmd > 0.15) & (run.v > 0.2)
        for a, b in sg.runs(asked):
            if (b - a) * run.dt < 0.2 or run.v[a] < 1.0 or run.impact[a:b].any() \
                    or np.max(run.v[a:b] - run.v_cmd[a:b]) < 0.5:
                continue
            slower = np.flatnonzero(run.v[a:b] < run.v[a] - 0.1)
            if not len(slower):
                continue
            seconds = (b - a) * run.dt
            decel = float((run.v[a] - run.v[b - 1]) / seconds)
            # The first 0.1 m/s takes 0.1/decel by itself; the rest is waiting.
            out.append(dict(
                run=run.name, t=float(run.t[a] - run.t[0]),
                v_from=float(run.v[a]), v_to=float(run.v[b - 1]),
                delay=max(0.0, float(slower[0] * run.dt - 0.1 / max(decel, 0.1))),
                distance=float(np.sum(run.v[a:b]) * run.dt), decel=decel,
                # Locked wheels: the car was faster and went further than this.
                slipped=bool(run.slip[a:b].mean() > 0.3)))
    return out


def battery(runs):
    """Pack voltage at no load and its sag per input amp, by least squares."""
    amps = np.concatenate([r.current_in for r in runs])
    volts = np.concatenate([r.voltage for r in runs])
    ok = np.isfinite(amps) & np.isfinite(volts)
    if ok.sum() < 100 or np.std(amps[ok]) < 0.5:
        return None
    slope, rest = np.polyfit(amps[ok], volts[ok], 1)
    return dict(rest_voltage=float(rest), resistance=float(-slope),
                min_voltage=float(volts[ok].min()), max_input=float(amps[ok].max()))


def stalls(runs):
    """Motor pushed hard while the car goes nowhere: [(run, t, s, A)].

    Blocked wheels do not read 0: without a sensor the VESC then turns the field
    blindly and reports that speed, about 800 ERPM or 0.2 m/s on this car.
    """
    out = []
    for run in runs:
        with np.errstate(invalid='ignore'):
            stuck = (run.v < 0.5) & (run.v_cmd > run.v + 0.3) & (run.current > 40)
        out += [dict(run=run.name, t=float(run.t[a] - run.t[0]),
                     seconds=float((b - a) * run.dt),
                     current=float(np.nanmean(run.current[a:b])))
                for a, b in sg.runs(stuck) if (b - a) * run.dt >= 1.0]
    return out
