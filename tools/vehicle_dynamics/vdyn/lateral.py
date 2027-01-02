"""Cornering: what was observed, and where the front tyres gave up.

The two are kept apart. A car that never cornered hard says nothing about its
limit, so an observed value is only a lower bound. A speed counts as having a
LIMIT when, in several separate events, more steering stopped making more yaw.
"""
import numpy as np

from . import signals as sg
from .longitudinal import event_bins, events_of, summarise


def _valid(run, cfg):
    with np.errstate(invalid='ignore'):
        return run.usable & (run.v > cfg['events']['v_min']) & np.isfinite(run.wz)


def yaw_gain(run, cfg, held):
    """Yaw rate over the bicycle model's, 1.0 = as at low acceleration.

    Normalising by the car's own low-acceleration value takes the servo
    calibration out of it.
    """
    lat = cfg['lateral']
    with np.errstate(invalid='ignore', divide='ignore'):
        ideal = run.v * np.tan(run.steer) / run.wheelbase
        gain = run.wz / ideal
        steering = _valid(run, cfg) & (np.abs(run.steer) > lat['min_steer'])
        gentle = steering & held & (np.abs(run.ay) > 0.3) & (np.abs(run.ay) < lat['min_ay'])
    if gentle.sum() < 25:
        return np.full(len(run.t), np.nan), float('nan')
    base = float(np.median(gain[gentle]))
    gain = np.where(steering, gain / base, np.nan)
    return gain, base


def steady(run, n):
    """Steering has been held for n samples: what follows is not just lag."""
    out = np.zeros(len(run.t), dtype=bool)
    same = np.abs(np.diff(np.nan_to_num(run.steer), prepend=np.nan)) < 0.03
    for a, b in sg.runs(same):
        out[a + n:b] = True
    return out


def analyse_lateral(runs, cfg):
    lat = cfg['lateral']
    observed = {'left': [], 'right': []}
    limits, used, check = [], [], []
    for run in runs:
        ok, ay = _valid(run, cfg), run.ay
        need = max(1, int(round(lat['sustain'] / run.dt)))
        sustained = dict(cfg, events=dict(cfg['events'], min_duration=lat['sustain']))
        for side, sign in (('left', 1), ('right', -1)):
            with np.errstate(invalid='ignore'):
                mask = ok & (sign * ay > 0.5)
            observed[side] += event_bins(
                run, events_of(run, mask, sustained, settle=False), sign * ay, cfg)

        held = steady(run, int(round(lat['hold'] / run.dt)))
        gain, base = yaw_gain(run, cfg, held)
        with np.errstate(invalid='ignore'):
            pushing = ok & held & (gain > 0) & \
                (gain < lat['understeer_ratio']) & (np.abs(ay) > lat['min_ay']) & \
                (np.abs(run.a) < lat['pure_ax'])
        found = events_of(run, pushing, sustained, settle=False)
        limits += event_bins(run, found, np.abs(ay), cfg)
        used += [(run, a, b) for a, b in found]

        seen = ok & np.isfinite(run.ay_body)
        if seen.sum() > 50:
            slope = float(np.polyfit(ay[seen], run.ay_body[seen], 1)[0])
            check.append(dict(
                run=run.name, slope=slope, yaw_gain=base,
                correlation=sg.correlation(ay[seen], run.ay_body[seen]),
                rms=float(np.sqrt(np.mean((ay[seen] - run.ay_body[seen]) ** 2)))))
    pooled = [float(np.median(np.abs(run.ay[a:b]))) for run, a, b in used]
    return dict(
        left=summarise(observed['left'], cfg),
        right=summarise(observed['right'], cfg),
        both=summarise(observed['left'] + observed['right'], cfg),
        limits=summarise(limits, cfg), used=used, imu_check=check,
        pooled=dict(events=len(pooled),
                    median=float(np.median(pooled)) if pooled else float('nan'),
                    low=float(np.min(pooled)) if pooled else float('nan'),
                    high=float(np.max(pooled)) if pooled else float('nan')))


def ggv_table(lateral, brake, cfg):
    """Rows of ggv.csv: speed, ax, ay, and where ay comes from.

    A limit below what the car reproducibly did at that speed is no limit, so
    there the observation stands and the row says so.

    ax is the BRAKING value. Both planners use this column as the tyre's braking
    capability - the raceline optimiser has no other limit on it - while
    accelerating is capped by ax_max_machines anyway.
    """
    limits = {r['v']: r for r in lateral['limits'] if r['confidence'] != 'low'}
    seen = {r['v']: r for r in lateral['both'] if r['confidence'] != 'low'}
    stops = {r['v']: r for r in brake['table'] if r['confidence'] != 'low'}
    rows = []
    for v in sorted(set(limits) | set(seen)):
        did = seen[v]['value'] if v in seen else float('nan')
        is_limit = v in limits and not limits[v]['value'] < 0.95 * did
        source = limits[v] if is_limit else seen.get(v, limits.get(v))
        rows.append(dict(
            v=v, ax=stops[v]['value'] if v in stops else float('nan'),
            ay=source['value'], ay_source='limit' if is_limit else 'observed',
            ay_observed=did, events=source['events'],
            confidence=source['confidence']))
    return rows
