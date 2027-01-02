"""Does the lidar lose the walls when the car accelerates?

A beam that passes over a wall does not return inf on this car: indoors it hits
whatever stands behind. So every beam is compared with the range the MAP gives
for it from the localised pose:

  open   the map has no wall there. Says nothing, left out.
  wall   the measured range is that wall.
  lost   further than the wall, or nothing: the beam went past it.
  short  nearer than the wall: an obstacle, or the floor.

Two controls separate pitch from everything else. The side beams barely move
when the car pitches, so if they get lost too it is the pose or the map. And the
loss at the same place on the track while NOT accelerating is subtracted, which
takes out doorways, gaps and bad spots in the map.
"""
import numpy as np
from scipy.ndimage import distance_transform_edt

from . import signals as sg

OPEN, WALL, LOST, SHORT = range(4)


def expected_ranges(grid_msg, x, y, angle, max_range):
    """Distance to the first occupied cell, nan when there is none in range.

    x, y, angle: flat arrays, one ray each. Steps by the distance to the nearest
    wall, so a ray costs tens of steps rather than hundreds.
    """
    grid, res = grid_msg['grid'], float(grid_msg['resolution'])
    wall = grid >= 65
    free_space = distance_transform_edt(~wall) * res
    height, width = grid.shape
    out = np.full(len(x), np.nan)
    live = np.flatnonzero(np.isfinite(x) & np.isfinite(y) & np.isfinite(angle))
    gone = np.zeros(len(x))
    cos, sin = np.cos(angle), np.sin(angle)
    for _ in range(400):
        if not len(live):
            break
        col = ((x[live] + gone[live] * cos[live] - grid_msg['x0']) / res).astype(int)
        row = ((y[live] + gone[live] * sin[live] - grid_msg['y0']) / res).astype(int)
        inside = (col >= 0) & (col < width) & (row >= 0) & (row < height) & \
            (gone[live] <= max_range)
        live, col, row = live[inside], col[inside], row[inside]
        hit = wall[row, col]
        out[live[hit]] = gone[live[hit]]
        live, room = live[~hit], free_space[row[~hit], col[~hit]]
        gone[live] += np.maximum(room - res, 0.5 * res)
    return out


def critical_pitch(distance, lidar_height, wall_height):
    """[rad] nose-up pitch at which a level beam clears a wall that far away."""
    return np.arctan2(wall_height - lidar_height, distance)


def pose_at_scans(bag, scan_t):
    """(pose N x 3 at each scan, scan index of every pf pose).

    Since the stamp fix /pf/pose/odom carries the stamp of its scan. Older bags
    have the publish time there; then the pose belongs to the last scan that had
    arrived before it.
    """
    pf, scan = bag['pf'], bag['scan']
    near = np.clip(np.searchsorted(scan_t, pf['t'] - 1e-6), 0, len(scan_t) - 1)
    if np.mean(np.abs(scan_t[near] - pf['t']) < 1e-5) > 0.9:
        index = near
    else:
        index = np.searchsorted(scan['rx'], pf['rx'], side='right') - 1
    pose = np.full((len(scan_t), 3), np.nan)
    ok = index >= 0
    pose[index[ok]] = np.column_stack([pf['x'], pf['y'], pf['yaw']])[ok]
    return pose, index


def localisation_jump(pose, scan_t, run):
    """[m] how far each pose is from where the wheels and gyro put it."""
    v = np.interp(scan_t, run.t, np.nan_to_num(run.v))
    w = np.interp(scan_t, run.t, np.nan_to_num(run.wz))
    dt = np.diff(scan_t, prepend=np.nan)
    last = np.vstack([np.full((1, 3), np.nan), pose[:-1]])
    middle = last[:, 2] + 0.5 * w * dt
    x = last[:, 0] + v * dt * np.cos(middle)
    y = last[:, 1] + v * dt * np.sin(middle)
    jump = np.hypot(pose[:, 0] - x, pose[:, 1] - y)
    jump[~(dt < 0.1)] = np.nan
    return jump


def tracking_error(bag, scan_t):
    """(s, |d - d of the local path|, source) at each scan."""
    if not bag.has('frenet'):
        return None, None, None
    f = bag['frenet']
    s = f['s'][np.clip(np.searchsorted(f['t'], scan_t), 0, len(f['t']) - 1)]
    d = np.interp(scan_t, f['t'], f['d'])
    for key in ('local_wpnts', 'behavior'):
        if bag.has(key):
            path = bag[key]
            index = np.searchsorted(path['t'], scan_t, side='right') - 1
            ref = np.full(len(scan_t), np.nan)
            for k, i in enumerate(index):
                if i >= 0 and len(path['path'][i]):
                    p = path['path'][i]
                    ref[k] = p[np.argmin(np.abs(p[:, 0] - s[k])), 1]
            return s, np.abs(d - ref), key
    return s, np.abs(d), 'raceline'


def onset(accel, loss, cfg, margin, bins_up_to=None):
    """Lowest acceleration from which `loss` stays above its baseline.

    Returns the acceleration range that was actually tested as well: "nothing
    found up to 1.8 m/s2" is a different answer from "no problem".
    """
    c = cfg['lidar']
    ok = np.isfinite(accel) & np.isfinite(loss)
    accel, loss = accel[ok], loss[ok]
    calm = np.abs(accel) < c['baseline_accel']
    if calm.sum() < 50:
        return dict(found=None, reason='기준 구간(비가속) 표본 부족', bins=[])
    base, width, bins = float(loss[calm].mean()), c['accel_bin'], []
    top = np.floor(accel.max() / width) * width if len(accel) else 0.0
    for lo in np.arange(c['baseline_accel'], top + width / 2, width):
        x = loss[(accel >= lo) & (accel < lo + width)]
        if len(x) < 30:
            continue
        # Neighbouring scans are alike: count about ten scans as one sample.
        error = x.std() / np.sqrt(max(len(x) / 10.0, 1.0))
        bins.append(dict(lo=float(lo), hi=float(lo + width), n=len(x),
                         rise=float(x.mean() - base), error=float(error),
                         bad=bool(x.mean() - base > margin
                                  and x.mean() - 1.96 * error > base)))
    result = dict(baseline=base, bins=bins, found=None, reason=None,
                  tested_to=bins[-1]['hi'] if bins else None)
    if not bins:
        result['reason'] = '가속 표본 부족'
        return result
    first = len(bins)
    while first > 0 and bins[first - 1]['bad']:
        first -= 1
    if first == len(bins):
        result['reason'] = f"{bins[-1]['hi']:.1f} m/s²까지 뚜렷한 증가가 없음"
    else:
        result['found'] = (bins[first]['lo'], bins[first]['hi'])
    return result


def analyse_lidar(bag, run, cfg):
    """Everything about one bag, or (None, reason)."""
    need = [k for k in ('scan', 'map', 'pf') if not bag.has(k)]
    if need:
        return None, '필요한 토픽이 없습니다: ' + ', '.join(need)
    c, scan = cfg['lidar'], bag['scan']
    t, step = scan['t'], c['beam_step']
    ranges = scan['ranges'][:, ::step].astype(float)
    beam = scan['angle_min'][0] + scan['angle_inc'][0] * step * np.arange(ranges.shape[1])
    degrees = np.abs(np.degrees(beam))

    frame = bag.transforms.get(cfg['frames']['laser'])
    if frame and frame[0] == cfg['frames']['base']:
        (lx, ly, height), turn = frame[1], sg.yaw_of(sg.rotation(frame[2]))
    else:
        lx, ly, height, _, _, turn = cfg['frames']['fallback_laser']
    pose, _ = pose_at_scans(bag, t)
    cos, sin = np.cos(pose[:, 2]), np.sin(pose[:, 2])
    x = pose[:, 0] + cos * lx - sin * ly
    y = pose[:, 1] + sin * lx + cos * ly
    heading = (pose[:, 2] + turn)[:, None] + beam[None, :]
    shape = heading.shape
    expected = expected_ranges(
        bag['map'], np.repeat(x, shape[1]), np.repeat(y, shape[1]),
        heading.ravel(), c['max_expected']).reshape(shape)

    usable = np.isfinite(ranges) & (ranges > scan['range_min'][0]) & \
        (ranges < scan['range_max'][0])
    slack = c['tolerance'][0] + c['tolerance'][1] * expected
    kind = np.full(shape, WALL)
    with np.errstate(invalid='ignore'):
        kind[ranges < expected - slack] = SHORT
        kind[(ranges > expected + slack) | ~usable] = LOST
    kind[~np.isfinite(expected)] = OPEN

    def sector(mask):
        part = kind[:, mask]
        known = ((part == WALL) | (part == LOST)).sum(axis=1)
        lost = (part == LOST).sum(axis=1)
        return dict(valid=usable[:, mask].mean(axis=1),
                    lost=np.where(known >= 5, lost / np.maximum(known, 1), np.nan),
                    short=(part == SHORT).mean(axis=1),
                    open=(part == OPEN).mean(axis=1))

    sectors = {f'front{w}': sector(degrees <= w) for w in c['front_sectors']}
    lo, hi = c['side_sector']
    sectors['side'] = sector((degrees >= lo) & (degrees <= hi))

    on_scan = lambda y_: sg.resample(run.t, y_, t, cfg['signals']['max_gap'])
    accel, pitch, speed = on_scan(run.a), on_scan(run.nose_up), on_scan(run.v)
    bad = np.interp(t, run.t, (~run.usable).astype(float)) > 0
    accel = np.where(bad | ~(speed > cfg['events']['v_min']), np.nan, accel)

    # Pitch leaves the sides alone. Losing those as well means the pose is off,
    # and then no beam says anything about pitch.
    with np.errstate(invalid='ignore'):
        lost_pose = ~(sectors['side']['lost'] <= c['max_side_loss'])
    accel = np.where(lost_pose, np.nan, accel)

    s, error, error_source = tracking_error(bag, t)
    for name, data in sectors.items():
        data['excess'] = remove_structure(data['lost'], s, accel, c)
    jump = localisation_jump(pose, t, run)

    # Are the beams that were lost the ones this much pitch lifts over the wall?
    # Pitch is taken as proportional to acceleration: the gyro integral leaks
    # and reads low in a long acceleration.
    front = degrees <= max(c['front_sectors'])
    tilt = pitch_per_accel([run])
    tilt = tilt['slope'] if tilt else 0.0
    with np.errstate(invalid='ignore'):
        over = (tilt * accel)[:, None] * np.cos(beam[front])[None, :] > \
            critical_pitch(expected[:, front], height, c['wall_height'])
    known = (kind[:, front] == WALL) | (kind[:, front] == LOST)
    known &= np.isfinite(accel)[:, None]
    lost = kind[:, front] == LOST
    geometry = dict(
        predicted=int((over & known).sum()), clear=int((~over & known).sum()),
        lost_when_predicted=float(lost[over & known].mean())
        if (over & known).any() else float('nan'),
        lost_when_clear=float(lost[~over & known].mean())
        if (~over & known).any() else float('nan'))

    def correlate(name):
        loss = sectors[name]['excess']
        out = dict(accel=sg.correlation(accel, loss), pitch=sg.correlation(pitch, loss),
                   short=sg.correlation(accel, sectors[name]['short']),
                   jump=sg.correlation(loss, jump))
        if error is not None:
            out['tracking'] = sg.correlation(loss, error)
        return out

    narrow = f"front{c['front_sectors'][0]}"
    return dict(
        t=t, accel=accel, pitch=pitch, speed=speed, jump=jump, error=error,
        error_source=error_source, sectors=sectors, geometry=geometry,
        lidar_height=float(height), lost_pose=float(lost_pose.mean()),
        correlations={name: correlate(name) for name in sectors},
        distance=loss_by_distance(expected, kind, degrees <= c['front_sectors'][0],
                                  accel, cfg),
        accel_jump=sg.correlation(accel, jump),
        onset_detection=onset(accel, sectors[narrow]['excess'], cfg, c['onset_margin']),
        onset_side=onset(accel, sectors['side']['excess'], cfg, c['onset_margin']),
        onset_localisation=onset(accel, jump, cfg, c['jump_margin'])), None


def remove_structure(lost, s, accel, c):
    """Loss minus the usual loss at the same place while not accelerating."""
    calm = np.abs(accel) < c['baseline_accel']
    if s is None:
        usual = np.nanmean(lost[calm]) if calm.any() else np.nan
        return lost - usual
    place = np.floor(s / c['map_bin']).astype(int)
    out = np.full(len(lost), np.nan)
    for k in np.unique(place):
        here = place == k
        quiet = lost[here & calm]
        quiet = quiet[np.isfinite(quiet)]
        if len(quiet) >= 5:
            out[here] = lost[here] - quiet.mean()
    return out


def pitch_per_accel(runs, span=0.4):
    """Nose-up pitch per acceleration, from quick changes of both.

    Compares how far the pitch and the acceleration moved within `span` seconds,
    so neither gyro drift nor the leak of the integral gets a say.
    """
    dpitch, daccel = [], []
    for run in runs:
        n = int(round(span / run.dt))
        angle = np.cumsum(np.nan_to_num(run.nose_up_rate)) * run.dt
        good = run.usable & (run.v > 0.5) & np.isfinite(run.nose_up_rate)
        # every sample in between has to be good as well
        whole = np.convolve(~good, np.ones(n + 1), mode='full')[n:len(good)] == 0
        dpitch.append((angle[n:] - angle[:-n])[whole])
        daccel.append((run.a[n:] - run.a[:-n])[whole])
    dpitch, daccel = np.concatenate(dpitch), np.concatenate(daccel)
    if len(dpitch) < 100 or np.std(daccel) < 0.3:
        return None
    slope = float(np.polyfit(daccel, dpitch, 1)[0])
    return dict(slope=slope, slope_deg=float(np.degrees(slope)),
                correlation=sg.correlation(daccel, dpitch), samples=len(dpitch))


def loss_by_distance(expected, kind, beams, accel, cfg):
    """Share of beams lost against how far the wall is, calm and accelerating.

    Pitch takes the far walls first and leaves the near ones alone. A wrong pose
    or a wrong map has no reason to.
    """
    hard = accel > 1.5
    calm = np.abs(accel) < cfg['lidar']['baseline_accel']
    near, what, rows = expected[:, beams], kind[:, beams], []
    for lo in range(0, int(cfg['lidar']['max_expected'])):
        with np.errstate(invalid='ignore'):
            here = (near >= lo) & (near < lo + 1) & ((what == WALL) | (what == LOST))
        row = dict(lo=lo, hi=lo + 1)   # [m]
        for name, when in (('calm', calm), ('hard', hard)):
            cell = here & when[:, None]
            row[name] = float((what[cell] == LOST).mean()) if cell.sum() >= 50 \
                else float('nan')
            row['n_' + name] = int(cell.sum())
        rows.append(row)
    return rows


def pool_distance(tables):
    """Several loss_by_distance tables into one, weighted by beam count."""
    out = []
    for rows in zip(*tables):
        row = dict(lo=rows[0]['lo'], hi=rows[0]['hi'])
        for name in ('calm', 'hard'):
            n = np.array([r['n_' + name] for r in rows], dtype=float)
            x = np.array([r[name] for r in rows])
            n[~np.isfinite(x)] = 0
            row['n_' + name] = int(n.sum())
            row[name] = float(np.nansum(n * np.nan_to_num(x)) / n.sum()) \
                if n.sum() >= 200 else float('nan')
        out.append(row)
    return out


def implied_tilt(rows, name, lidar_height, wall_height):
    """How far up the lidar looks, read from where the walls disappear.

    Takes the distance at which half the beams are lost (from 1 m on). Needs no
    gyro, so it checks the pitch estimate independently. None if never half.
    """
    good = [r for r in rows if r['lo'] >= 1 and np.isfinite(r[name])]
    for before, after in zip(good, good[1:]):
        if before[name] < 0.5 <= after[name]:
            share = (0.5 - before[name]) / (after[name] - before[name])
            distance = before['lo'] + 0.5 + share * (after['lo'] - before['lo'])
            return dict(distance=float(distance), tilt_deg=float(np.degrees(
                critical_pitch(distance, lidar_height, wall_height))))
    return None


def pooled_onset(results, pick, cfg, margin):
    """onset over several bags; each is already relative to its own baseline."""
    accel = np.concatenate([r['accel'] for r in results])
    loss = []
    for r in results:
        x = pick(r)
        calm = np.abs(r['accel']) < cfg['lidar']['baseline_accel']
        loss.append(x - np.nanmean(x[calm]) if np.isfinite(x[calm]).any() else x * np.nan)
    return onset(accel, np.concatenate(loss), cfg, margin)
