"""Candidate csvs in the format the planners read, and whether they would load.

Nothing here writes into config/: see refuse_live_folder.
"""
from pathlib import Path

import numpy as np

from .vehicle import WORKSPACE

FILES = {
    'ax_max_machines.csv': '#v_mps,ax_max_machines_mps2',
    'b_ax_max_machines.csv': '# v_mps,ax_max_machines_mps2',
    'ggv.csv': '# v_mps,ax_max_mps2,ay_max_mps2',
}


def refuse_live_folder(folder):
    """The csvs the car drives on are only ever replaced by hand."""
    folder = Path(folder).resolve()
    for live in (WORKSPACE / 'src', WORKSPACE / 'install', WORKSPACE / 'build'):
        if folder == live.resolve() or live.resolve() in folder.parents:
            raise SystemExit(f'refusing to write into {folder}: output goes to a '
                             'separate folder, copy the files over yourself')
    return folder


def load(path):
    return np.atleast_2d(np.loadtxt(path, comments='#', delimiter=','))


def gaps(speeds, width):
    """Speed ranges between rows that were not measured."""
    return [(a, b) for a, b in zip(speeds, speeds[1:]) if b - a > 1.5 * width]


def write_candidate(path, rows, notes, width):
    """rows: [(v, value, ...)], measured speeds only. Nothing is filled in."""
    name, speeds = Path(path).name, [r[0] for r in rows]
    lines = [FILES[name], '#', '# CANDIDATE from tools/vehicle_dynamics. '
             'Measured speeds only.']
    lines += [f'# {n}' for n in notes]
    lines.append(f'# NOT MEASURED: below {speeds[0]:.2f} m/s, above {speeds[-1]:.2f} m/s')
    lines += [f'# NOT MEASURED: {a:.2f} - {b:.2f} m/s (readers interpolate across it)'
              for a, b in gaps(speeds, width)]
    lines += [','.join([f'{r[0]:.2f}'] + [f'{x:.3f}' for x in r[1:]]) for r in rows]
    Path(path).write_text('\n'.join(lines) + '\n')


def write_filled(path, rows, existing, notes):
    """The candidate made loadable: unmeasured speeds come from the csv in use.

    Above and below the measured range the existing value is kept, but never
    higher than the nearest measured one - going from a measured 3 m/s2 back up
    to an unmeasured 12 would plan on grip nobody has seen.
    """
    name = Path(path).name
    rows = np.array(rows, dtype=float)
    below = existing[existing[:, 0] < rows[0, 0] - 1e-9].copy()
    above = existing[existing[:, 0] > rows[-1, 0] + 1e-9].copy()
    below[:, 1:] = np.minimum(below[:, 1:], rows[0, 1:])
    above[:, 1:] = np.minimum(above[:, 1:], rows[-1, 1:])
    fmt = lambda part: [','.join([f'{r[0]:.2f}'] + [f'{x:.3f}' for x in r[1:]])
                        for r in part]
    lines = [FILES[name], '#', '# CANDIDATE from tools/vehicle_dynamics, completed '
             'with the csv in use.']
    lines += [f'# {n}' for n in notes]
    if len(below):
        lines += ['# --- NOT MEASURED: existing csv, capped at the first measured row',
                  *fmt(below)]
    lines += ['# --- measured', *fmt(rows)]
    if len(above):
        lines += ['# --- NOT MEASURED: existing csv, capped at the last measured row',
                  *fmt(above)]
    Path(path).write_text('\n'.join(lines) + '\n')


def check_loads(path, v_max):
    """Problems the planners would have with this file, in Korean. [] = none."""
    import trajectory_planning_helpers as tph
    kind = 'ggv_import_path' if Path(path).name == 'ggv.csv' \
        else 'ax_max_machines_import_path'
    try:
        tph.import_veh_dyn_info.import_veh_dyn_info(**{kind: str(path)})
    except Exception as exc:
        return [f'읽기 실패: {exc}']
    table, problems = load(path), []
    if np.any(np.diff(table[:, 0]) <= 0):
        problems.append('속도 열이 증가 순서가 아닙니다.')
    # calc_vel_profile checks ggv and ax_max_machines, never the braking table.
    if Path(path).name != 'b_ax_max_machines.csv' and table[-1, 0] < v_max:
        problems.append(
            f'마지막 속도 {table[-1, 0]:.2f} m/s < v_max {v_max:.1f} m/s: '
            'calc_vel_profile이 RuntimeError를 냅니다. 레이스라인 생성이 실패하고, '
            '주행 중에는 회피 경로를 계산하는 순간 state_machine이 죽습니다.')
    return problems


def check_drag_convention(vehicle, v=8.0, machine=5.0):
    """Ask the planners themselves how they apply drag. True if as assumed.

    forward:  a = machine - drag   ->  machine = measured + drag
    braking:  a = machine + drag   ->  machine = measured - drag
    """
    import trajectory_planning_helpers as tph
    drag = vehicle.drag / vehicle.mass * v ** 2
    flat = np.array([[0.0, 15.0, 15.0], [60.0, 15.0, 15.0]])
    table = np.array([[0.0, machine], [60.0, machine]])
    args = dict(vx_start=v, radius=np.inf, mu=1.0, dyn_model_exp=1.0,
                drag_coeff=vehicle.drag, m_veh=vehicle.mass)
    tph_poss = tph.calc_vel_profile.calc_ax_poss
    ok = np.isclose(tph_poss(ggv=flat, ax_max_machines=table, mode='accel_forw',
                             **args), machine - drag)
    ok &= np.isclose(tph_poss(ggv=np.array([[0, machine, 15.0], [60, machine, 15.0]]),
                              mode='decel_backw', **args), machine + drag)
    try:
        from vel_planner.vel_planner import calc_ax_poss
    except ImportError:
        return bool(ok)
    ok &= np.isclose(calc_ax_poss(ggv=flat, ax_max_machines=table, mode='accel_forw',
                                  b_ax_max_machines=table, **args), machine - drag)
    ok &= np.isclose(calc_ax_poss(ggv=flat, ax_max_machines=table, mode='decel_backw',
                                  b_ax_max_machines=table, **args), machine + drag)
    return bool(ok)
