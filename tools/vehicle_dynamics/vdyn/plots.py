"""Figures for the report. English labels: no Korean font on the car's computer."""
import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LinearSegmentedColormap

from . import csvio

# Colour-blind safe pair; grey is for references and controls.
BLUE, ORANGE, AQUA, GREY = '#257de0', '#f47230', '#00b894', '#8a8f94'
SPEEDS = LinearSegmentedColormap.from_list('speed', ['#b6d5f8', '#257de0', '#0e3d7e'])
plt.rcParams.update({'axes.spines.top': False, 'axes.spines.right': False,
                     'legend.frameon': False, 'axes.titlesize': 11,
                     'axes.titlelocation': 'left'})


def _save(fig, folder, name):
    fig.tight_layout()
    fig.savefig(folder / name, dpi=110)
    plt.close(fig)
    return name


def _speed_table(ax, table, label, color):
    for good, face in ((True, color), (False, 'white')):
        rows = [r for r in table if (r['confidence'] != 'low') == good]
        if rows:
            ax.errorbar([r['v'] for r in rows], [r['value'] for r in rows],
                        yerr=[np.nan_to_num(r['ci95']) for r in rows], fmt='o',
                        color=color, mfc=face, ms=6, capsize=2,
                        label=f"{label} ({'3+ events' if good else 'fewer: not used'})")


def longitudinal(result, folder):
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2), sharex=True)
    top = max([r['v'] for k in ('accel', 'brake') for r in result[k]['table']] or [5])
    for ax, key, name, title in (
            (axes[0], 'accel', 'ax_max_machines.csv', 'Acceleration, drag added back'),
            (axes[1], 'brake', 'b_ax_max_machines.csv', 'Braking, drag taken off')):
        live = csvio.load(result['vehicle'].csv_dir / name)
        ax.plot(live[:, 0], live[:, 1], color=GREY, lw=2, label='csv in use')
        _speed_table(ax, result[key]['table'], 'measured', BLUE)
        ax.set(title=title, xlabel='speed [m/s]', ylabel='[m/s²]',
               xlim=(0, top + 1), ylim=(0, None))
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc='center right', bbox_to_anchor=(1, 0.6))
    return _save(fig, folder, 'longitudinal.png')


def gg(result, folder):
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.6))
    for run in result['runs']:
        ok = run.usable & (run.v > 0.5) & np.isfinite(run.wz)
        dots = axes[0].scatter(run.ay[ok], run.a[ok], c=run.v[ok], s=4, cmap=SPEEDS,
                               vmin=0, vmax=5)
    fig.colorbar(dots, ax=axes[0], label='speed [m/s]')
    for run, a, b in result['lateral']['used']:
        axes[0].plot(run.ay[a:b], run.a[a:b], '.', color=ORANGE, ms=4)
    axes[0].plot([], [], '.', color=ORANGE, label='understeering')
    axes[0].legend(fontsize=8, loc='upper right')
    axes[0].set(xlabel='lateral [m/s²], left positive', ylabel='longitudinal [m/s²]',
                title='Observed accelerations (not the grip limit)')
    for side, color in (('left', BLUE), ('right', ORANGE)):
        rows = [r for r in result['lateral'][side] if r['confidence'] != 'low']
        axes[1].plot([r['v'] for r in rows], [r['value'] for r in rows], 'o-',
                     color=color, label=f'{side}: observed')
    rows = [r for r in result['ggv'] if r['ay_source'] == 'limit']
    axes[1].plot([r['v'] for r in rows], [r['ay'] for r in rows], 's', ms=9, color=AQUA,
                 label='limit: understeer in 3+ events')
    axes[1].set(xlabel='speed [m/s]', ylabel='lateral [m/s²]', ylim=(0, None),
                title='Lateral acceleration by speed')
    axes[1].legend(fontsize=8)
    for ax in axes:
        ax.grid(alpha=0.3)
    return _save(fig, folder, 'gg.png')


def lidar(result, folder):
    data = result['lidar']
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2))
    for key, color, label in (('detection', BLUE, f"front ±{data['narrow'][5:]}°"),
                              ('side', GREY, 'sides (control)')):
        bins = data[key]['bins']
        if bins:
            axes[0].errorbar([(b['lo'] + b['hi']) / 2 for b in bins],
                             [100 * b['rise'] for b in bins],
                             yerr=[196 * b['error'] for b in bins], fmt='o-',
                             color=color, capsize=3, label=label)
    axes[0].axhline(0, color='k', lw=0.8)
    axes[0].set(xlabel='acceleration [m/s²]', ylabel='extra beams lost [%-points]',
                title='Beams that miss the wall, above normal')
    for key, color, label in (('calm', GREY, 'not accelerating'),
                              ('hard', BLUE, 'over 1.5 m/s²')):
        rows = [r for r in data['distance'] if np.isfinite(r[key])]
        axes[1].plot([r['lo'] + 0.5 for r in rows], [100 * r[key] for r in rows],
                     'o-', color=color, label=label)
    axes[1].set(xlabel='distance to the wall [m]', ylabel='front beams lost [%]',
                ylim=(0, 100), title='Which walls disappear')
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    return _save(fig, folder, 'lidar.png')


def timeline(run, part, folder):
    """Speed, acceleration, pitch and front loss over one bag."""
    rows = 4 if part else 3
    fig, axes = plt.subplots(rows, 1, figsize=(12, 2.1 * rows), sharex=True)
    t = run.t - run.t[0]
    axes[0].plot(t, run.v_cmd, color=GREY, lw=1, label='command')
    axes[0].plot(t, run.v, color=BLUE, lw=1, label='wheels')
    axes[0].set_ylabel('speed [m/s]')
    axes[1].plot(t, run.ax_body, color=GREY, lw=0.8, label='IMU')
    axes[1].plot(t, run.a, color=BLUE, lw=1, label='wheels')
    axes[1].set(ylabel='accel [m/s²]', ylim=(-8, 6))
    axes[2].plot(t, np.degrees(run.nose_up), color=BLUE, lw=1,
                 label='pitch, nose up (quick changes only)')
    axes[2].set_ylabel('[deg]')
    if part:
        front = next(iter(part['sectors']))
        axes[3].plot(part['t'] - run.t[0], 100 * part['sectors'][front]['lost'],
                     color=BLUE, lw=0.8, label=f'{front} beams lost')
        axes[3].set_ylabel('[%]')
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc='upper right')
    axes[-1].set_xlabel('time [s]')
    return _save(fig, folder, f'timeline_{run.name}.png')


def all_figures(result, folder):
    names = [longitudinal(result, folder), gg(result, folder)]
    parts = result['lidar']['bags'] if result['lidar'] else {}
    if parts:
        names.append(lidar(result, folder))
    return names + [timeline(r, parts.get(r.name), folder) for r in result['runs']]
