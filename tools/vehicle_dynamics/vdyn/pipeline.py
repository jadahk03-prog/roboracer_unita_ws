"""Bags in, results out. Shared by both command line tools."""
import sys
from pathlib import Path

import numpy as np
import yaml

from . import compare, csvio, lateral, lidar, longitudinal
from .bag import read_bag
from .run import build_run
from .vehicle import load_vehicle

HERE = Path(__file__).resolve().parents[1]


def load_config(path=None):
    return yaml.safe_load(Path(path or HERE / 'config.yaml').read_text())


def say(text):
    print(text, file=sys.stderr, flush=True)


def analyse(paths, cfg, with_lidar=True, vehicle=None, bags=None):
    """Everything, for one or several bags of the same car and setup."""
    vehicle = vehicle or load_vehicle(cfg['vehicle_files'])
    if not csvio.check_drag_convention(vehicle):
        raise SystemExit('the velocity planner no longer applies drag the way this '
                         'tool assumes; fix vdyn/longitudinal.py before using it')
    if bags is None:
        bags = []
        for path in paths:
            say(f'reading {path}')
            bags.append(read_bag(path, lidar=with_lidar))

    runs, skipped = [], []
    for bag in bags:
        try:
            runs.append(build_run(bag, vehicle, cfg))
        except ValueError as exc:
            skipped.append(str(exc))
    if not runs:
        raise SystemExit('no usable bag: ' + '; '.join(skipped))
    # A bag that never stood still borrows the IMU bias of one that did.
    spare = next((r.bias for r in runs if r.bias), None)
    if spare:
        by_name = {b.name: b for b in bags}
        runs = [r if r.bias else build_run(by_name[r.name], vehicle, cfg, spare)
                for r in runs]

    say('longitudinal and lateral')
    accel = longitudinal.analyse_accel(runs, vehicle, cfg)
    brake = longitudinal.analyse_brake(runs, vehicle, cfg)
    side = lateral.analyse_lateral(runs, cfg)
    result = dict(
        vehicle=vehicle, runs=runs, bags=bags, skipped=skipped, accel=accel,
        brake=brake, lateral=side, ggv=lateral.ggv_table(side, brake, cfg),
        battery=longitudinal.battery(runs), stalls=longitudinal.stalls(runs),
        pitch=lidar.pitch_per_accel(runs), lidar=None, lidar_skipped=[],
        rates=[compare.body_rates(r) for r in runs],
        commands=[compare.commands(b) for b in bags if b.has('cmd_raw', 'cmd')],
        understeer_path=compare.understeer_path_error(bags, runs, side['used']))
    if with_lidar:
        say('lidar')
        result['lidar'] = analyse_lidar(bags, runs, cfg, result['lidar_skipped'])
    return result


def analyse_lidar(bags, runs, cfg, skipped):
    by_name, parts = {b.name: b for b in bags}, {}
    for run in runs:
        found, reason = lidar.analyse_lidar(by_name[run.name], run, cfg)
        if found is None:
            skipped.append(f'{run.name}: {reason}')
        else:
            parts[run.name] = found
    if not parts:
        return None
    results, c = list(parts.values()), cfg['lidar']
    narrow = f"front{c['front_sectors'][0]}"
    height = results[0]['lidar_height']
    distance = lidar.pool_distance([r['distance'] for r in results])
    return dict(
        bags=parts, narrow=narrow, lidar_height=height, distance=distance,
        tilt={k: lidar.implied_tilt(distance, k, height, c['wall_height'])
              for k in ('calm', 'hard')},
        detection=lidar.pooled_onset(
            results, lambda r: r['sectors'][narrow]['excess'], cfg, c['onset_margin']),
        side=lidar.pooled_onset(
            results, lambda r: r['sectors']['side']['excess'], cfg, c['onset_margin']),
        localisation=lidar.pooled_onset(
            results, lambda r: r['jump'], cfg, c['jump_margin']))


def candidate_rows(result, cfg):
    """{file: [(v, value, ...)]}: only speeds with enough independent events."""
    good = lambda table: [(r['v'], r['value']) for r in table
                          if r['confidence'] != 'low' and r['value'] > 0]
    ggv = [(r['v'], r['ax'], r['ay']) for r in result['ggv']
           if np.isfinite(r['ax']) and
           (r['ay_source'] == 'limit' or not cfg['lateral']['require_limit'])]
    return {'ax_max_machines.csv': good(result['accel']['table']),
            'b_ax_max_machines.csv': good(result['brake']['table']),
            'ggv.csv': ggv}
