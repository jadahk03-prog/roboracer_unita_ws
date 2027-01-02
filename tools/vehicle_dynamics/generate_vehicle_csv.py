#!/usr/bin/env python3
"""Candidate ax_max_machines.csv, b_ax_max_machines.csv and ggv.csv from bags.

    python generate_vehicle_csv.py BAG [BAG ...] [-o DIR] [--fill-from-existing]

Writes only to the output folder, never over the csvs the car drives on. Speeds
that were not measured are left out and listed in the file. --fill-from-existing
also writes *_filled versions the planners can load: unmeasured speeds come from
the csv in use, capped at the nearest measured value.
"""
import argparse
import csv
from datetime import datetime
from pathlib import Path

from vdyn import csvio, pipeline


def write_table(path, rows):
    """Every speed with its statistics, the unreliable ones included."""
    if not rows:
        return
    with open(path, 'w', newline='') as fh:
        out = csv.DictWriter(fh, fieldnames=list(rows[0]))
        out.writeheader()
        for row in rows:
            out.writerow({k: round(v, 4) if isinstance(v, float) else v
                          for k, v in row.items()})


def notes_for(name, result):
    notes = ['bags: ' + ', '.join(r.name for r in result['runs'])]
    ceiling = result['accel']['ceiling']
    if name == 'ax_max_machines.csv':
        notes.append('drag added back: a + dragcoeff / mass * v^2')
        if ceiling and ceiling['suspected']:
            notes.append(f"WARNING: acceleration was capped near "
                         f"{ceiling['erpm_per_s']:.0f} ERPM/s at every speed, at "
                         f"{ceiling['current']:.0f} of {ceiling['peak_current']:.0f} A. "
                         'That looks like a speed ramp set in the VESC, not the '
                         'motor: measure again if it is changed.')
    elif name == 'b_ax_max_machines.csv':
        notes.append('positive deceleration, drag taken off: |a| - dragcoeff / mass * v^2')
        notes.append('valid for the brake settings in vesc.yaml at the time')
    else:
        notes.append('ax is the braking capability (see README). '
                     'ay only where several events show the tyre limit.')
    return notes


def generate(result, cfg, folder, fill=False):
    """Write everything; returns [(file, status in Korean, [problems])]."""
    folder = csvio.refuse_live_folder(folder)
    folder.mkdir(parents=True, exist_ok=True)
    write_table(folder / 'ax_max_machines_bins.csv', result['accel']['table'])
    write_table(folder / 'b_ax_max_machines_bins.csv', result['brake']['table'])
    write_table(folder / 'ggv_bins.csv', result['ggv'])
    vehicle, width = result['vehicle'], cfg['events']['bin_width']
    status = []
    for name, rows in pipeline.candidate_rows(result, cfg).items():
        if len(rows) < 2:
            status.append((name, '만들지 않음', [
                f'기준을 넘은 속도 구간이 {len(rows)}개뿐입니다. 데이터를 더 모아야 합니다.']))
            continue
        notes = notes_for(name, result)
        csvio.write_candidate(folder / name, rows, notes, width)
        status.append((name, f'{rows[0][0]:.2f}~{rows[-1][0]:.2f} m/s, {len(rows)}행',
                       csvio.check_loads(folder / name, vehicle.v_max)))
        if fill:
            part = folder / 'filled'
            part.mkdir(exist_ok=True)
            csvio.write_filled(part / name, rows,
                               csvio.load(vehicle.csv_dir / name), notes)
            status.append((f'filled/{name}', '미측정 구간을 기존 값으로 보충',
                           csvio.check_loads(part / name, vehicle.v_max)))
    return status


def default_folder(bags):
    stem = Path(bags[0]).expanduser().resolve().name.split('.')[0]
    more = f'_and_{len(bags) - 1}_more' if len(bags) > 1 else ''
    return pipeline.HERE / 'output' / f'{stem}{more}_{datetime.now():%Y%m%d_%H%M%S}'


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bags', nargs='+', help='bag folder, .mcap or .db3')
    parser.add_argument('-o', '--output', help='default: output/<bag>_<time>')
    parser.add_argument('-c', '--config', help='default: config.yaml next to this file')
    parser.add_argument('--fill-from-existing', action='store_true')
    args = parser.parse_args()
    folder = csvio.refuse_live_folder(args.output or default_folder(args.bags))
    cfg = pipeline.load_config(args.config)
    result = pipeline.analyse(args.bags, cfg, with_lidar=False)
    for name, status, problems in generate(result, cfg, folder, args.fill_from_existing):
        print(f'{name}: {status}')
        for problem in problems:
            print(f'    주의: {problem}')
    print(f'\n{folder}')


if __name__ == '__main__':
    main()
