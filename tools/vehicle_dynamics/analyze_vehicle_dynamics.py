#!/usr/bin/env python3
"""Report on acceleration, braking, cornering, pitch and lidar from bags.

    python analyze_vehicle_dynamics.py BAG [BAG ...] [-o DIR] [--no-lidar]

Reads only. Writes report.md, summary.json, figures and csv candidates to the
output folder, never over the csvs the car drives on.
"""
import argparse

from generate_vehicle_csv import default_folder, generate
from vdyn import csvio, pipeline, plots, report


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bags', nargs='+', help='bag folder, .mcap or .db3')
    parser.add_argument('-o', '--output', help='default: output/<bag>_<time>')
    parser.add_argument('-c', '--config', help='default: config.yaml next to this file')
    parser.add_argument('--no-lidar', action='store_true', help='much faster')
    parser.add_argument('--fill-from-existing', action='store_true',
                        help='also write csvs the planners can load')
    args = parser.parse_args()
    folder = csvio.refuse_live_folder(args.output or default_folder(args.bags))
    cfg = pipeline.load_config(args.config)
    result = pipeline.analyse(args.bags, cfg, with_lidar=not args.no_lidar)
    status = generate(result, cfg, folder, args.fill_from_existing)
    pipeline.say('figures')
    report.write(result, cfg, folder, status, plots.all_figures(result, folder))
    print(folder / 'report.md')


if __name__ == '__main__':
    main()
