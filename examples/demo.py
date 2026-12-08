"""Compare native fixed-time control with SUMO-MP on generated scenarios.

The script needs no scenario files: it builds the selected scenarios with
scenarios.py, runs SUMO once with the native fixed-time programs and once per
selected SUMO-MP method on the same demand, and prints SUMO trip statistics.

    python demo.py
    python demo.py --scenario corridor --demand low medium high
    python demo.py --scenario single grid --methods cv-mp vt-cv-mp

Each scenario and demand level gets a folder in the output directory with the
generated network, routes, configuration and one statistics file per run. The
comparison uses one seed on synthetic demand; it is a functional check, not a
benchmark.
"""
import argparse
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import sumolib
from sumo_mp import MPController

from scenarios import DEMAND_LEVELS, SCENARIOS, build

METHODS = {
    'q-mp': {'pressure': 'q'},
    'pw-mp': {'pressure': 'pw'},
    'cv-mp': {'pressure': 'cv-mp'},
    'vt-cv-mp': {'pressure': 'cv-mp', 'timescale': 'variable'},
}


def read_statistics(path):
    root = ET.parse(path).getroot()
    trips = root.find('vehicleTripStatistics').attrib
    return {
        'loaded': int(root.find('vehicles').get('loaded')),
        'arrived': int(trips['count']),
        'teleports': int(root.find('teleports').get('total')),
        'time_loss': float(trips['timeLoss']),
        'duration': float(trips['duration']),
    }


def run_scenario(name, folder, methods, seed, duration, scale):
    config = build(name, folder, duration=duration, scale=scale)
    sumo = sumolib.checkBinary('sumo')
    results = {}
    name = f'{name} x{scale:g}'
    print(f'== {name}: fixed-time (native SUMO programs)', flush=True)
    stats = config.parent / 'fixed-time.stats.xml'
    subprocess.run([sumo, '-c', str(config), '--seed', str(seed), '--statistic-output', str(stats)],
                   check=True, stdout=subprocess.DEVNULL)
    results['fixed-time'] = read_statistics(stats)
    for method in methods:
        print(f'== {name}: {method}', flush=True)
        stats = config.parent / f'{method}.stats.xml'
        controller = MPController(str(config), binary=sumo, seed=seed, decision_interval=15, **METHODS[method])
        controller.run(sumo_args=['--statistic-output', str(stats), '--duration-log.disable', 'true'])
        results[method] = read_statistics(stats)
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--scenario', nargs='+', choices=sorted(SCENARIOS), default=['single', 'corridor', 'grid'])
    parser.add_argument('--methods', nargs='+', choices=sorted(METHODS), default=['q-mp', 'cv-mp', 'vt-cv-mp'])
    parser.add_argument('--output', default='demo_results', help='Output directory.')
    parser.add_argument('--duration', type=float, default=3600, help='Demand duration in seconds.')
    parser.add_argument('--demand', nargs='+', choices=('low', 'medium', 'high'), default=['medium'],
                        help='Named demand levels to run (see scenarios.DEMAND_LEVELS).')
    parser.add_argument('--seed', type=int, default=1)
    args = parser.parse_args()

    tables = {}
    for name in args.scenario:
        for level in args.demand:
            tables[name, level] = run_scenario(name, Path(args.output) / f'{name}_{level}', args.methods, args.seed,
                                               args.duration, DEMAND_LEVELS[name][level])
    print(f'\n{"scenario":<10}{"demand":<8}{"run":<12}{"arrived":>12}{"teleports":>11}'
          f'{"time loss (s)":>15}{"trip time (s)":>15}')
    for (name, level), results in tables.items():
        for method, r in results.items():
            print(f'{name:<10}{level:<8}{method:<12}{r["arrived"]:>6}/{r["loaded"]:<5}{r["teleports"]:>11}'
                  f'{r["time_loss"]:>15.1f}{r["duration"]:>15.1f}')
    print(f'\nFiles: {Path(args.output).resolve()}')


if __name__ == '__main__':
    main()
