#!/usr/bin/env python3
"""Collect the latest recorded physics report for each acceptance scenario."""
import argparse
import csv
import json
from pathlib import Path

from check_isaac_acceptance import SCENARIOS, latest_report
from run_isaac_experiments import flatten, summarize


ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path,
                        default=ROOT/'reports/isaac_experiment_comparison.json')
    args = parser.parse_args()
    trials = []
    for scenario in SCENARIOS:
        found = latest_report(ROOT/'reports/ros_missions', scenario)
        if found is None:
            parser.error(f'no report for {scenario}')
        _, path, report = found
        row = flatten(report, None)
        row['report'] = str(path)
        trials.append(row)
    output = args.output.resolve()
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps({'scope':'simulation_only',
                                  'note':'one seed per condition; descriptive comparison',
                                  'trials':trials,'summary':summarize(trials)},indent=2)+'\n')
    with output.with_suffix('.csv').open('w',newline='') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(trials[0]))
        writer.writeheader()
        writer.writerows(trials)
    print(output)


if __name__ == '__main__':
    main()
