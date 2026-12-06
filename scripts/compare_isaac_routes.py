#!/usr/bin/env python3
"""Compare three routing methods from recorded eight-target Isaac trials."""
import csv
import json
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
METHODS = ('original','nearest','2opt')


def main():
    reports = []
    for path in (ROOT/'reports/ros_missions').glob('*.json'):
        try:
            report = json.loads(path.read_text())
        except (OSError, ValueError):
            continue
        if report.get('scenario')=='construction_site' and report.get('seed')==1:
            reports.append((path.stat().st_mtime_ns,path,report))
    rows = []
    for method in METHODS:
        matches = [item for item in reports if item[2].get('route_method')==method]
        if not matches:
            raise SystemExit(f'missing construction_site seed=1 route report: {method}')
        _, path, report = max(matches)
        rows.append({'method':method, 'targets_completed':report['completed'],
                     'landed':report['landed'],
                     'planned_route_m':report['planned_route_m'],
                     'actual_traveled_m':report['actual_traveled_m'],
                     'duration_s':report['duration_s'],
                     'max_mark_error_m':report['metrics']['max_m'],
                     'battery_soc_final':report['battery_soc_final'],
                     'configuration_sha256':report['configuration_sha256'],
                     'report':str(path)})
    if len({row['configuration_sha256'] for row in rows}) != 1:
        raise SystemExit('route reports use different configurations')
    baseline = rows[0]['actual_traveled_m']
    for row in rows:
        row['actual_distance_reduction_vs_original_pct'] = \
            100*(baseline-row['actual_traveled_m'])/baseline
    output = ROOT/'reports/isaac_route_comparison.json'
    output.write_text(json.dumps({'scope':'simulation_only', 'seed':1,
                                  'scenario':'construction_site',
                                  'sample_count_per_method':1,
                                  'rows':rows},indent=2)+'\n')
    with output.with_suffix('.csv').open('w',newline='') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    for row in rows:
        print(f'{row["method"]:8} planned={row["planned_route_m"]:.1f} m '
              f'actual={row["actual_traveled_m"]:.1f} m '
              f'duration={row["duration_s"]:.1f} s '
              f'complete={row["targets_completed"]}/8')
    print(output)


if __name__=='__main__':
    main()
