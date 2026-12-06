#!/usr/bin/env python3
"""Check the recorded X650 ROS/Isaac presentation trials."""
import argparse
import json
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SCENARIOS = ('baseline','ros_obstacles','ros_noise','ros_failures',
             'ros_dropout','ros_navigation_timeout','ros_cancellation')


def latest_report(directory, scenario):
    reports = []
    for path in directory.glob('*.json'):
        if scenario in path.name:
            try:
                report = json.loads(path.read_text())
            except (ValueError, OSError):
                continue
            if report.get('scenario') == scenario:
                reports.append((path.stat().st_mtime_ns,path,report))
    return max(reports) if reports else None


def evaluate(scenario, report):
    rows = report['records']
    attempts = [attempt for row in rows for attempt in row['attempts']]
    ids = [attempt['attempt_id'] for attempt in attempts]
    check = {
        'isaac_physics_backend': report['backend']=='isaac_physics',
        'report_metadata': bool(report.get('configuration_sha256') and
                                report.get('asset_sha256',{}).get('urdf') and
                                report.get('software') and report.get('seed') is not None),
        'accounting': (len(rows)==report['completed']+report['failed']+
                       len(report['blocked'])+
                       sum(row['status']=='unattempted' for row in rows)),
        'attempt_ids_unique': len(ids)==len(set(ids)),
        'metrics_match_completed': report['metrics']['count']==report['completed'],
        'time_and_distance': (report['duration_s']>0 and
                              report['actual_traveled_m'] is not None and
                              report['actual_traveled_m']>=0),
    }
    if scenario == 'baseline':
        check['fifty_targets_completed'] = (report['completed']==50 and
                                            report['failed']==0 and not report['blocked'])
        check['mark_tolerance'] = report['metrics']['max_m'] <= .1
        check['battery_reserve'] = report['battery_soc_final'] > .2
        check['return_and_landing'] = report['returned_home'] and report['landed']
        telemetry = Path(report.get('telemetry_csv',''))
        check['flight_telemetry_recorded'] = False
        if telemetry.is_file():
            with telemetry.open() as stream:
                check['flight_telemetry_recorded'] = sum(1 for _ in stream) > 1000
    elif scenario == 'ros_obstacles':
        check['blocked_without_attempt'] = (len(report['blocked'])==1 and
            all(not row['attempts'] for row in rows if row['status']=='blocked'))
        check['return_and_landing'] = report['returned_home'] and report['landed']
    elif scenario == 'ros_noise':
        check['noisy_mark_tolerance'] = (report['completed']==8 and
                                         report['metrics']['max_m']<=.1)
        check['return_and_landing'] = report['returned_home'] and report['landed']
    elif scenario == 'ros_failures':
        check['failure_injection_observed'] = (report['failed']>=1 and
            any(attempt['reason']=='injected deposition failure' for attempt in attempts))
        check['return_and_landing'] = report['returned_home'] and report['landed']
    elif scenario in ('ros_dropout','ros_navigation_timeout'):
        check['timeout_observed'] = 'navigation timeout' in report['terminal_reason']
        check['return_and_landing'] = report['returned_home'] and report['landed']
    elif scenario == 'ros_cancellation':
        check['canceled'] = report['terminal_reason']=='canceled'
        check['return_and_landing'] = report['returned_home'] and report['landed']
    return check


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path,
                        default=ROOT/'reports/isaac_acceptance.json')
    args = parser.parse_args()
    entries = {}
    all_pass = True
    for scenario in SCENARIOS:
        found = latest_report(ROOT/'reports/ros_missions', scenario)
        if found is None:
            entries[scenario] = {'checks':{'report_exists':False}}
            all_pass = False
            continue
        _, path, report = found
        checks = evaluate(scenario,report)
        entries[scenario] = {'report':str(path),'checks':checks,
                             'passed':all(checks.values())}
        all_pass &= entries[scenario]['passed']
    output = args.output.resolve()
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps({'simulation_only':True,'passed':all_pass,
                                  'scenarios':entries},indent=2)+'\n')
    print(json.dumps({'passed':all_pass,
                      'scenarios':{key:value.get('passed',False)
                                   for key,value in entries.items()},
                      'output':str(output)}))
    return 0 if all_pass else 1


if __name__ == '__main__':
    raise SystemExit(main())
