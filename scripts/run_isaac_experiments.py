#!/usr/bin/env python3
"""Run isolated ROS/Isaac X650 trials and aggregate their mission reports."""
import argparse
import csv
import json
import math
import os
import signal
import statistics
import subprocess
import sys
import time
import uuid
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CASES = ('ros_obstacles', 'ros_noise', 'ros_failures', 'ros_dropout',
                 'ros_navigation_timeout', 'ros_cancellation')
SUMMARY_FIELDS = ('success_rate', 'duration_s', 'actual_traveled_m',
                  'mark_rmse_m', 'mark_max_m', 'battery_soc_final')


def flatten(report, exit_code):
    metrics = report['metrics']
    return {
        'mission_id': report['mission_id'], 'scenario': report['scenario'],
        'seed': report['seed'], 'route_method': report['route_method'],
        'backend': report['backend'], 'process_exit_code': exit_code,
        'terminal_reason': report['terminal_reason'],
        'total': len(report['records']), 'completed': report['completed'],
        'failed': report['failed'], 'blocked': len(report['blocked']),
        'success_rate': report['success_rate'],
        'returned_home': report['returned_home'], 'landed': report['landed'],
        'duration_s': report['duration_s'],
        'planned_route_m': report['planned_route_m'],
        'actual_traveled_m': report['actual_traveled_m'],
        'mark_mean_m': metrics['mean_m'], 'mark_rmse_m': metrics['rmse_m'],
        'mark_p95_m': metrics['p95_m'], 'mark_max_m': metrics['max_m'],
        'battery_soc_final': report['battery_soc_final'],
        'configuration_sha256': report['configuration_sha256'],
    }


def summarize(trials):
    groups = {}
    for trial in trials:
        key = (trial['scenario'], trial['route_method'])
        groups.setdefault(key, []).append(trial)
    summary = []
    for (scenario, method), rows in sorted(groups.items()):
        item = {'scenario':scenario, 'route_method':method, 'n':len(rows)}
        for field in SUMMARY_FIELDS:
            values = [float(row[field]) for row in rows if row[field] is not None]
            item[field+'_mean'] = statistics.mean(values) if values else None
            item[field+'_sd'] = statistics.stdev(values) if len(values)>1 else None
        item['landed_count'] = sum(bool(row['landed']) for row in rows)
        item['complete_count'] = sum(row['terminal_reason']=='complete' for row in rows)
        summary.append(item)
    return summary


def read_trial(path, exit_code, mission_id, scenario, seed, method):
    report = json.loads(path.read_text(encoding='utf-8'))
    trial = flatten(report, exit_code)
    if (trial['mission_id'], trial['scenario'], trial['seed'], trial['route_method']) != (
            mission_id, scenario, seed, method) or type(trial['seed']) is not int:
        raise ValueError('report does not match the requested trial')
    for field in ('records', 'blocked'):
        if not isinstance(report[field], list):
            raise ValueError(f'{field} must be a list')
    for field, expected in (('completed', int), ('failed', int), ('landed', bool),
                            ('returned_home', bool), ('backend', str),
                            ('terminal_reason', str), ('configuration_sha256', str)):
        if type(trial[field]) is not expected:
            raise ValueError(f'{field} must be {expected.__name__}')
    for field in SUMMARY_FIELDS + ('planned_route_m', 'mark_mean_m', 'mark_p95_m'):
        value = trial[field]
        if value is not None and (type(value) not in (int, float) or not math.isfinite(value)):
            raise ValueError(f'{field} must be finite or null')
    return trial


def run_trial(cmd, log, timeout):
    with log.open('wb') as stream:
        process = subprocess.Popen(cmd, cwd=ROOT, stdout=stream,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        try:
            return process.wait(timeout=timeout)
        except BaseException:
            try:
                try:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=6)
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    pass
            finally:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait()
            raise


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scenarios', nargs='+', default=list(DEFAULT_CASES))
    parser.add_argument('--seeds', nargs='+', type=int, default=[1])
    parser.add_argument('--methods', nargs='+', choices=('original','nearest','2opt'),
                        default=['2opt'])
    parser.add_argument('--cancel-after-s', type=float, default=10.0)
    parser.add_argument('--timeout-s', type=float, default=1800,
                        help='per-trial timeout in seconds (default: %(default)s)')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.timeout_s) or args.timeout_s <= 0:
        parser.error('--timeout-s must be finite and positive')
    for scenario in args.scenarios:
        if not (ROOT/'config/scenarios'/f'{scenario}.yaml').exists():
            parser.error(f'unknown scenario: {scenario}')
    stamp = time.strftime('%Y%m%d_%H%M%S')
    batch_id = f'{stamp}_{uuid.uuid4().hex}'
    output = (args.output or ROOT/'reports'/f'isaac_experiments_{batch_id}.json').resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    trials = []
    errors = []
    for scenario in args.scenarios:
        for seed in args.seeds:
            for method in args.methods:
                trial_number = len(trials) + len(errors) + 1
                mission_id = f'experiment_{batch_id}_{trial_number}_{scenario}_{method}_seed{seed}'
                cmd = [str(ROOT/'scripts/run_ros_mission.sh'), '--headless',
                       '--scenario', scenario, '--route-method', method,
                       '--seed', str(seed), '--mission-id', mission_id]
                if scenario == 'ros_cancellation':
                    cmd += ['--cancel-after-s', str(args.cancel_after_s)]
                print(f'Running {scenario} seed={seed} method={method}', flush=True)
                logs = output.parent/f'{mission_id}.log'
                exit_code = None
                reason = None
                try:
                    exit_code = run_trial(cmd, logs, args.timeout_s)
                except subprocess.TimeoutExpired:
                    reason = f'trial timed out after {args.timeout_s:g} seconds'
                except OSError as exc:
                    reason = f'could not run launcher: {exc}'
                if reason is None:
                    try:
                        matches = sorted((ROOT/'reports/ros_missions').glob(f'{mission_id}_*.json'))
                        if matches:
                            path = matches[-1]
                            trial = read_trial(path, exit_code, mission_id, scenario, seed, method)
                        else:
                            reason = 'mission report missing'
                    except (OSError, ValueError, TypeError, KeyError, OverflowError, RecursionError) as exc:
                        reason = f'invalid mission report: {exc}'
                if reason is not None:
                    errors.append({'mission_id':mission_id,'exit_code':exit_code,
                                   'log':str(logs),'reason':reason})
                    print(f'  ERROR: {reason}; see {logs}', flush=True)
                else:
                    trial['report'] = str(path)
                    trial['log'] = str(logs)
                    trials.append(trial)
                    print(f'  {trial["terminal_reason"]}: {trial["completed"]}/{trial["total"]} '
                          f'complete, returned={trial["returned_home"]}, '
                          f'landed={trial["landed"]}', flush=True)
                output.write_text(json.dumps({'trials':trials,'summary':summarize(trials),
                                              'errors':errors},indent=2)+'\n')
                if trials:
                    with output.with_suffix('.csv').open('w', newline='') as stream:
                        writer = csv.DictWriter(stream, fieldnames=list(trials[0]))
                        writer.writeheader()
                        writer.writerows(trials)
    print(f'Wrote {output} ({len(trials)} trials; {len(errors)} errors)')
    return int(bool(errors))


if __name__ == '__main__':
    sys.exit(main())
