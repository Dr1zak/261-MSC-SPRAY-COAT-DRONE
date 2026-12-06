#!/usr/bin/env python3
"""Run and score the approved single-target X650 accuracy experiment."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from operator_dashboard.server import telemetry_replay

SCENARIO = 'marking_accuracy'
TARGET = 'C003'
ARRIVAL_TOLERANCE = .75
PLACEMENT_TOLERANCE = .10
STARTS = [(2.0, 2.0), (5.0, 5.0), (16.5, 6.0)]
SEEDS = [101, 202]
NOISY_SIGMA = .065


def json_file(path, default=None):
    return json.loads(path.read_text()) if path.is_file() else default


def json_lines(path):
    if not path.is_file():
        return []
    rows = []
    for line in path.read_text().splitlines():
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            continue  # A timed-out process may have left a partial line.
    return rows


def save(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False)+'\n')


def run(command, log, timeout):
    with log.open('w') as stream:
        process = subprocess.Popen(command, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            return process.wait(timeout), False
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                return process.wait(12), True
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                return process.wait(), True


def source_revision():
    # Also useful in workspace snapshots without Git metadata.
    paths = set((ROOT/'src').rglob('*.py'))
    paths.update((ROOT/'scripts').glob('*.py'))
    paths.update((ROOT/'scripts').glob('*.sh'))
    paths.update((ROOT/'src/construction_interfaces').glob('*/*'))
    digest = hashlib.sha256()
    for path in sorted(path for path in paths if path.is_file() and
                       '__pycache__' not in path.parts):
        digest.update(str(path.relative_to(ROOT)).encode()+b'\0'+
                      hashlib.sha256(path.read_bytes()).digest())
    commit = subprocess.run(['git','rev-parse','HEAD'], cwd=ROOT, text=True,
                            capture_output=True).stdout.strip()
    return {'git_commit': commit or None, 'source_sha256': digest.hexdigest()}


def collect(directory, trial, inspection, revision, configuration):
    run_id = directory.name
    mission_path = next(iter(sorted((ROOT/'reports/ros_missions').glob(f'{run_id}_*.json'))), None)
    mission = json_file(mission_path, {}) if mission_path else {}
    mission_events = json_lines(directory/'mission_events.jsonl')
    approval = next((item for item in mission_events if item['event']=='plan_approved'), {})
    plan = approval.get('plan_revision')
    requested = approval.get('targets', {}).get(TARGET)
    arrival = next((item for item in mission_events if item['event']=='flight_arrival' and
                    item.get('point_id')==TARGET), {})
    valid_arrival = (arrival.get('run_id') == run_id and arrival.get('plan_revision') == plan and
                     arrival.get('frame') == 'site' and arrival.get('tolerance_m') == ARRIVAL_TOLERANCE)
    arrival_error = arrival.get('error_m') if valid_arrival else None
    arrival_recomputed = (math.dist(arrival['estimated_position_m'][:2], arrival['waypoint_m'][:2])
                          if arrival_error is not None else None)
    arrival_passed = (arrival.get('passed') is True and arrival_error is not None and
                      math.isclose(arrival_error, arrival_recomputed, abs_tol=1e-9) and
                      arrival_error <= ARRIVAL_TOLERANCE)
    paint = json_lines(directory/'paint_events.jsonl')
    journal = json_lines(directory/'scene_marks.jsonl')
    scene_marks = inspection.get('marks')
    matching = [mark for mark in scene_marks or [] if mark['runId'] == run_id and
                mark['targetId'] == TARGET and mark['planRevision'] == plan and mark['frame']=='site']
    mark_count = len(matching) if scene_marks is not None else None

    observations = []
    for mark in matching:
        observed = mark['centroid_m']
        event = next((item for item in journal if item['prim_path']==mark['prim_path'] and
                      item['source_attempt_id']==mark['attemptId'] and item.get('run_id')==run_id and
                      item.get('plan_revision')==plan and item.get('point_id')==TARGET and
                      item.get('frame')=='site' and item.get('units')=='m'), {})
        def paint_event(kind):
            return next((item for item in paint if item['event']==kind and
                         item['attempt_id']==mark['attemptId'] and item['run_id']==run_id and
                         item['plan_revision']==plan and item['point_id']==TARGET), {})
        authorization = paint_event('authorized')
        issued = paint_event('paint_command_issued')
        retry = paint_event('retry_probe')
        times = [authorization.get('time_s'), issued.get('time_s'),
                 event.get('command_time_s'), event.get('simulation_time_s')]
        verified = (bool(event) and math.dist(observed, event['actual_position_m']) <= 1e-8 and
                    all(value is not None for value in times) and times == sorted(times) and
                    authorization.get('gate', {}).get('passed') is True)
        observations.append({
            'attempt_id':mark['attemptId'], 'prim_path':mark['prim_path'], 'observed_m':observed,
            'placement_error_m':math.dist(requested[:2], observed[:2]) if requested else None,
            'authorization_time_s':times[0], 'paint_command_issued_s':times[1],
            'isaac_actuation_s':times[2], 'deposition_time_s':times[3],
            'authorization':authorization.get('gate'), 'evidence_verified':verified,
            'retry_same_prim':retry.get('passed') is True and retry.get('prim_path')==mark['prim_path'],
        })

    primary = observations[0] if len(observations) == 1 else {}
    placement = primary.get('placement_error_m')
    scene_verified = (scene_marks is not None and len(scene_marks)==mark_count==len(journal) and
                      all(item['evidence_verified'] and item['retry_same_prim'] for item in observations))
    if trial['timed_out']:
        outcome = 'timed_out'
    elif mark_count is None:
        outcome = 'scene_evidence_unavailable'
    elif mark_count == 0:
        outcome = 'missed'
    elif mark_count > 1:
        outcome = 'duplicated'
    elif not scene_verified or not arrival_passed:
        outcome = 'evidence_or_arrival_failed'
    elif not mission.get('landed'):
        outcome = 'mission_aborted'
    elif placement > PLACEMENT_TOLERANCE:
        outcome = 'out_of_tolerance'
    else:
        outcome = 'success'

    telemetry_path = mission.get('telemetry_csv')
    if not telemetry_path:
        files = sorted((ROOT/'reports/telemetry').glob(f'{run_id}_*.csv'))
        telemetry_path = str(files[-1]) if files else None
    measured_start = None
    replay = None
    if telemetry_path and Path(telemetry_path).is_file():
        samples = telemetry_replay(Path(telemetry_path))
        if samples:
            measured_start = samples[0][1:4]
            if mission and mission.get('landed'):
                replay = directory/'replay.json'
                save(replay, {'report':mission, 'samples':samples, 'deposits':journal,
                              'run_id':run_id, 'scene_marks':observations})
    gate = primary.get('authorization') or next((item['gate'] for item in reversed(paint)
                                                  if item.get('gate')), {})
    log = directory/'launcher.log'
    paths = {name:str(directory/name) for name in
             ('launcher.log','construction_ros_x650.log','construction_mission_server.log',
              'construction_isaac_adapter.log','construction_localizer.log',
              'mission_events.jsonl','paint_events.jsonl','scene_marks.jsonl','scene.usd')
             if (directory/name).exists()}
    paths.update(mission_report=str(mission_path) if mission_path else None, telemetry=telemetry_path,
                 replay=str(replay) if replay else None)
    return {
        **trial, 'run_id':run_id, 'target_id':TARGET, 'plan_revision':plan,
        'layout_revision':approval.get('layout_revision'), 'frame':'site', 'units':'m',
        'requested_m':requested, 'observed_m':primary.get('observed_m'), 'start_pose_m':measured_start,
        'arrival_error_m':arrival_error, 'arrival_tolerance_m':ARRIVAL_TOLERANCE,
        'arrival_result':'pass' if arrival_passed else 'fail', 'arrival_evidence':arrival,
        'authorization_time_s':primary.get('authorization_time_s'),
        'paint_command_issued_s':primary.get('paint_command_issued_s'),
        'isaac_actuation_s':primary.get('isaac_actuation_s'),
        'deposition_time_s':primary.get('deposition_time_s'), 'authorization':gate,
        'attempt_id':primary.get('attempt_id'), 'mark_count':mark_count,
        'placement_error_m':placement, 'placement_tolerance_m':PLACEMENT_TOLERANCE,
        'placement_result':('pass' if placement <= PLACEMENT_TOLERANCE else 'fail')
                            if placement is not None else None,
        'mark_observations':observations, 'scene_verified':scene_verified,
        'retry_same_prim':primary.get('retry_same_prim'),
        'guard_probes_passed': ('Guard probes passed:' in log.read_text()) if trial['guard_probes'] else None,
        'mission_terminal_reason':mission.get('terminal_reason'),
        'outcome':outcome, 'failure_reason':None if outcome=='success' else
            mission.get('terminal_reason') if outcome=='mission_aborted' else outcome,
        'configuration':{**configuration, 'deposition_sigma_m':trial['deposition_sigma_m']},
        'software_revision':revision, 'paths':paths,
    }


def summarize(rows):
    observations = [(row['run_id'], mark) for row in rows for mark in row['mark_observations']
                    if mark['placement_error_m'] is not None]
    largest = max((mark['placement_error_m'] for _, mark in observations), default=None)
    return {
        'total_trials':len(rows), 'arrival_passes':sum(row['arrival_result']=='pass' for row in rows),
        'exactly_one_within_0_10_m':sum(row['mark_count']==1 and row['placement_result']=='pass' for row in rows),
        'out_of_tolerance_marks':sum(mark['placement_error_m']>PLACEMENT_TOLERANCE for _,mark in observations),
        'missed_trials':sum(row['mark_count']==0 for row in rows),
        'duplicated_trials':sum(row['mark_count'] is not None and row['mark_count']>1 for row in rows),
        'scene_evidence_unavailable_trials':sum(row['mark_count'] is None for row in rows),
        'largest_placement_error_m':largest,
        'measured_marks_in_maximum_population':len(observations),
        'maximum_observations':[{'run_id':run_id,'attempt_id':mark['attempt_id'],'prim_path':mark['prim_path']}
                                for run_id,mark in observations if mark['placement_error_m']==largest],
    }


def export(directory, rows):
    save(directory/'trials.json', rows)
    csv_rows = []
    for row in rows:
        flat = dict(row)
        for name in ('requested_m','observed_m','start_pose_m'):
            value = flat.pop(name) or [None]*3
            flat.update({f'{name[:-2]}_{axis}_m':coordinate for axis,coordinate in zip('xyz',value)})
        for key,value in flat.items():
            if isinstance(value, (dict,list)):
                flat[key] = json.dumps(value,sort_keys=True)
        csv_rows.append(flat)
    with (directory/'trials.csv').open('w', newline='') as stream:
        columns = list(dict.fromkeys(key for row in csv_rows for key in row))
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(csv_rows)
    groups = {label:summarize([row for row in rows if row['group']==label])
              for label in ('baseline','noisy')}
    save(directory/'summary.json', groups)
    lines = ['# X650 marking accuracy', '',
             '| Group | Trials | Arrival passes | One mark ≤ 0.10 m | Out of tolerance marks | Missed | Duplicated | No scene evidence | Max error (m) |',
             '|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for group, result in groups.items():
        maximum = result['largest_placement_error_m']
        value = f'{maximum:.6f}' if maximum is not None else '—'
        lines.append(f"| {group} | {result['total_trials']} | {result['arrival_passes']} | "
                     f"{result['exactly_one_within_0_10_m']} | {result['out_of_tolerance_marks']} | "
                     f"{result['missed_trials']} | {result['duplicated_trials']} | "
                     f"{result['scene_evidence_unavailable_trials']} | {value} |")
    lines += ['', 'The maximum includes every measured centroid associated with the approved target in each group, '
              'including out-of-tolerance and duplicate marks. Trials with no centroid are excluded.']
    for group, result in groups.items():
        for item in result['maximum_observations']:
            lines.append(f"- {group} maximum came from `{item['run_id']}`, `{item['attempt_id']}`.")
    (directory/'summary.md').write_text('\n'.join(lines)+'\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--retry-incomplete', type=Path,
                        help='Append repeats for incomplete combinations in an existing batch')
    parser.add_argument('--timeout-s', type=float, default=360.0,
                        help='Wall-clock limit per launch, including Isaac startup (default 360)')
    args = parser.parse_args()
    if args.output and args.retry_incomplete or not math.isfinite(args.timeout_s) or args.timeout_s <= 0:
        parser.error('choose one destination and a finite positive timeout')
    directory = (args.retry_incomplete or args.output or
                 ROOT/'reports'/f'marking_accuracy_{time.time_ns()}').resolve()
    previous = json_file(directory/'trials.json', []) if args.retry_incomplete else []
    if args.retry_incomplete and not previous:
        parser.error('retry requires an existing trials.json')
    if not previous:
        directory.mkdir(parents=True, exist_ok=False)
    scenario = yaml.safe_load((ROOT/f'config/scenarios/{SCENARIO}.yaml').read_text())
    configuration = {
        'scenario':scenario,
        **{name:yaml.safe_load((ROOT/f'config/{name}.yaml').read_text()) for name in
           ('x650_flight','x650_battery_model','spray_model')},
        'localization_dropout_probability':0.0, 'deposition_rng_seed_offset':10001,
    }
    layout_copy = directory/'approved_layout_source.csv'
    layout_source = (ROOT/scenario['layout']).read_bytes()
    if previous and layout_copy.read_bytes() != layout_source:
        parser.error('the layout differs from the archived approval source')
    if not previous:
        layout_copy.write_bytes(layout_source)
    configuration['layout_sha256'] = hashlib.sha256(layout_copy.read_bytes()).hexdigest()
    revision = source_revision()
    revision['ros_distro'] = 'jazzy'
    isaac = Path(os.environ.get('ISAAC_SIM_ROOT', Path.home()/'isaacsim'))
    version = isaac/'VERSION'
    revision['isaac_sim'] = version.read_text().strip() if version.is_file() else None
    revision['python'] = sys.version.split()[0]
    launcher = ROOT/'scripts/run_ros_mission.sh'
    design = [('baseline', STARTS[0], SEEDS[0], 0.0)]
    design.extend(('noisy', start, seed, NOISY_SIGMA) for start in STARTS for seed in SEEDS)
    covered = {(row['group'], tuple(row['planned_start_xy_m']), row['seed'], row['deposition_sigma_m'])
               for row in previous if row['outcome'] in ('success','out_of_tolerance')}
    pending = [case for case in design if case not in covered]
    prior_status = json_file(directory/'trial_status.json', {}) if previous else {}
    trials = []
    for index,(group,start,seed,sigma) in enumerate(pending):
        run_id = f'accuracy_{directory.name}_{len(previous)+index:02d}'
        run_dir = directory/run_id
        run_dir.mkdir()
        command = [str(launcher),'--scenario',SCENARIO,'--route-method','original','--headless',
                   '--mission-id',run_id,'--seed',str(seed),'--evidence-dir',str(run_dir),
                   '--start-xy',*map(str,start),'--deposition-sigma',str(sigma)]
        if group == 'baseline':
            command.append('--verify-guards')
        print(f'{index+1}/{len(pending)} {group}, start={start}, seed={seed}',flush=True)
        code, timed_out = run(command, run_dir/'launcher.log', args.timeout_s)
        trial = {'group':group,'seed':seed,'planned_start_xy_m':start,'deposition_sigma_m':sigma,
                 'exit_code':code,'timed_out':timed_out,'guard_probes':group=='baseline',
                 'wall_timeout_s':args.timeout_s}
        trials.append((run_dir, trial))
        save(directory/'trial_status.json', {**prior_status, **{path.name:meta for path,meta in trials}})

    if list(directory.glob('*/scene.usd')):
        run([str(isaac/'python.sh'),str(ROOT/'scripts/inspect_marking_scenes.py'),str(directory)],
            directory/'scene_inspection.log',100)
    inspection = json_file(directory/'scene_inspection.json', {})
    rows = previous + [collect(path,trial,inspection.get(path.name,{}),revision,configuration)
                       for path,trial in trials]
    export(directory, rows)
    print(f'Evidence: {directory}',flush=True)
    completed = [row for row in rows if row['outcome'] in ('success','out_of_tolerance')]
    covered = {(row['group'], tuple(row['planned_start_xy_m']), row['seed'], row['deposition_sigma_m'])
               for row in completed}
    one_plan = len({row['plan_revision'] for row in completed}) == 1
    baseline_verified = any(row['group']=='baseline' and row['outcome']=='success' and
                            row['guard_probes_passed'] and row['paths']['replay'] for row in completed)
    return int(not (set(design) <= covered and one_plan and baseline_verified))


if __name__ == '__main__':
    sys.exit(main())
