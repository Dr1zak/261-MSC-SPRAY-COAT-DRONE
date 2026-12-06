import csv
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from operator_dashboard.server import (RunManager, TelemetryReader, deposit_events,
                                       report_deposits, telemetry_replay)


COLUMNS = ['sim_time_s','x_m','y_m','z_m','vx_m_s','vy_m_s','vz_m_s',
           'target_x_m','target_y_m','target_z_m','throttle_mean','throttle_max',
           'battery_v','battery_current_a','battery_soc','actual_distance_m','landed']


def row(time, x):
    values = dict.fromkeys(COLUMNS, 0)
    values.update(sim_time_s=time, x_m=x, y_m=2, z_m=3, battery_v=22,
                  battery_current_a=12, battery_soc=.8, throttle_mean=.5)
    return values


def test_incremental_telemetry_reader_and_replay(tmp_path):
    path = tmp_path/'flight.csv'
    with path.open('w', newline='') as file:
        writer = csv.DictWriter(file, fieldnames=COLUMNS)
        writer.writeheader()
        writer.writerow(row(0.1,1))
    reader = TelemetryReader()
    first = reader.snapshot(path)
    assert first['position_m'] == [1,2,3]
    assert first['sample_count'] == 1
    with path.open('a', newline='') as file:
        csv.DictWriter(file, fieldnames=COLUMNS).writerow(row(0.2,4))
    second = reader.snapshot(path)
    assert second['position_m'] == [4,2,3]
    assert second['track'] == [[1,2],[4,2]]
    assert second['sample_count'] == 2
    assert [sample[1] for sample in telemetry_replay(path)] == [1,4]


def test_deposits_and_replay_use_report_evidence(tmp_path):
    root = tmp_path
    (root/'reports/ros_missions').mkdir(parents=True)
    (root/'reports/telemetry').mkdir(parents=True)
    (root/'reports/operator_deposits').mkdir(parents=True)
    report = {'mission_id':'test_1','scenario':'construction_site',
              'telemetry_csv':str(root/'reports/telemetry/test_1_123.csv'),
              'records':[{'point_id':'C001','target_m':[2,3,0],
                          'attempts':[{'sim_time_s':2.0,'success':True,
                                       'actual_position_m':[2.05,3,0],
                                       'footprint_radius_m':.11,'error_m':.05,
                                       'volume_ml':.3}]}]}
    (root/'reports/ros_missions/test_1_123.json').write_text(json.dumps(report))
    with (root/'reports/telemetry/test_1_123.csv').open('w',newline='') as file:
        writer = csv.DictWriter(file,fieldnames=COLUMNS)
        writer.writeheader();writer.writerow(row(2.0,2))
    (root/'reports/operator_deposits/test_1.jsonl').write_text(
        '{"point_id":"C001","actual_position_m":[2.05,3,0],"simulation_time_s":2,"footprint_radius_m":0.11}\n')
    manager = RunManager(root=root)
    replay = manager.replay('test_1_123.json')
    assert replay['samples'][0][0] == 2
    assert replay['deposits'][0]['error_m'] == .05
    assert replay['deposits'][0]['verified'] is True
    assert report_deposits(report) == replay['deposits']
    assert len(deposit_events(root/'reports/operator_deposits/test_1.jsonl')) == 1
