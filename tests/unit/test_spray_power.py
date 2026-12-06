import copy
import csv
import json
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'scripts'))
sys.path.insert(0, str(ROOT/'src/construction_sim_bridge'))
from battery_model import BatteryModel
from construction_sim_bridge.deposition import SprayActuatorModel, SprayParameters
from validate_x650_power import evaluate
from validate_x650_simulation import evaluate as evaluate_simulation


def test_spray_pulse_tracks_nozzle_offset_volume_and_idempotency():
    model = SprayActuatorModel(SprayParameters(reservoir_ml=1.0))
    first = model.deposit('mission:C001:1', (5.0,5.0,1.5), (0,0,0), (1,0,0,0))
    assert first['actual_m'][0] == pytest.approx(5.075)
    assert first['actual_m'][1] == pytest.approx(4.98027591)
    assert first['volume_ml'] == pytest.approx(.324)
    assert first['footprint_radius_m'] > .1
    assert model.deposit('mission:C001:1', (9,9,1.5), (0,0,0), (1,0,0,0)) == first
    assert model.remaining_ml == pytest.approx(.676)
    with pytest.raises(ValueError, match='reservoir'):
        for attempt in range(4):
            model.deposit(f'new-{attempt}', (5,5,1.5), (0,0,0), (1,0,0,0))


def test_battery_depletes_and_sags_under_load():
    cfg = yaml.safe_load((ROOT/'config/x650_battery_model.yaml').read_text())
    cfg.pop('avionics_current_a')
    cfg.pop('solenoid_active_current_a')
    battery = BatteryModel(**cfg)
    no_load = battery.voltage_v
    loaded = battery.step(30.0, 60.0)
    assert battery.amp_hours_used == pytest.approx(.5)
    assert battery.soc == pytest.approx(1-.5/5.2)
    assert loaded < no_load-2
    assert not battery.reserve_reached


def test_power_gate_requires_real_measurements_and_rejects_supplied_lead(tmp_path):
    original = ROOT/'config/x650_measurement_manifest.yaml'
    bench_template = ROOT/'data/measurements/x650_gemfan1555_thrust_template.csv'
    discharge_template = ROOT/'data/measurements/x650_pack_discharge_template.csv'
    incomplete = evaluate(original, bench_template, discharge_template)
    assert incomplete['status'] == 'incomplete' and not incomplete['hardware_ready']

    cfg = copy.deepcopy(yaml.safe_load(original.read_text()))
    cfg['measured_full_takeoff_mass_kg'] = 4.632
    cfg['measured_empty_takeoff_mass_kg'] = 4.5
    cfg['measured_motor_time_constant_s'] = .06
    cfg['measured_avionics_current_a'] = 2.0
    spray = yaml.safe_load((ROOT/'config/x650_spray_hardware.yaml').read_text())
    spray.update(solenoid_model='synthetic-test',coil_voltage_v=12.0,
                 coil_current_a=1.0,coil_mass_kg=.08,stroke_mm=4.0,
                 force_at_required_stroke_n=15.0,button_force_n=8.0,
                 driver_model='synthetic-test',driver_continuous_current_rating_a=2.0,
                 driver_command_interface='test',flyback_protection_confirmed=True,
                 normally_off_on_reset_confirmed=True,measured_open_delay_s=.08,
                 measured_close_delay_s=.05,measured_flow_ml_s=1.2,
                 measured_full_can_mass_kg=.5,measured_empty_can_mass_kg=.2,
                 measured_pulse_test_count=10)
    spray_manifest = tmp_path/'spray.yaml'
    spray_manifest.write_text(yaml.safe_dump(spray))
    cfg['spray_hardware_manifest'] = str(spray_manifest)
    cfg['battery'].update(measured_capacity_ah=5.2, continuous_current_rating_a=60,
                          measured_mass_kg=.75)
    for key in ('installed_main_lead_continuous_rating_a',
                'installed_connector_continuous_rating_a',
                'installed_protection_continuous_rating_a',
                'installed_power_module_continuous_rating_a'):
        cfg['power_path'][key] = 60
    manifest = tmp_path/'manifest.yaml'
    manifest.write_text(yaml.safe_dump(cfg))
    bench = tmp_path/'bench.csv'
    with bench.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=[
            'motor_id','propeller_id','voltage_v','throttle','thrust_n','current_a',
            'rpm','reaction_torque_nm','motor_temperature_c'])
        writer.writeheader()
        for motor in cfg['motor_ids']:
            for throttle, thrust_g, current in ((.5,830,3.6),(.65,1150,5.9),
                                                (.75,1430,7.8),(.85,1690,10.1),
                                                (1.0,1920,11.9)):
                writer.writerow(dict(motor_id=motor, propeller_id='Gemfan1555',
                                     voltage_v=21.0, throttle=throttle,
                                     thrust_n=thrust_g*9.81/1000, current_a=current,
                                     rpm=5000, reaction_torque_nm=.12,
                                     motor_temperature_c=50))
    discharge = tmp_path/'discharge.csv'
    discharge.write_text('elapsed_s,pack_voltage_v,pack_current_a,min_cell_voltage_v,'
                         'pack_temperature_c,remaining_capacity_ah\n'
                         '0,24,43,3.9,30,5.2\n90,22,44,3.7,40,4.1\n'
                         '180,21,45,3.5,48,3.0\n')
    with_supplied_lead = evaluate(manifest, bench, discharge)
    assert not with_supplied_lead['hardware_ready']
    assert not with_supplied_lead['checks']['power_path_margin']
    cfg['power_path']['supplied_pm02_lead_in_path'] = False
    manifest.write_text(yaml.safe_dump(cfg))
    qualified_path = evaluate(manifest, bench, discharge)
    assert qualified_path['hardware_ready']


def test_simulation_gate_requires_landing_and_marks(tmp_path):
    mission = {'terminal_reason':'complete','completed':8,'failed':0,'blocked':[],
               'returned_home':True,'landed':True,'battery_soc_final':.8,
               'records':[{'attempts':[{'success':True,'error_m':.02}]}
                          for _ in range(8)]}
    report = tmp_path/'mission.json'
    report.write_text(json.dumps(mission))
    complete = evaluate_simulation(ROOT, report)
    assert complete['simulation_ready']
    assert complete['metrics']['layout_target_count'] == 8
    mission['landed'] = False
    broken = tmp_path/'broken.json'
    broken.write_text(json.dumps(mission))
    failed = evaluate_simulation(ROOT, broken)
    assert not failed['simulation_ready']
    assert not failed['checks']['mission_landed']
