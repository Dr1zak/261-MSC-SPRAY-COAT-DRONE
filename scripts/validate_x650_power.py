#!/usr/bin/env python3
"""Evaluate measured X650 thrust, pack and installed power-path evidence.

The shipped input files are empty templates. Published P15*5CF data are never
accepted as measurements of the installed Gemfan 1555 propulsion system.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import yaml


def rows(path):
    with Path(path).open(newline='') as stream:
        return list(csv.DictReader(stream))


def finite_number(value, name):
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f'{name} must be finite')
    return number


def interpolate(table, x, key):
    ordered = sorted(table, key=lambda row: row['throttle'])
    if not ordered[0]['throttle'] <= x <= ordered[-1]['throttle']:
        raise ValueError(f'{x} outside measured throttle range')
    for a, b in zip(ordered, ordered[1:]):
        if a['throttle'] <= x <= b['throttle']:
            weight = (x-a['throttle'])/(b['throttle']-a['throttle'])
            return a[key]+weight*(b[key]-a[key])
    return ordered[-1][key]


def evaluate(manifest_path, bench_path, discharge_path):
    cfg = yaml.safe_load(Path(manifest_path).read_text())
    spray_path = Path(cfg['spray_hardware_manifest'])
    spray = yaml.safe_load(spray_path.read_text())
    missing = []
    for key in ('measured_full_takeoff_mass_kg','measured_empty_takeoff_mass_kg',
                'measured_motor_time_constant_s','measured_avionics_current_a'):
        if cfg.get(key) is None:
            missing.append(key)
    for key in ('solenoid_model','coil_voltage_v','coil_current_a','coil_mass_kg',
                'stroke_mm','force_at_required_stroke_n','button_force_n',
                'driver_model','driver_continuous_current_rating_a',
                'driver_command_interface','measured_open_delay_s',
                'measured_close_delay_s','measured_flow_ml_s',
                'measured_full_can_mass_kg','measured_empty_can_mass_kg',
                'measured_pulse_test_count'):
        if spray.get(key) is None:
            missing.append('spray_hardware.'+key)
    for key in ('measured_capacity_ah','continuous_current_rating_a','measured_mass_kg'):
        if cfg['battery'].get(key) is None:
            missing.append('battery.'+key)
    for key in ('installed_main_lead_continuous_rating_a',
                'installed_connector_continuous_rating_a',
                'installed_protection_continuous_rating_a',
                'installed_power_module_continuous_rating_a'):
        if cfg['power_path'].get(key) is None:
            missing.append('power_path.'+key)
    bench = rows(bench_path)
    discharge = rows(discharge_path)
    if not bench:
        missing.append('measured installed-propeller bench rows')
    if not discharge:
        missing.append('measured pack discharge rows')
    report = {'hardware_ready':False, 'status':'incomplete', 'missing':missing,
              'bench_samples':len(bench), 'discharge_samples':len(discharge),
              'checks':{}, 'metrics':{}}
    if missing:
        return report
    checks, metrics = report['checks'], report['metrics']
    mass = finite_number(cfg['measured_full_takeoff_mass_kg'],'full mass')
    empty_mass = finite_number(cfg['measured_empty_takeoff_mass_kg'],'empty mass')
    capacity = finite_number(cfg['battery']['measured_capacity_ah'],'battery capacity')
    checks['mass_order'] = 0 < empty_mass <= mass
    checks['motor_lag_measured'] = 0 < finite_number(
        cfg['measured_motor_time_constant_s'],'motor lag') < 1
    checks['battery_capacity'] = capacity > 0
    checks['spray_actuator_type'] = spray['actuator_type'] == 'aerosol_can_solenoid'
    checks['spray_driver_protection'] = bool(spray['flyback_protection_confirmed'] and
                                              spray['normally_off_on_reset_confirmed'])
    checks['spray_force'] = (float(spray['force_at_required_stroke_n']) >=
                             1.5*float(spray['button_force_n']) > 0 and
                             float(spray['stroke_mm']) > 0)
    checks['spray_driver_current'] = (float(spray['driver_continuous_current_rating_a']) >=
                                      float(spray['coil_current_a']) > 0 and
                                      float(spray['coil_voltage_v']) > 0)
    checks['spray_pulse_data'] = (int(spray['measured_pulse_test_count']) >= 10 and
                                  0 <= float(spray['measured_open_delay_s']) < .35 and
                                  float(spray['measured_close_delay_s']) >= 0 and
                                  float(spray['measured_flow_ml_s']) > 0 and
                                  float(spray['measured_full_can_mass_kg']) >
                                  float(spray['measured_empty_can_mass_kg']) > 0)
    threshold = cfg['thresholds']
    voltage = finite_number(cfg['bench_test_voltage_v'],'bench voltage')
    tolerance = finite_number(cfg['bench_voltage_tolerance_v'],'voltage tolerance')
    grouped = {motor: [] for motor in cfg['motor_ids']}
    for row in bench:
        motor = row['motor_id']
        if motor not in grouped:
            raise ValueError(f'unexpected motor_id {motor}')
        if row['propeller_id'] != cfg['installed_propeller_id']:
            raise ValueError('bench propeller differs from installed propeller')
        sample = {key: finite_number(row[key], key) for key in
                  ('voltage_v','throttle','thrust_n','current_a','rpm',
                   'reaction_torque_nm','motor_temperature_c')}
        if abs(sample['voltage_v']-voltage) > tolerance:
            raise ValueError('bench voltage outside configured test band')
        if (not 0 <= sample['throttle'] <= 1 or sample['thrust_n'] <= 0 or
                sample['current_a'] <= 0 or sample['reaction_torque_nm'] <= 0):
            raise ValueError('invalid bench sample')
        grouped[motor].append(sample)
    for motor, table in grouped.items():
        throttles = [row['throttle'] for row in sorted(table,key=lambda r:r['throttle'])]
        if (len(throttles) < 5 or len(set(throttles)) != len(throttles) or
                min(throttles) > .5 or max(throttles) < .85 or
                any(b['thrust_n'] <= a['thrust_n'] for a,b in
                    zip(sorted(table,key=lambda r:r['throttle']),
                        sorted(table,key=lambda r:r['throttle'])[1:]))):
            raise ValueError(f'{motor} needs >=5 monotonic throttle/thrust points from <=.5 to >=.85')
    hover_force = mass*9.81/len(grouped)
    hover_throttles = []
    hover_currents = []
    for table in grouped.values():
        ordered = sorted(table,key=lambda row:row['thrust_n'])
        if hover_force > ordered[-1]['thrust_n']:
            raise ValueError('measured rotor cannot provide hover thrust')
        for a,b in zip(ordered,ordered[1:]):
            if a['thrust_n'] <= hover_force <= b['thrust_n']:
                fraction=(hover_force-a['thrust_n'])/(b['thrust_n']-a['thrust_n'])
                hover_throttles.append(a['throttle']+fraction*(b['throttle']-a['throttle']))
                hover_currents.append(a['current_a']+fraction*(b['current_a']-a['current_a']))
                break
    thrust_70 = sum(interpolate(table, .70, 'thrust_n') for table in grouped.values())
    current_85 = sum(interpolate(table, float(threshold['continuous_throttle_limit']),
                                 'current_a') for table in grouped.values())
    avionics = finite_number(cfg['measured_avionics_current_a'], 'avionics current')
    auxiliary_peak = avionics + finite_number(spray['coil_current_a'], 'solenoid current')
    path = cfg['power_path']
    path_limit = min(float(path[key]) for key in
                     ('pdb_continuous_rating_a','installed_main_lead_continuous_rating_a',
                      'installed_connector_continuous_rating_a',
                      'installed_protection_continuous_rating_a',
                      'installed_power_module_continuous_rating_a'))
    path_limit = min(path_limit, float(cfg['battery']['continuous_current_rating_a']))
    if path['supplied_pm02_lead_in_path']:
        path_limit = min(path_limit, float(path['supplied_pm02_lead_continuous_rating_a']))
    metrics.update(full_mass_kg=mass, max_hover_throttle=max(hover_throttles),
                   hover_total_current_a=sum(hover_currents)+auxiliary_peak,
                   current_at_continuous_cap_a=current_85+auxiliary_peak,
                   measured_auxiliary_peak_current_a=auxiliary_peak,
                   collective_thrust_at_70_percent_n=thrust_70,
                   installed_path_limit_a=path_limit,
                   supplied_pm02_lead_limit_a=float(path['supplied_pm02_lead_continuous_rating_a']))
    checks['hover_throttle'] = max(hover_throttles) <= float(threshold['hover_throttle_limit'])
    checks['thrust_reserve'] = thrust_70 >= mass*9.81*(1+float(threshold['thrust_reserve_fraction']))
    checks['power_path_margin'] = current_85+auxiliary_peak <= path_limit*(1-float(
        threshold['electrical_margin_fraction']))
    checks['motor_temperature'] = all(row['motor_temperature_c'] <= float(
        threshold['max_motor_temperature_c']) for table in grouped.values() for row in table)
    samples = [{key: finite_number(row[key], key) for key in
                ('elapsed_s','pack_voltage_v','pack_current_a','min_cell_voltage_v',
                 'pack_temperature_c','remaining_capacity_ah')} for row in discharge]
    times = [row['elapsed_s'] for row in samples]
    if times[0] < 0 or any(b <= a for a,b in zip(times,times[1:])):
        raise ValueError('discharge time must increase')
    checks['discharge_duration'] = times[-1]-times[0] >= float(
        threshold['minimum_discharge_test_duration_s'])
    checks['loaded_cell_voltage'] = min(row['min_cell_voltage_v'] for row in samples) >= float(
        threshold['min_loaded_cell_voltage_v'])
    checks['pack_temperature'] = max(row['pack_temperature_c'] for row in samples) <= float(
        threshold['max_pack_temperature_c'])
    checks['capacity_reserve'] = samples[-1]['remaining_capacity_ah'] >= capacity*float(
        threshold['final_capacity_reserve_fraction'])
    checks['discharge_current'] = max(row['pack_current_a'] for row in samples) >= metrics[
        'current_at_continuous_cap_a']*.9
    metrics.update(min_loaded_cell_voltage_v=min(row['min_cell_voltage_v'] for row in samples),
                   max_pack_temperature_c=max(row['pack_temperature_c'] for row in samples),
                   discharge_duration_s=times[-1]-times[0])
    report['status'] = 'pass' if all(checks.values()) else 'fail'
    report['hardware_ready'] = all(checks.values())
    return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--manifest', default='config/x650_measurement_manifest.yaml')
    parser.add_argument('--bench', default='data/measurements/x650_gemfan1555_thrust_template.csv')
    parser.add_argument('--discharge', default='data/measurements/x650_pack_discharge_template.csv')
    parser.add_argument('--output', default='reports/x650_power_validation.json')
    parser.add_argument('--strict', action='store_true')
    args = parser.parse_args()
    try:
        report = evaluate(args.manifest, args.bench, args.discharge)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        report = {'hardware_ready':False, 'status':'invalid', 'error':str(exc)}
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report))
    if args.strict and not report['hardware_ready']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
