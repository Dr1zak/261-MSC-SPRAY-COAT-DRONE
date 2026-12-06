#!/usr/bin/env python3
"""Check the declared X650 simulation envelope and the latest ROS/Isaac run."""
import argparse
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

from battery_model import BatteryModel
from flight_dynamics import ThrustCurve, urdf_mass_kg


def latest_mission_report(root, scenario='construction_site'):
    folder = root/'reports/ros_missions'
    candidates = list(folder.glob(f'x650_{scenario}_*.json'))
    if scenario == 'construction_site':
        candidates += list(folder.glob('x650_construction_demo_*.json'))
    return max(candidates, key=lambda path: path.stat().st_mtime) if candidates else None


def report_for_mission(root, mission_id, scenario):
    prefix = mission_id + '_'
    folder = root / 'reports/ros_missions'
    candidates = [path for path in folder.glob('*.json')
                  if path.stem.startswith(prefix) and path.stem[len(prefix):].isdigit()]
    if not candidates:
        raise ValueError(f'No report for mission {mission_id!r}')
    path = max(candidates, key=lambda path: int(path.stem[len(prefix):]))
    report = json.loads(path.read_text())
    if report.get('mission_id') != mission_id or report.get('scenario') != scenario:
        raise ValueError(f'Report does not match mission {mission_id!r} and scenario {scenario!r}: {path}')
    return path


def evaluate(root, mission_report=None, scenario_name='construction_site'):
    root = Path(root)
    flight = yaml.safe_load((root/'config/x650_flight.yaml').read_text())
    propeller = yaml.safe_load((root/'config/x650_propeller_model.yaml').read_text())
    battery_cfg = yaml.safe_load((root/'config/x650_battery_model.yaml').read_text())
    spray = yaml.safe_load((root/'config/spray_model.yaml').read_text())
    scenario = yaml.safe_load((root/'config/scenarios'/f'{scenario_name}.yaml').read_text())
    mass = urdf_mass_kg(root/flight['model_urdf'])
    urdf = ET.parse(root/flight['model_urdf'])
    disk_radii = [float(visual.find('./geometry/cylinder').get('radius'))
                  for visual in urdf.findall("./link[@name='base_link']/visual")
                  if visual.get('name', '').startswith('propeller_swept_disk_')]
    curve_path = root/flight['thrust_curve_csv']
    curve = ThrustCurve(curve_path, flight['max_continuous_throttle'])
    avionics = float(battery_cfg.pop('avionics_current_a'))
    solenoid = float(battery_cfg.pop('solenoid_active_current_a'))
    pack = BatteryModel(**battery_cfg)
    gravity = float(flight['gravity_m_s2'])
    hover_throttle = float(curve.throttle_for_force(mass*gravity/4))
    thrust_at_70 = float(4*curve.force(.70))
    thrust_at_cap = float(4*curve.max_thrust)
    current_at_cap = float(4*curve.current_a(curve.max_throttle)+avionics+solenoid)
    pulse_volume = float(spray['flow_ml_s'])*(float(spray['pulse_s'])-
                                              float(spray['open_delay_s']))
    layout = root/scenario['layout']
    target_count = max(0, sum(1 for _ in layout.open())-1)
    report_path = Path(mission_report) if mission_report else latest_mission_report(root, scenario_name)
    mission = json.loads(report_path.read_text()) if report_path else None
    model_inputs = [root/'config/x650_flight.yaml', root/'config/x650_battery_model.yaml',
                    root/'config/spray_model.yaml', root/'config/x650_propeller_model.yaml',
                    curve_path, root/flight['model_urdf']]
    errors = [attempt['error_m'] for record in mission['records']
              for attempt in record['attempts'] if attempt['success']] if mission else []
    checks = {
        'x650_propeller_dimensions': (abs(float(flight['propeller_diameter_m'])-
                                          float(propeller['propeller_diameter_m'])) < 1e-6 and
                                       abs(float(flight['propeller_diameter_m'])-.381) < 1e-6),
        'urdf_propeller_disks': (len(disk_radii) == 4 and
                                 all(abs(2*radius-float(flight['propeller_diameter_m'])) < 1e-6
                                     for radius in disk_radii)),
        'x650_curve_anchor': bool(flight['thrust_curve_csv'] ==
                                  propeller['output_curve_csv'] and
                                  abs(4*curve.force(float(propeller['anchor_throttle']))/gravity-
                                      float(propeller['anchor_takeoff_mass_kg'])) < .001),
        'mission_uses_current_model': bool(report_path and
                                           report_path.stat().st_mtime >=
                                           max(path.stat().st_mtime for path in model_inputs)),
        'hover_below_70_percent': hover_throttle <= .70,
        'thrust_reserve_at_70_percent': thrust_at_70 >= mass*gravity*1.05,
        'collective_reserve_at_cap': thrust_at_cap >= mass*gravity*1.20,
        'assumed_current_within_design_limit': current_at_cap <= float(
            flight['design_current_limit_a']),
        'spray_capacity_for_layout': pulse_volume > 0 and
                                     target_count*pulse_volume <= float(spray['reservoir_ml']),
        'battery_capacity_positive': pack.capacity_ah > 0,
        'mission_complete': bool(mission and mission['terminal_reason'] == 'complete' and
                                 mission['completed'] == target_count and
                                 mission['failed'] == 0 and not mission['blocked']),
        'mission_landed': bool(mission and mission['returned_home'] and mission['landed']),
        'mark_accuracy': bool(mission and len(errors) == target_count and
                              max(errors) <= .1),
        'battery_above_reserve': bool(mission and
                                      mission['battery_soc_final'] > pack.reserve_soc),
    }
    return {
        'scope': 'simulation_only',
        'simulation_ready': all(checks.values()),
        'checks': checks,
        'assumptions': {
            'mass_kg': mass,
            'thrust_curve': flight['thrust_curve_csv'],
            'propeller_diameter_m': float(flight['propeller_diameter_m']),
            'x650_anchor_takeoff_mass_kg': float(propeller['anchor_takeoff_mass_kg']),
            'x650_anchor_throttle': float(propeller['anchor_throttle']),
            'curve_voltage_v': float(flight['bench_voltage_v']),
            'max_continuous_throttle': curve.max_throttle,
            'design_current_limit_a': float(flight['design_current_limit_a']),
            'battery_capacity_ah': pack.capacity_ah,
            'battery_pack_resistance_ohm': pack.resistance,
            'avionics_current_a': avionics,
            'solenoid_active_current_a': solenoid,
            'spray_flow_ml_s': float(spray['flow_ml_s']),
            'spray_pulse_s': float(spray['pulse_s']),
            'spray_open_delay_s': float(spray['open_delay_s']),
        },
        'metrics': {
            'hover_throttle': hover_throttle,
            'thrust_at_70_percent_n': thrust_at_70,
            'thrust_at_cap_n': thrust_at_cap,
            'peak_modeled_current_with_solenoid_a': current_at_cap,
            'pulse_volume_ml': pulse_volume,
            'layout_target_count': target_count,
            'maximum_mark_error_m': max(errors) if errors else None,
            'mission_final_soc': mission['battery_soc_final'] if mission else None,
        },
        'mission_report': str(report_path) if report_path else None,
        'limitations': [
            'The Gemfan 1555 curve is estimated from Holybro’s 70% X650 limit and a T-Motor 16x5.4 curve; it is not measured Gemfan data.',
            'Rotor thrust is held to the 22.2 V curve while battery voltage sags.',
            'Spray flow, wind response, and solenoid draw are assumed.',
            'Localization is generated from Isaac truth with configured noise.',
        ],
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--workspace', type=Path, default=Path(__file__).resolve().parents[1])
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument('--mission-report', type=Path)
    selection.add_argument('--mission-id')
    parser.add_argument('--scenario', default='construction_site')
    parser.add_argument('--output', type=Path, default=Path('reports/x650_simulation_validation.json'))
    args = parser.parse_args()
    report = args.mission_report
    if args.mission_id is not None:
        try:
            report = report_for_mission(args.workspace, args.mission_id, args.scenario)
        except (OSError, ValueError) as exc:
            parser.exit(1, f'{exc}\n')
    result = evaluate(args.workspace, report, args.scenario)
    output = args.output if args.output.is_absolute() else args.workspace/args.output
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result))
    if not result['simulation_ready']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
