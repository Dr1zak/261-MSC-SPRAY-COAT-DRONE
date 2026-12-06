#!/usr/bin/env python3
"""Derive an explicitly estimated X650 Gemfan 1555 curve from published anchors."""
import csv
from pathlib import Path

import yaml


def interpolate(rows, throttle, key):
    for low, high in zip(rows, rows[1:]):
        a, b = float(low['throttle']), float(high['throttle'])
        if a <= throttle <= b:
            weight = (throttle-a)/(b-a)
            return float(low[key]) + weight*(float(high[key])-float(low[key]))
    raise ValueError('anchor throttle outside source curve')


def build(root):
    root = Path(root)
    model = yaml.safe_load((root/'config/x650_propeller_model.yaml').read_text())
    with (root/model['source_curve_csv']).open(newline='') as stream:
        source = list(csv.DictReader(stream))
    source_at_anchor = interpolate(source, float(model['anchor_throttle']), 'thrust_g')
    target_per_rotor_g = (float(model['anchor_takeoff_mass_kg'])*1000 /
                          int(model['motor_count']))
    scale = target_per_rotor_g/source_at_anchor
    output = root/model['output_curve_csv']
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(('throttle','thrust_g','torque_nm','current_a','rpm','power_w'))
        for row in source:
            thrust_g = float(row['thrust_g'])*scale
            torque_nm = (thrust_g/1000*float(model['gravity_m_s2'])*
                         float(model['reaction_torque_arm_m']))
            current_a = float(row['current_a'])
            writer.writerow((row['throttle'], f'{thrust_g:.6f}', f'{torque_nm:.8f}',
                             f'{current_a:.3f}', row['rpm'],
                             f'{current_a*float(model["bench_voltage_v"]):.3f}'))
    return output, scale


if __name__ == '__main__':
    path, scale = build(Path(__file__).resolve().parents[1])
    print(f'{path}: scaled source thrust by {scale:.6f} to match X650 70% anchor')
