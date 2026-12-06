# Optional X650 physical validation reference

This page and its strict measurement checker are retained as reference material. The project now runs **only in simulation**. None of these physical measurements is required to run or complete the X650 simulation. Use [the simulation profile and validator](x650_simulation_profile.md) for the active project gate.

The active Isaac curve is the [X650-anchored Gemfan 1555 simulation estimate](x650_simulation_profile.md), derived from Holybro's X650 70% takeoff figure and T-Motor's MN4014 + 16×5.4CF curve. It is not a measured Gemfan 1555 curve. The older T-Motor 15×5CF table remains in the repository as a historical source. No installed aircraft has been weighed or bench-tested in this workspace.

## Published reference values found online

| Item | Published reference | How it is used |
|---|---:|---|
| X650 full kit without battery | 2.000 kg | Nominal kit mass in URDF; [Holybro kit listing](https://holybro.com/products/x650-development-kit). |
| Example 6S 5200 mAh battery | 0.750 kg | Provisional battery mass; [Holybro payload example](https://holybro.com/products/x650-development-kit), not the installed pack. |
| MN4014 KV330 + T-Motor 15×5CF at 22.2 V | 830 g / 3.6 A at 50%; 1150 g / 5.9 A at 65%; 1430 g / 7.8 A at 75%; 1690 g / 10.1 A at 85%; 1920 g / 11.9 A at 100% | Historical comparison from the [manufacturer bench chart](https://docs.holybro.com/drone-development-kit/x650-development-kit/motor-specifications); **not** the active simulation curve. |
| PDB | 60 A continuous | Published [board rating](https://holybro.com/products/power-distribution-board-pdb?variant=41590962716861). |
| Supplied PM02 V3 XT60/12 AWG lead | 30 A continuous, 60 A burst under 60 s | Published [lead rating](https://holybro.com/products/pm02-v3-12s-power-module); the path is limited by its weakest installed part. |

For the modeled 4.632 kg takeoff mass, the active X650 simulation estimate predicts about 57% hover throttle and 50 A for four motors at its 85% throttle cap, before 2 A assumed avionics and 1 A active solenoid draw. This is a virtual design assumption and does not qualify the supplied PM02 lead or an assembled aircraft. Online kit specifications cannot provide measurements of this particular can, solenoid, battery, or propeller installation.

Use the supplied measurement templates after controlled physical tests:

1. Record full and empty takeoff mass, battery mass/capacity, measured avionics current, and motor response time in `config/x650_measurement_manifest.yaml`.
2. Bench-test each installed MN4014/ESC/Gemfan 1555 rotor at the configured representative 6S test voltage. Enter measured thrust, current, RPM, reaction torque, and temperature over at least five throttle points in `data/measurements/x650_gemfan1555_thrust_template.csv`.
3. Record a loaded pack discharge trace in `data/measurements/x650_pack_discharge_template.csv`, including cell minimum voltage, current, temperature, and remaining capacity.
4. Enter the installed main lead, connector, protection, power-module path, and battery continuous current ratings. Set `supplied_pm02_lead_in_path: false` only after the supplied lead has actually been replaced or bypassed by a qualified path. Holybro rates the [PDB at 60 A continuous](https://holybro.com/products/power-distribution-board-pdb?variant=41590962716861), but the [PM02 V3 supplied XT60/12 AWG lead at 30 A continuous](https://holybro.com/products/pm02-v3-12s-power-module); the PCB rating does not raise the lead rating.
   The checker adds measured solenoid coil current to measured avionics current when testing the electrical limit. Record the solenoid model, stroke/force, can masses, and pulse response in `config/x650_spray_hardware.yaml`. The solenoid force gate requires 1.5× the measured can-button force at the required stroke; the driver must handle the coil current, have flyback protection, and reset off.
5. Run `python3 scripts/validate_x650_power.py --strict`. The checker writes `reports/x650_power_validation.json` and exits nonzero until all evidence is supplied and the configured thrust, current-margin, voltage, temperature, and capacity gates pass.

The checker never treats the published P15 curve as an installed Gemfan measurement. It also does not automatically set `power_path_verified: true` or replace the flight controller's CSV. A passing report is a review input for retuning and controlled hardware tests, not a flight authorization. The shipped templates are empty, so the current report is `status: incomplete`, `hardware_ready: false`.
