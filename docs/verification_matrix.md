# Verification matrix

| Requirement | Implementation | Evidence | Status |
|---|---|---|---|
| CSV validation | `core.py:load_layout` | `tests/unit/test_core.py` | passed unit tests |
| Inflated collision-free path | `core.py:GridPlanner` | unit tests | passed unit tests |
| Home-inclusive routing | `core.py:route` | unit tests | passed unit tests |
| Mark idempotency and threshold | `core.py:MarkStore`, `verify` | unit tests | passed unit tests |
| Fifty-point physics baseline | ROS action + X650 Isaac physics | `reports/ros_missions/x650_baseline_2opt_seed1_1794866848659368956.json`; 50/50, landed, 0.065 m max error | passed in simulation |
| ROS interface generation | `construction_interfaces` | `./scripts/build.sh` | passed, 4 packages built |
| ROS mission action/services | `construction_mission` | 50-target integrated baseline; route, retries, return, landing, JSON/CSV | passed in simulation |
| Named STEP payload mapping | `config/asset_mapping.yaml`, `prepare_assets.py` | source/STEP name audit | passed: 90 names mapped, 18 meshes validated |
| URDF → USD asset import | `scripts/convert_model.sh` | Isaac 6.0.1 RC; expected frames present | passed |
| Isaac site scene preview | `scripts/run_isaac_scene.sh` | 50 targets; ROS bridge started; 60 frames = 1.000 s | passed for scene stepping |
| Isaac force-driven takeoff and hover | `run_thrust_flight.py`, `flight_dynamics.py` | 8 s hover: final altitude 1.500 m; max tilt 2.23° | passed for estimated model |
| Isaac construction-site flight | same controller and `construction_site.py` | 110 s tour: returned home, 0.995 m minimum structure clearance | passed for estimated model |
| X650 propeller model and geometry | X650-anchored inferred curve; corrected 15-inch URDF and Isaac disk radius | 6.3 kg equivalent thrust at 70%; imported disk radius 0.1905 m | passed for declared model |
| ROS flight data path and spray deposition model | `construction_sim_bridge`, `run_ros_x650.py` | 50-target baseline; 50 Isaac deposit events, per-attempt records, 3,554 telemetry samples | passed in simulation |
| Contact landing and simulated motor disarm | `run_ros_x650.py`, `construction_mission` | baseline and obstacle trial returned home and landed | passed in simulation |
| Localization and TF | `sim-localizer` | live `map → base_link` transform and seeded proxy; noise/dropout scenarios | live clock/TF passed; noisy and dropout trials recorded |
| Battery and simulated electrical budget | `battery_model.py`, `validate_x650_simulation.py` | baseline final 54.2% SoC; model checks reserve, 5.2 Ah/0.09 Ω assumptions | passed for declared model |
| X650 simulation envelope | `validate_x650_simulation.py` | 14 checks including thrust, spray capacity, 50-target accuracy, landing, battery | passed for declared model |
| Isaac-derived `/clock` | `isaac-adapter`, sim-time ROS nodes | live `/clock` at 15.3 simulation seconds | passed in simulation |
| RViz markers and trajectory | `sim-visualizer`, `config/construction.rviz` | site publisher reported eight targets and one blocked; saved RViz config opened on desktop | RViz opened on desktop (OpenGL 4.6); marker topic verified |
| ROS–Isaac fault cases | `config/scenarios/ros_*.yaml`, experiment runner | obstacle trial: 7 complete, 1 blocked, returned and landed | all six stress scenarios recorded; acceptance passed |
| Research reports | mission JSON/CSV, `run_isaac_experiments.py` | hashes, seed, route, distance, errors, timings, per-attempt records | seven scenario JSON/CSV comparison and figure generated |
| Route methods in physics | `original`, `nearest`, `2opt` | same eight-target X650 scene and config hash; 2-opt actual 156.3 m versus 157.7 m original | three runs completed; single-seed comparison |
| Physical actuator and measured thrust/power | optional hardware manifest and checker | no measurements required for simulation-only scope | out of scope |
