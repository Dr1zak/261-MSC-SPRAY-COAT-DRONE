# Experiments and reproducibility

## Physics baseline

The reference trial is `./scripts/run_ros_mission.sh --scenario baseline --headless --seed 1 --route-method 2opt`. It runs the 50-target layout in Isaac Sim with the X650 rigid body, four modeled rotor forces, aerosol can solenoid and deposition model, battery, ROS action, localization and landing. The [baseline report](../reports/ros_missions/x650_baseline_2opt_seed1_1794866848659368956.json) includes the exact scenario, flight, spray and battery settings; configuration and asset hashes; software versions; every target and attempt; route length; mark error statistics; flight time; and final battery state. Its [10 Hz telemetry CSV](../reports/telemetry/x650_baseline_2opt_seed1_1794866676361180035.csv) contains 3,554 flight samples. The Isaac runtime logged 50 ground deposit events.

| Metric | Baseline result |
|---|---:|
| Targets completed / failed / blocked | 50 / 0 / 0 |
| Return and landing | yes / yes |
| Simulation duration | 349.70 s |
| Planned / actual travel | 267.25 / 268.31 m |
| Mean / RMSE mark error | 0.0534 / 0.0537 m |
| 95th percentile / maximum mark error | 0.0650 / 0.0651 m |
| Final modeled battery state of charge | 54.2% |

These are simulation outcomes under the declared inferred thrust curve and assumed spray/battery parameters. They do not measure the physical X650.

## ROS–Isaac fault trials

The `ros_*` scenarios use the same controller and ROS nodes, with the eight-target construction layout for shorter, inspectable trials. `ros_obstacles` blocks one target using a physical obstacle and reports it without attempting spray. `ros_noise` injects seeded localization bias, drift, latency and noise plus deposition scatter. `ros_failures` injects seeded solenoid/deposition failures and exercises retries. `ros_dropout` removes localization messages for a timed interval. `ros_navigation_timeout` forces a short navigation deadline. `ros_cancellation` requests action cancellation during flight; the server attempts a controlled return and landing. Expected fault cases may exit nonzero while still writing JSON and CSV mission reports.

```bash
./scripts/build.sh
./scripts/run_isaac_experiments.py
# Repeat selected conditions and compare routing methods:
./scripts/run_isaac_experiments.py --scenarios ros_noise ros_failures --seeds 1 2 3 --methods original nearest 2opt
```

The experiment driver launches a fresh Isaac/ROS process group for each trial, saves each console log, and writes aggregate JSON and CSV under `reports/`. It retains the exact report path and configuration SHA-256 for each row. The default sweep covers each of the six fault modes once. For statistical claims, repeat across seeds and state the sample count; one trial per condition is a functional demonstration only.

The latest single-seed physics trials are collected in [comparison JSON](../reports/isaac_experiment_comparison.json), [CSV](../reports/isaac_experiment_comparison.csv), and [figure](../reports/isaac_experiment_comparison.png). The [acceptance file](../reports/isaac_acceptance.json) checks report integrity and each expected outcome. Recreate them with:

```bash
./scripts/aggregate_isaac_reports.py
./scripts/check_isaac_acceptance.py
./scripts/plot_isaac_comparison.py
```

| Scenario | Completed | Failed | Blocked | Returned / landed | Outcome |
|---|---:|---:|---:|---|---|
| 50-target baseline | 50 | 0 | 0 | yes / yes | complete |
| Obstacle | 7 | 0 | 1 | yes / yes | unreachable target reported |
| Localization and deposition noise | 8 | 0 | 0 | yes / yes | 0.070 m maximum mark error |
| Spray failures | 6 | 2 | 0 | yes / yes | injected failures recorded and retried |
| Localization dropout | 0 | 1 | 0 | yes / yes | stale odometry abort, safe return |
| Navigation timeout | 0 | 1 | 0 | yes / yes | deadline abort, safe return |
| Cancellation | 1 | 0 | 0 | yes / yes | goal canceled during flight, safe return |

The last three trials intentionally stop early, leaving unattempted targets in their reports. `failed` counts the point at which navigation stopped; `blocked` counts exclusion-zone targets before flight. The failure trial uses a seeded 40% per-attempt injection rate. These are functional stress examples, not estimates of reliability.

## Routing comparison

Three Isaac physics runs used the same eight-target construction scene, configuration hash, and seed. Recreate their [JSON](../reports/isaac_route_comparison.json) and [CSV](../reports/isaac_route_comparison.csv) with `./scripts/compare_isaac_routes.py` after running the three methods.

| Route method | Planned route | Actual travel | Simulation time | Completed |
|---|---:|---:|---:|---:|
| Original order | 156.8 m | 157.7 m | 116.2 s | 8/8 |
| Nearest neighbor | 156.8 m | 157.7 m | 118.5 s | 8/8 |
| 2-opt | 155.4 m | 156.3 m | 125.1 s | 8/8 |

The 2-opt route shortened actual travel by about 0.9% against original order in this layout, while its elapsed time increased. The route methods are deterministic; the timing difference includes control stabilization, simulator scheduling and ROS callback timing. One run per method cannot establish a timing advantage. The 50-target baseline uses 2-opt and is evaluated separately.

`scripts/run_experiments.sh` remains a fast deterministic algorithm test. Its idealized travel and point deposition are separate from the physics results. The deterministic backend rejects localization and navigation fault fields, so those conditions must be assessed in ROS–Isaac.

## Presentation checks

Rebuild with `./scripts/build.sh`; run `PYTHONPATH=src/construction_autonomy:src/construction_mission pytest -q tests/unit`; execute the physics baseline and fault sweep; inspect the reports and `/tmp/construction_*.log`; then run RViz with `./scripts/run_rviz.sh` during a live mission. The integration checks are mission completion, return and landing, mark error against 0.1 m, no aircraft entrance into inflated structures, correct blocked/failed/canceled accounting, and plausible battery reserve. `python3 scripts/validate_x650_simulation.py --scenario baseline` checks the declared envelope and the latest baseline report. The acceptance script currently passes all seven recorded scenarios; the unit suite passes 19 tests.
