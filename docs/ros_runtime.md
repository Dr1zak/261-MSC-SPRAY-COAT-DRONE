# ROS 2 X650 mission runtime

The ROS runtime uses the existing `construction_interfaces` definitions and two new packages:

| Package | Executable | Responsibility |
|---|---|---|
| `construction_mission` | `mission-server` | Load/reset layout services, `ExecuteMission` action, obstacle-aware route, status, navigation setpoints, marking retries, report |
| `construction_mission` | `mission-run` | Send an action goal and report its result |
| `construction_sim_bridge` | `isaac-adapter` | Publish Isaac odometry, forward ROS position setpoints, and provide the simulated `TriggerMark` service |
| `construction_sim_bridge` | `sim-localizer` | Publish noisy localized odometry and TF from Isaac truth |
| `construction_sim_bridge` | `sim-visualizer` | Publish RViz site markers, aircraft, deposits, status and actual trajectory |

`scripts/run_ros_x650.py` is the Isaac-side force controller. It loads the dedicated X650 construction-site USD, applies four rotor forces, checks site boundaries and structure footprints, and exchanges state/setpoint packets with the adapter through Unix datagram sockets under `/tmp`. The transport is local to this machine; it keeps host Jazzy and Isaac's bundled Python environments separate. It is not a hardware flight controller.

## Run

```bash
./scripts/build.sh
./scripts/run_demo.sh --scenario construction_site --backend isaac --headless
# Omit --headless to see the Isaac GUI.
```

`./scripts/run_ros_mission.sh --headless` is the equivalent direct entry point. It accepts `--scenario`, `--route-method`, `--seed`, `--mission-id`, and `--cancel-after-s`. The launcher builds the matching X650 site scene, starts the adapter, localizer, visualizer, mission server, and Isaac process, sends a mission goal, and stops its child processes when the action finishes. ROS logs are directed to `/tmp/kfupm_ros_logs`; component logs are under `/tmp/construction_*.log`.

Each integrated run writes a unique 10 Hz flight telemetry CSV in `reports/telemetry/`; its path appears in the mission JSON. Columns include simulation time, pose, velocity, target setpoint, motor throttle, battery voltage/current/state of charge, traveled distance and landed state. This gives a trace for checking dynamics and electrical assumptions alongside per-target marking results.

To inspect a live mission, run `./scripts/run_rviz.sh` in another terminal. Its fixed frame is `map`; the saved configuration shows the grid, TF, home and survey controls, targets, blocked targets, exclusion boxes, planned route, aircraft, actual trajectory, deposited marks and mission status. Launch RViz while the mission is active; the site and current marker set use transient local QoS. The integrated run publishes one `/clock` stream from Isaac physics time through the adapter. All ROS processes use `use_sim_time`, and the TF tree is `map → site → odom → base_link → spray_tip_nominal`.

The construction scenario has eight ground targets. In original-order mode the drone visits them in the same order as the construction-site tour. It stays at 1.5 m while marking, settles at each target for the configured 1.5 s, waits for the simulated solenoid pulse and deposit result, and then moves to the next target. After the last mark it returns to a 0.8 m hover above home, then descends until contact is stable and the simulated motors disarm. The adapter requires fresh localized odometry, a matching active approved target, a nominal nozzle position within the configured precision radius, altitude within 0.25 m, and speed below 0.25 m/s. After the pulse, Isaac acknowledges the persistent mark and returns its measured centroid. Retries for the same run, plan and target reuse the existing mark. See the [marking accuracy experiment](marking_accuracy.md) for the separate flight arrival and placement scores.

| ROS interface | Name | Direction |
|---|---|---|
| `geometry_msgs/PoseStamped` | `/construction/nav_goal` | Mission → adapter → Isaac |
| `nav_msgs/Odometry` | `/construction/odom` | Isaac → adapter → localizer |
| `nav_msgs/Odometry` | `/construction/localized_odom` | Localizer → mission, paint authorization and TF |
| `sensor_msgs/BatteryState` | `/construction/battery` | Adapter → mission; provisional battery model |
| `std_msgs/Bool` | `/construction/landed` | Adapter → mission |
| `rosgraph_msgs/Clock` | `/clock` | Adapter from Isaac physics time → all ROS nodes |
| `std_msgs/Float64` | `/construction/actual_distance_m` | Adapter → mission report |
| `std_msgs/String` | `/construction/layout_path` | Mission → adapter; selected CSV path |
| `visualization_msgs/MarkerArray` | `/construction/visualization/site`, `/construction/visualization/dynamic` | Visualizer → RViz |
| `nav_msgs/Path` | `/construction/trajectory` | Visualizer → RViz |
| `construction_interfaces/MissionStatus` | `/construction/mission_status` | Mission → observers |
| `construction_interfaces/MarkResult` | `/construction/mark_result` | Adapter → observers |
| `construction_interfaces/LoadLayout` | `/construction/load_layout` | Caller → mission |
| `construction_interfaces/ApprovePlan` | `/construction/approve_plan` | Caller → mission |
| `construction_interfaces/ResetMission` | `/construction/reset_mission` | Caller → mission |
| `construction_interfaces/TriggerMark` | `/construction/trigger_mark` | Mission → adapter |
| `construction_interfaces/ExecuteMission` | `/construction/execute_mission` | Caller → mission |

Position setpoints use the `site` ENU frame in meters. The adapter publishes truth odometry with sensor-data QoS; the mission uses the noisy estimate. The localizer can inject seeded position, velocity, and yaw noise; bias, drift, latency, and dropout intervals. Scenario files also configure seeded spray failures and deposition noise. See [spray, landing, and localization details](spray_landing_localization.md) and [experiments](experiments.md).

The [50-target baseline report](../reports/ros_missions/x650_baseline_2opt_seed1_1794866848659368956.json) records 50 completed, zero failed/blocked, returned home and landed, 0.065 m maximum modeled mark error, and 54.2% modeled battery charge remaining. Its planned route was 267.25 m and actual travel 268.31 m. Isaac logged 50 deposit objects and commands the inherited `can_trigger` joint for each solenoid pulse as a visual proxy. All marks are **modeled simulation events**. The automatic [profile validation](../reports/x650_simulation_validation.json) passed all declared checks.
