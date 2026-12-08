# Construction-site marking simulation workspace

This is a **simulation-only** workspace. It contains an X650 CAD-frame Isaac model carrying the existing sprayer, the original X500 assets, ROS 2 mission and adapter packages, a deterministic **algorithm test backend**, a construction site, and a force-driven flight controller. The integrated ROS mission visits targets, models aerosol-can spray deposition, returns home, and lands in Isaac. The [X650 simulation profile](docs/x650_simulation_profile.md) records the chosen assumptions and validation checks.

## Environment

Install Git LFS and run `git lfs pull` from the checkout before running `./scripts/prepare_assets.sh`. The full X500 STEP assembly is stored in Git LFS.

Target: Ubuntu 24.04, Python 3.12, ROS 2 Jazzy. The installed Isaac Sim version is `6.0.1-rc.7+release.42383.32955d8d.gl`. Its URDF importer, eight-target construction mission, and 50-target physics baseline ran here. Use the matching 6.0 family [URDF importer](https://docs.isaacsim.omniverse.nvidia.com/6.0.0/importer_exporter/import_urdf.html), [ROS 2 bridge](https://docs.isaacsim.omniverse.nvidia.com/6.0.0/ros2_tutorials/ros2_landing_page.html), and [requirements](https://docs.isaacsim.omniverse.nvidia.com/6.0.0/installation/requirements.html) as references. NVIDIA lists an RTX 4080 with 16 GB VRAM and Linux driver 580.95.05 as its 6.0 x86 minimum. This host has an RTX 4070 Laptop GPU with 8 GB and driver 580.178.04; the current construction scene and mission ran, while larger scenes may exceed its resources.

```bash
sudo apt install python3-yaml python3-pytest python3-colcon-common-extensions python3-rosdep python3-matplotlib python3-numpy
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
./scripts/check_environment.sh
./scripts/prepare_assets.sh  # validates 90 named STEP part mappings and 18 URDF visual meshes
./scripts/build.sh
./scripts/run_demo.sh --scenario baseline --backend test
./scripts/run_demo.sh --scenario construction_site --backend isaac --headless
./scripts/run_experiments.sh --scenarios baseline obstacles noise failures --seeds 1 2 3
./scripts/run_ros_mission.sh --scenario baseline --headless
./scripts/run_isaac_experiments.py
./scripts/aggregate_isaac_reports.py
./scripts/check_isaac_acceptance.py
PYTHONPATH=src/construction_autonomy:src/construction_mission pytest -q tests/unit
```

The following asset/site commands were executed successfully on this host with Isaac Sim 6.0.1 RC, NVIDIA driver 580.178.04, and an RTX 4070 Laptop GPU (8 GB):

```bash
export ISAAC_SIM_ROOT="$HOME/isaacsim"  # default if omitted
./scripts/convert_model.sh                # X650 by default; --airframe x500 for the original
./scripts/run_isaac_scene.sh --scenario baseline --headless --frames 60
# For an interactive preview, omit --headless. That mode has not been tested here.
```

`convert_model.sh` invokes Isaac's own `python.sh`, imports the dedicated X650 URDF with the STEP-derived frame visual and simplified collision proxies, preserves fixed links including `spray_tip`, and writes USD under `assets/generated/`. The baseline scene script adds the 50 × 50 m site, four controls, 50 targets, obstacles where configured, a ground plane, and the robot. The integrated construction mission uses its own Isaac force controller, local ROS adapter, simulated localization, ROS simulation time, TF and RViz visualization; see [ROS runtime](docs/ros_runtime.md) and [spray/landing details](docs/spray_landing_localization.md).

The default `./scripts/run_demo.sh` runs the ROS-controlled X650 construction mission; add `--headless` for a windowless run. Run `./scripts/run_ros_mission.sh --scenario baseline --headless` for all 50 targets, `./scripts/run_isaac_experiments.py` for the ROS–Isaac fault matrix, and `./scripts/run_rviz.sh` in a second terminal for live visualization. The test backend uses idealized travel at configured speed and point-local deposition. Its reports appear in unique `reports/<scenario>_<method>_<seed>_<hash>_<serial>/` directories; ROS mission reports appear under `reports/ros_missions/`.

For a local operator interface, run `python3 scripts/run_operator_dashboard.py` and open `http://127.0.0.1:8765`. It launches missions, displays live telemetry and reports, and provides controlled return/landing and immediate stop controls. See the [operator dashboard guide](docs/operator_dashboard.md).

The sprayer is modeled as an aerosol can depressed by a solenoid. Isaac commands the inherited trigger joint as a visual proxy. The aircraft uses an [inferred MN4014/Gemfan 1555 curve](docs/x650_simulation_profile.md) anchored to Holybro's X650 70% takeoff figure, a nominal 6S pack, and assumed spray flow and solenoid draw. The baseline and construction mission launcher checks the declared simulation envelope and writes `reports/x650_simulation_validation.json`; `python3 scripts/validate_x650_simulation.py` can repeat that check. The [physical measurement checker](docs/x650_power_validation.md) is retained for reference and is not a project gate.

## Marking accuracy experiment

Run `./scripts/build.sh` and `python3 scripts/run_marking_accuracy.py` to fly an approved point with one zero-noise baseline and six seeded Isaac trials. The [experiment guide](docs/marking_accuracy.md) describes the measurements, evidence, and replay.

## Construction-site flight preview

Run the local construction environment and a 72-second X650 stop-and-spray tour in Isaac Sim:

```bash
./scripts/run_construction_flight.sh
# For an automated, windowless playback check:
./scripts/run_construction_flight.sh --headless --seconds 3
```

The script creates `assets/generated/x650_site_construction_site.usd` and `assets/generated/x650_construction_flight.usd`. The 50 × 50 m scene has a concrete building frame, scaffold, container, pallets, excavation, tower crane, roads, landing pad, sand mounds, and perimeter barriers. Structures and mounds have collision geometry. The scripted route visits the eight ground targets in layout order, descends to 1.5 m at each, pauses, shows a spray pulse and paint dot, and continues before returning to the landing pad. The route is checked against conservatively expanded structure footprints and site boundaries. Pass `--airframe x500` to preview the original aircraft.

This flight is **kinematic animation** of the imported X650; the robot's physics variant is disabled in the animated USD. Its spray jet and paint dot are visual timing cues. For force-driven flight with modeled solenoid actuation and deposition, run `./scripts/run_ros_mission.sh --scenario construction_site --route-method original --headless` or launch the same scenario from the operator dashboard. The ROS mission stabilizes at every target, waits for the spray result, then moves on. See [construction-site details](docs/construction_site.md).

## Force-driven Isaac flight

```bash
./scripts/run_thrust_flight.sh --mode hover       # 8-second takeoff and hover
./scripts/run_thrust_flight.sh --mode route       # 110-second construction-site tour
./scripts/run_thrust_flight.sh --mode route --headless
```

This command builds the construction scene and applies four simulated rotor forces to the imported floating-base articulation each physics step. The controller reads Isaac pose and velocity, controls position and attitude, allocates thrust using the four rotor locations and the imported assembly center of mass, models motor response, and checks site bounds and structure clearances. The headless full route returned to `(2.00, 2.00, 0.80)` m with a minimum 0.995 m structure clearance; commanded horizontal speed is limited to 2 m/s. Results are in `reports/thrust_route_summary.json` and `reports/thrust_route_telemetry.csv`.

The original X500 route uses an older 16 V motor curve and inherited mass assumptions. The integrated X650 mission uses the inferred X650/Gemfan 1555 curve, its own 4.632 kg modeled assembly and a simulated 6S pack. These are simulation assumptions, not physical flight validation. See the [mass and propulsion calibration](docs/propulsion_calibration.md) and [construction-site details](docs/construction_site.md).

For the **X650 CAD-frame aircraft**, run `./scripts/run_x650_flight.sh --mode hover --headless` or `--mode route --headless`. It imports `x650_mount/urdf/x650_sprayer.urdf`, uses a mesh tessellated from Holybro's X650 STEP, retains the sprayer and rail mount, and omits the X500-only risers. Its URDF includes a nominal 2.000 kg X650 kit and 0.750 kg 6S battery; the controller now uses the inferred X650/Gemfan 1555 curve. Earlier native-model hover and route reports used the previous T-Motor 15×5CF proxy; run these commands again for results under the current curve. The site scene is `assets/generated/x650_site_construction_site.usd`. Run `./scripts/convert_x650_model.sh` to rebuild the imported aircraft. To regenerate its frame mesh from the official STEP, use `scripts/export_x650_frame.py` with FreeCADCmd as described in [X650 model integration](docs/x650_model_integration.md).

To inspect the static X650 site in Isaac's GUI, run `~/isaacsim/python.sh scripts/open_x650_isaac_gui.py --workspace "$PWD"`. To watch force-driven flight in the GUI, omit `--headless` from the X650 flight command.

Original model assets stay under `x500_mount_v6/` and the root STEP file. `config/asset_mapping.yaml` records 90 named payload/attachment parts mapped from the supplied assembly metadata. Re-run `prepare_assets.sh` to refresh hashes. The URDF visual meshes are scaled from millimeters to meters; they are pre-existing tessellations whose group membership is checked against the STEP product names. The remaining aircraft parts in the 336-product root STEP are not individually mapped. `assets/generated/asset_manifest.json` records provenance. See `docs/model_integration.md`.

The CSV format is `point_id,x_m,y_m,z_m,mark_type,priority`; `site` frame, meters, ground elevation zero, `dot` mark, positive integer priority. Priority 1 executes before 2; route optimization is within each group. The baseline has 50 deterministic points in a 50 × 50 m site. The planner assumes obstacles are vertical columns across all flight altitudes. Conventional 140–275 minute and UAV 38–70 minute figures are unvalidated proposal estimates, not measured productivity.

## Workspace maintenance

Exclude `.vscode/browse.vc.db*` from backups and workspace transfers; the editor rebuilds it. Keep source CAD, and archive any reports needed for reproducibility separately from generated caches.

Preview generated import directories with no recorded reference in local manifests, reports, or USD layers. The command does not delete anything. Review external archives and older reports that did not record import paths before removing a candidate.

```bash
isaac_root="${ISAAC_SIM_ROOT:-$HOME/isaacsim}"
usd_lib=("$isaac_root"/extscache/omni.usd.libs-*/)
PYTHONPATH="${usd_lib[0]}" LD_LIBRARY_PATH="${usd_lib[0]}bin:${LD_LIBRARY_PATH:-}" \
  "$isaac_root/python.sh" scripts/audit_generated_imports.py
```

## Troubleshooting and limits

- `prepare_assets.sh` exit 2 means a source path, mesh, unit declaration, or named STEP mapping failed validation. It does not attempt USD import.
- If `nvidia-smi` fails in an isolated shell, recheck from the integrated terminal; sandbox permissions can hide the working driver.
- If ROS packages fail to build, source Jazzy first and run `rosdep install` as above.
- `run_demo.sh --backend test` is an algorithm check only. The integrated physics path has a saved RViz configuration at `config/construction.rviz`.
- ROS–Isaac fault scenarios live under `config/scenarios/ros_*.yaml`; the deterministic backend still rejects localization and navigation fault fields.

### Force-driven marking from a waypoint plan

```bash
bash scripts/run_x650_flight.sh --mode mark --headless --plan data/layouts/construction_site.csv
```

Use `--scene` to select the generated industrial yard if available. On the local machine with the
Isaac compatibility launcher, the equivalent command for that yard is:

```bash
~/.local/bin/spray-coat-isaac scripts/run_thrust_flight.py --mode mark --headless \
  --scene assets/generated/industrial_yard_realistic/industrial_yard_realistic.usda \
  --plan /path/to/waypoints.csv
```

The plan must have `x_m,y_m` columns in site meters. An optional `point_id` or `waypoint`
column labels each row; row order is visit order by default. Add `--route-order 2opt`
only if the points can be reordered. It uses obstacle-aware leg distances and keeps
the input order if no shorter plan is found. Each row means a dot, not a transit-only
waypoint. A `z_m` column from another plan is not used to set spray height: the nozzle
height is measured above the PhysX surface hit under each target. The planner checks the
target, every connecting leg, and the home route against the site's obstacle footprints.

Marking mode learns a bounded horizontal acceleration correction from position error
near a hold. It keeps the learned correction during transit without integrating
large transit errors. This reduces steady offset from wind without relaxing the
spray or landing gates or feeding true wind into the controller.

The force-driven X650 stabilizes above each target, descends to bring the nozzle about
0.5 m above the surface, and emits simulated droplets only while steady and aligned.
Droplets integrate gravity and drag and leave visible spots where their trajectories hit
an eligible PhysX surface. The report verifies the spot centroid and spread before
counting a mark. The aircraft climbs between targets and returns to its home pad to land.
The cruise arrival is checked by the full hover-stability gate rather than by two
consecutive holds. A hover or descent timeout triggers one climb-and-retry at that
target. A repeated timeout returns to the pad if a clear route exists. A missed mark
or recovery abort remains a failed mission even if the landing succeeds.

Every completed run writes a unique directory under `reports/marking_*/` with telemetry,
a JSON report with phase timings, recovery events, and planned visit order, and
`paint_marks.usda`, an overlay showing the deposited spots. The model
does not simulate fluid splashing, rotor wash, or adhesion, and is not a real-flight or
ROS mission controller. The yard's audio timing is authored for its original preview animation.

#### Wind, estimation noise and intermittent spray

Add `--disturbances config/x650_marking_disturbances.yaml` to either marking command.
Omit it to repeat the original ideal run with the same waypoint plan. The supplied
light-wind case uses a shared mean wind and time-correlated gusts. Relative wind
produces quadratic drag on the aircraft and changes the droplet trajectories.
The controller and spray gate receive biased, time-correlated position and
velocity estimates; obstacle checks, physical landing and recorded impacts use simulator truth.
Each spray command tick can lose its emission independently. While alignment holds,
the burst can extend from 0.40 s to at most 0.60 s to top up toward the original dose.
Marks still have to pass the geometric verification criteria.

The report records the entire profile and per-mark emission and dropout counts.
Disturbed telemetry adds wind, force, and estimated position and velocity alongside the true values.
Change the seed for repeated trials, or vary individual YAML settings to isolate effects.
The coefficients are sensitivity-test assumptions: wind is spatially uniform, no rotor wash
is modelled, and estimation errors and nozzle interruptions are not calibrated hardware data.
