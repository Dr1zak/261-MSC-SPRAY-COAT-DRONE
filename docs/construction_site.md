# Construction-site environment and flight tour

The site is authored locally from USD primitives by `scripts/construction_site.py`; it needs no external asset server. This keeps the scene small enough for this host's 8 GB RTX 4070 Laptop GPU. Isaac Sim also offers downloadable environment and prop libraries if a later visual upgrade is wanted: [Isaac Sim asset overview](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/assets/usd_assets_overview.html).

The sand pad now has four locally sculpted, collidable mesh mounds: a northwest dune, an eastern spoil pile, a southern stockpile, and a low northern ridge. Each is a tapered height field with small deterministic ridges and sand-toned surface variation. The highest crest is about 1.3 m above the pad. Their footprints stay clear of the landing pad, all eight ground targets, and the planned flight route; `validate_sand_mounds` checks those clearances when Isaac builds the site. Isaac exports the same mesh vertices and triangles to `assets/generated/x650_site_construction_site_geometry.json` for the operator dashboard's 3D view.

## Additional X650 mission environments

Select these scenarios in the operator dashboard or pass the scenario ID to the ROS mission launcher. Each has its own target count, survey bounds, and modeled construction bodies with collision geometry. The drone stops to spray the ground targets and uses the intervening waypoints for transit.

| Scenario | Site | Targets | Planned waypoint arrivals including return | Default flight plan |
|---|---|---:|---:|---|
| `staging_yard` | 30 × 24 m dirt yard with stacked pallets and a site office | 8 | 10 | Perimeter loop in layout order |
| `warehouse_apron` | 42 × 30 m paved apron with ribbed containers and a concrete loading frame | 16 | 19 | Serpentine sweep through three aisles in layout order |
| `utility_works` | 60 × 40 m site with a pump building, motor skids, cable spools, and power modules | 50 | 55 | Four priority targets first, then 46 perimeter and infill targets in 2-opt order |

The launcher uses the scenario's default route unless you choose a different strategy in the dashboard or pass `--route-method`. The YAML in `config/scenarios/` defines the site and its default route. The matching CSV in `data/layouts/` defines marking points and priorities. A* computes transit waypoints around the exclusion zones that enclose the physical bodies. Saved replays use the targets recorded in their mission report.

```bash
./scripts/run_ros_mission.sh --scenario staging_yard --headless
./scripts/run_ros_mission.sh --scenario warehouse_apron --headless
./scripts/run_ros_mission.sh --scenario utility_works --headless
```

## Run

```bash
./scripts/run_construction_flight.sh
```

This command builds the construction site and opens a kinematic stop-and-spray tour in Isaac Sim. The X650 visits the eight marking waypoints in layout order, descends to 1.5 m, holds still for 1.5 s, shows a 0.35 s spray pulse, leaves a paint dot, ascends, and continues to the next point before returning home. Use `--headless --seconds 3` for a short automated check, or `--headless` for the whole tour without a window. The site can be generated independently with:

```bash
./scripts/run_isaac_scene.sh --scenario construction_site --headless --frames 60 --no-ros-clock
```

Generated files:

| File | Purpose |
|---|---|
| `assets/generated/x650_site_construction_site.usd` | Static physics scene with X650 and collidable construction structures |
| `assets/generated/x650_construction_flight.usd` | Same scene with time-sampled X650 translation and physics disabled on the robot |
| `reports/x650_native_hover.png` | NVIDIA-rendered viewport of the force-driven X650 hover |

Pass `--airframe x500` to `run_construction_flight.sh` for the original X500 preview. Older screenshots named `assets/generated/isaac_construction_*.png` depict that legacy X500 scene.

The route starts at `(2, 2, 0.8)` m, cruises between targets at about 4–5 m altitude and 5 m/s, and returns to the pad after the eighth spray. A route check samples each segment every 0.1 m and reserves 0.85 m from boundaries and structure footprints. These footprints are conservative vertical columns, including the crane jib. The scene's target layout and the tour's marking waypoints are checked for agreement. The kinematic spray cone and paint dots show timing and sequence; they do not execute the physical spray model.

The flight USD is a **visual, kinematic preview**. For the force-driven mission with actual modeled solenoid pulses and deposition, launch the `construction_site` scenario from the operator dashboard or run `./scripts/run_ros_mission.sh --scenario construction_site --route-method original --headless`. The ROS action waits for the aircraft to settle at each target, holds it for the configured stabilization time, waits for the spray service result, then travels onward. The separate `./scripts/run_x650_flight.sh --mode hover` or `--mode route` study checks thrust-driven flight without spray.

A full original-order ROS–Isaac validation run completed all eight marks, returned home, and landed. Its [mission report](../reports/ros_missions/stop_spray_waypoints_validation_1794902283702344597.json) records arrival time and spray result for every target; each spray result followed arrival by at least 1.5 simulated seconds. The animated USD contains eight timed spray jets and eight paint marks that appear after their respective pulses.

The X650 URDF contains the nominal 2.000 kg kit, 0.750 kg battery, and retained sprayer, totaling 4.632 kg. The controller interpolates a published MN4014 bench curve as a proxy for the installed propellers and caps continuous throttle at 85%; response time remains assumed. Reports separate trajectory `success` from `hardware_envelope_pass`. The X650 passed the simulated hover and route, but its actual power path and propeller thrust remain unverified. It does not model aerodynamic drag, downwash, battery depletion, wind, or spray deposition. Hardware flight feasibility and autonomous ROS marking remain unvalidated. See the [X650 integration record](x650_model_integration.md). Isaac force application follows the [Isaac Sim rigid prim API](https://docs.isaacsim.omniverse.nvidia.com/6.0.0/py/source/extensions/isaacsim.core.experimental.prims/docs/index.html).
