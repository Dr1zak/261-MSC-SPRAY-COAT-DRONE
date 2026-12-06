# X650 marking accuracy experiment

Run from the repository root in a terminal with NVIDIA GPU access and ROS 2 Jazzy installed.

```bash
./scripts/build.sh
python3 scripts/run_marking_accuracy.py
```

The command creates a new `reports/marking_accuracy_<timestamp>/` directory. Use `--output <new-directory>` to choose the path. Run one mission at a time because the normal launcher owns the local Isaac command sockets. Set `ISAAC_SIM_ROOT` if Isaac Sim is installed somewhere other than `~/isaacsim`.

The default wall limit is 360 seconds per trial, including startup. Use `--timeout-s` to change it. To retry incomplete combinations, run `python3 scripts/run_marking_accuracy.py --retry-incomplete <existing-directory>`. The exporter appends the repeat rows and keeps the original failures in the summary.

## Trial design

Every trial imports and approves the same one-point layout, `data/layouts/marking_accuracy.csv`. It uses construction-site target C003 at (16.5, 14.0, 0.0) m in the `site` frame. The baseline uses start (2.0, 2.0) m and seed 101 with zero localization and deposition noise. The six noisy combinations use seeds 101 and 202 at starts (2.0, 2.0), (5.0, 5.0), and (16.5, 6.0) m. Each noisy trial adds independent Gaussian deposition offsets on the horizontal axes with 0.065 m standard deviation. Localization remains noise-free to isolate deposition variation. Each launcher invocation creates a fresh Isaac scene and new ROS processes, with the usual return to the landing pad at (2.0, 2.0) m.

## Workflow and measurements

1. The existing operator launcher runs the ROS mission client. The client calls `LoadLayout`, approves the imported revision and routing method through `ApprovePlan`, then sends that approved revision on `ExecuteMission`. Layout selection, the revision, target coordinates, and run ID appear in the approval journal. Import or reset invalidates the prior approval.
2. The mission planner sends the final approach setpoint in `site`. The setpoint accounts for the nominal horizontal nozzle offset. The arrival decision records the horizontal distance from the localized estimate to that waypoint with a 0.75 m limit. Vertical and speed checks remain active during arrival.
3. The mission holds the tighter precision gate for the configured 1.5 s. The paint adapter checks the active run, target, approved revision, and imported layout against the request. It checks a fresh localized estimate against the nominal nozzle position, configured 0.10 m precision radius, 0.25 m altitude band, and speed below 0.25 m/s. It also requires a ready aircraft and battery above reserve. The journal records estimated gate inputs, authorization, and the time of dispatch on the adapter's last received simulator clock. The scene record stores the physics timestamps for actuator start and deposition. The simulated aircraft's dynamics and the deposition model use Isaac physics state internally.
4. After the modeled pulse and fall, Isaac creates a paint ellipse at the surface, measures its world-space centroid, saves the scene, and acknowledges the mark. A retry for the same run, revision, and target returns the original mark even when the attempt ID changes. The placement score uses horizontal distance from the approved layout point to the measured centroid. Requested Z is the survey datum and the geometry's Z is the paint center above the local surface. Both use the same site frame in meters.
5. The exporter reopens the saved USD, enumerates persistent geometry under `/World/Deposits`, and independently measures centroids. It checks run, plan, target and attempt identifiers, geometry coordinates, and timestamp ordering against the journals. Zero marks in an inspected scene are missed. More than one is duplicated. Placement error is blank if no centroid is available. For duplicates, see the per-mark observations. A trial that could not produce or reopen its scene has unknown mark count and stays in the results. The maximum includes all measured associated marks, including any out-of-tolerance or duplicate marks.

The baseline tests stale layout approval, stale action revision, and a paint request outside the marking phase. On every successful actuation the experiment also retransmits the command with a different attempt ID and checks that Isaac reports the same persistent prim and deposition timestamp.

## Evidence files

| File | Contents |
|---|---|
| `trials.csv`, `trials.json` | One row or record per trial, including configuration, source fingerprint, JSON journals and log paths |
| `summary.md`, `summary.json` | Baseline and noisy results, plus the run and attempt behind each group's maximum error |
| `scene_inspection.json` | Fresh measurement of the persistent scene marks from each archived USD |
| `<run_id>/scene.usd`, `<run_id>/scene_marks.jsonl` | Scene layer and Isaac's actuation and deposition record |
| `<run_id>/mission_events.jsonl`, `<run_id>/paint_events.jsonl` | Approval, arrival, authorization, command, and retry evidence |
| `<run_id>/replay.json` | Recorded trajectory and deposits from a landed run. The same mission JSON and telemetry can also be opened through the operator dashboard's Replay action. |

The [verified Isaac batch](../reports/marking_accuracy_isaac/summary.md) covers the baseline and all six noisy combinations, with three original timeout rows retained. The largest noisy placement error was 0.163281 m. The [baseline replay](../reports/marking_accuracy_isaac/accuracy_marking_accuracy_isaac_00/replay.json) contains the landing and the single paint mark from that trial.

Run the focused checks with:

```bash
PYTHONPATH=src/construction_autonomy:src/construction_mission:src/construction_sim_bridge python3 -m pytest -q tests/unit/test_marking_accuracy.py
```
