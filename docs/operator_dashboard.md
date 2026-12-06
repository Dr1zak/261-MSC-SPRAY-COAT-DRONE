# X650 operator dashboard proof of concept

The local operator console starts the existing ROS 2–Isaac X650 simulation and shows its live mission state in a browser. It is a **simulation-only** interface. The launch button never commands physical hardware.

## Start

```bash
./scripts/build.sh
python3 scripts/run_operator_dashboard.py
```

Open `http://127.0.0.1:8765` on the same machine. The server binds only to `127.0.0.1`. Use `--port 8766` if that port is occupied. The default scenario is the eight-target construction site, with original-order routing so the aircraft stops and sprays each marking waypoint in the site tour's sequence; select `baseline` for the 50-target physics mission. Headless Isaac is selected by default. Clear that checkbox to request its desktop GUI, which has a higher GPU load.

If a second start reports that port 8765 is already in use, the first dashboard is still running; open the URL instead of launching another copy. Launcher failures appear in Mission activity and are saved under `reports/operator_runs/`.

The dashboard shows the live 3D site, flight path, target progress, battery, mission events, reports, replay, deposit details, and an optional Isaac camera frame. Construction geometry comes from the exported USD scene manifest (`assets/generated/x650_site_construction_site_geometry.json`), including the open building, scaffold, crane, container, barriers, and four sculpted sand mounds. Other scenarios use the obstacle boxes authored in their Isaac scenes. Drag to orbit, scroll to zoom, or use Top view and Reset view; arrow keys and +/- work when the canvas has focus. The camera is a rendered Isaac frame, while the 3D map is a telemetry-driven schematic. During a live mission, `./scripts/run_rviz.sh` opens the separate TF and ROS marker view.

For a rendered camera view, select **Capture Isaac camera** before starting the simulation. This switches Isaac to the ray-traced renderer and captures a 640 × 360 site view about every two simulation seconds. It works in headless mode and uses more GPU capacity. The camera panel shows a waiting message until the first frame. Camera frames are live snapshots, not part of saved replay.

Select **Replay** beside a completed report to load its saved 10 Hz telemetry and deposit results. Play, pause, change speed, and scrub the timeline; **Return to live** restores the current run. The 3D drone interpolates between saved samples. Each deposit is drawn with its modeled footprint and listed with impact coordinates, radius, and error from the intended target. During a live mission, Isaac also writes deposit events under `reports/operator_deposits/`, so the map updates before the final JSON report is written.

The browser receives status updates through a local server-sent event stream and falls back to polling when the stream is unavailable. The server reads only newly appended telemetry CSV lines and keeps a bounded ground track; report metadata is refreshed every six seconds. The server binds to localhost and still uses an operation token and origin check for launch, return, and stop requests.

## Controls

| Control | Behavior |
|---|---|
| Start simulation | Runs `scripts/run_ros_mission.sh` with the chosen scenario, route method and seed; one run at a time. |
| Return & land | Sends a ROS action cancellation request. The mission aborts future marks, follows the planner back to home, and performs the modeled landing. |
| Stop simulation | Sends SIGTERM to the local simulation process group. This ends the run immediately and does not command a landing. |

The console keeps one current run in memory; completed reports remain on disk after the dashboard server restarts. A stopped run may have no mission report because it ends before the ROS action finishes. Replay requires both the mission JSON report and its telemetry CSV.

## Verification on this workstation

The dashboard served its page, assets, and scenario/report/status APIs; rejected a request without its operation token and an invalid scenario; launched the `ros_navigation_timeout` Isaac trial and received a report with a confirmed landing; and canceled a live `construction_site` mission through the ROS action service. That trial completed one mark, returned home, and landed with terminal reason `canceled`. The immediate-stop control was also exercised. The updated dashboard also served the scene-derived dimensions of 106 construction objects, streamed status over server-sent events, and loaded a completed 202-sample replay with one deposit. A camera-enabled Isaac cancellation trial produced a 640 × 360 rendered frame and a final report with one verified deposit, confirmed return, and landing. The complete unit suite passed 21 tests. A browser preview surface was unavailable in this coding session, so visual layout QA remains for an operator opening the URL above.

For the underlying ROS architecture and experiment evidence, see [ROS runtime](ros_runtime.md) and [experiments](experiments.md).
