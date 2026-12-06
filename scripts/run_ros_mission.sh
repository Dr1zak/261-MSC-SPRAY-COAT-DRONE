#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash
set -u
export ROS_LOG_DIR=/tmp/kfupm_ros_logs
mkdir -p "$ROS_LOG_DIR"
exec 9>/tmp/kfupm_ros_mission_v2.lock
flock -n 9 || { echo 'Another X650 ROS mission is running' >&2; exit 2; }
isaac_root="${ISAAC_SIM_ROOT:-$HOME/isaacsim}"
headless=()
camera=()
scenario=construction_site
route_method=
seed=
mission_id=
cancel_after_s=0
evidence_dir=
start_args=()
runtime_options=()
mission_options=()
adapter_options=()
client_options=()
logs=/tmp
while (($#)); do
  case "$1" in
    --headless) headless=(--headless); shift;;
    --camera) camera=(--camera-dir "$PWD/reports/operator_camera"); shift;;
    --scenario) scenario="$2"; shift 2;;
    --route-method) route_method="$2"; shift 2;;
    --seed) seed="$2"; shift 2;;
    --mission-id) mission_id="$2"; shift 2;;
    --evidence-dir) evidence_dir="$2"; shift 2;;
    --start-xy) start_args=("$2" "$3"); shift 3;;
    --deposition-sigma) runtime_options+=(--deposition-sigma "$2"); shift 2;;
    --verify-guards) client_options+=(--verify-guards); shift;;
    --cancel-after-s) cancel_after_s="$2"; shift 2;;
    *) echo "Unknown argument: $1" >&2; exit 2;;
  esac
done
[[ -f "config/scenarios/${scenario}.yaml" ]] || { echo "Unknown scenario: $scenario" >&2; exit 2; }
settings="$(python3 - "$scenario" <<'PY'
import sys, yaml
with open(f'config/scenarios/{sys.argv[1]}.yaml') as stream:
    config = yaml.safe_load(stream)
print(config['layout'])
print(config['seed'])
print(config.get('default_route_method', '2opt'))
PY
)"
mapfile -t scenario_settings <<< "$settings"
layout="${scenario_settings[0]}"
seed="${seed:-${scenario_settings[1]}}"
route_method="${route_method:-${scenario_settings[2]}}"
[[ "$route_method" == original || "$route_method" == nearest || "$route_method" == 2opt ]] || {
  echo "Unknown route method: $route_method" >&2; exit 2;
}
mission_id="${mission_id:-x650_${scenario}_${route_method}_seed${seed}}"
if [[ ${#start_args[@]} -ne 0 ]]; then
  runtime_options+=(--start-xy "${start_args[@]}")
  mission_options+=(-p "start_xy:=[${start_args[0]},${start_args[1]}]")
fi
if [[ -n "$evidence_dir" ]]; then
  mkdir -p "$evidence_dir"
  evidence_dir="$(realpath "$evidence_dir")"
  logs="$evidence_dir"
  mission_options+=(-p "evidence_dir:=$evidence_dir")
  adapter_options+=(-p "evidence_dir:=$evidence_dir")
  runtime_options+=(--scene-evidence "$evidence_dir/scene.usd")
  if [[ ${#camera[@]} -ne 0 ]]; then camera=(--camera-dir "$evidence_dir"); fi
fi
telemetry_stem="$(printf '%s' "$mission_id" | tr -c '[:alnum:]_-' '_')"
telemetry_path="$PWD/reports/telemetry/${telemetry_stem}_$(date +%s%N).csv"
deposits_path="$PWD/reports/operator_deposits/${mission_id}.jsonl"
if [[ -n "$evidence_dir" ]]; then deposits_path="$evidence_dir/scene_marks.jsonl"; fi
./scripts/run_isaac_scene.sh --airframe x650 --scenario "$scenario" --headless --frames 0 --no-ros-clock 9>&-
"$PWD/install/construction_sim_bridge/lib/construction_sim_bridge/isaac-adapter" \
  --ros-args -p workspace:="$PWD" -p scenario:="$scenario" -p seed:="$seed" -p use_sim_time:=true "${adapter_options[@]}" > "$logs/construction_isaac_adapter.log" 2>&1 9>&- &
adapter_pid=$!
"$PWD/install/construction_sim_bridge/lib/construction_sim_bridge/sim-localizer" \
  --ros-args -p workspace:="$PWD" -p scenario:="$scenario" -p seed:="$seed" -p use_sim_time:=true > "$logs/construction_localizer.log" 2>&1 9>&- &
localizer_pid=$!
"$PWD/install/construction_sim_bridge/lib/construction_sim_bridge/sim-visualizer" \
  --ros-args -p workspace:="$PWD" -p scenario:="$scenario" -p route_method:="$route_method" \
  -p use_sim_time:=true > "$logs/construction_visualizer.log" 2>&1 9>&- &
visualizer_pid=$!
"$PWD/install/construction_mission/lib/construction_mission/mission-server" \
  --ros-args -p workspace:="$PWD" -p scenario:="$scenario" -p seed:="$seed" \
  -p telemetry_path:="$telemetry_path" -p use_sim_time:=true "${mission_options[@]}" > "$logs/construction_mission_server.log" 2>&1 9>&- &
mission_pid=$!
"$isaac_root/python.sh" scripts/run_ros_x650.py --workspace "$PWD" --scenario "$scenario" \
  --telemetry-csv "$telemetry_path" --deposits-jsonl "$deposits_path" \
  --mission-id "$mission_id" --seed "$seed" "${runtime_options[@]}" "${camera[@]}" "${headless[@]}" > "$logs/construction_ros_x650.log" 2>&1 9>&- &
isaac_pid=$!
cleanup() {
  local children=("$isaac_pid" "$mission_pid" "$visualizer_pid" "$localizer_pid" "$adapter_pid")
  local running=()
  local pid
  pkill -TERM -P "$isaac_pid" 2>/dev/null || true
  kill -TERM "${children[@]}" 2>/dev/null || true
  for _ in {1..25}; do
    mapfile -t running < <(jobs -pr)
    if (( ${#running[@]} == 0 )); then break; fi
    sleep .2
  done
  # A ROS node stuck in shutdown must not hold the mission lock indefinitely.
  for pid in "${running[@]}"; do
    kill -KILL "$pid" 2>/dev/null || true
  done
  wait "${children[@]}" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 143' TERM
trap 'exit 130' INT
for _ in $(seq 1 120); do
  if grep -q 'ROS-controlled X650 ready' "$logs/construction_ros_x650.log"; then break; fi
  if ! kill -0 "$isaac_pid" 2>/dev/null; then
    tail -n 40 "$logs/construction_ros_x650.log" >&2
    exit 1
  fi
  sleep 1
done
grep -q 'ROS-controlled X650 ready' "$logs/construction_ros_x650.log" || {
  echo 'Isaac X650 runtime did not become ready' >&2; exit 1;
}
mission_status=0
ros2 run construction_mission mission-run --mission-id "$mission_id" \
  --route-method "$route_method" --approve-layout "$layout" "${client_options[@]}" --cancel-after-s "$cancel_after_s" 9>&- || mission_status=$?
if (( mission_status == 0 )) && [[ "$scenario" == construction_site || "$scenario" == baseline ]]; then
  python3 scripts/validate_x650_simulation.py --scenario "$scenario" --mission-id "$mission_id"
fi
exit "$mission_status"
