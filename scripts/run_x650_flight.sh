#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
isaac_root="${ISAAC_SIM_ROOT:-$HOME/isaacsim}"
if [[ ! -x "$isaac_root/python.sh" ]]; then
  echo "Isaac Python missing: $isaac_root/python.sh" >&2
  exit 2
fi
mode=hover
custom_scene=false
arguments=("$@")
for ((i=0;i<${#arguments[@]};i++)); do
  case "${arguments[i]}" in
    --mode) mode="${arguments[i+1]}" ;;
    --mode=*) mode="${arguments[i]#*=}" ;;
    --scene|--scene=*) custom_scene=true ;;
  esac
done
if [[ "$mode" == mark && "$custom_scene" == true ]]; then
  exec "$isaac_root/python.sh" scripts/run_thrust_flight.py --workspace "$PWD" --airframe x650 "$@"
fi
if [[ ! -s assets/generated/x650_asset_manifest.json ]]; then
  bash scripts/convert_x650_model.sh
fi
if [[ "$mode" == mark ]]; then
  if [[ ! -s assets/generated/x650_site_construction_site.usd ]]; then
    bash scripts/run_isaac_scene.sh --airframe x650 --scenario construction_site --headless --frames 0 --no-ros-clock
  fi
  exec "$isaac_root/python.sh" scripts/run_thrust_flight.py --workspace "$PWD" --airframe x650 "$@"
fi
stamp="$(mktemp)"
trap 'rm -f "$stamp"' EXIT
bash scripts/run_isaac_scene.sh --airframe x650 --scenario construction_site --headless --frames 0 --no-ros-clock
"$isaac_root/python.sh" scripts/run_thrust_flight.py --workspace "$PWD" --airframe x650 "$@"
summary="reports/thrust_x650_${mode}_summary.json"
if [[ ! -s "$summary" || ! "$summary" -nt "$stamp" ]]; then
  echo "Isaac did not write a fresh X650 thrust-flight summary: $summary" >&2
  exit 2
fi
python3 - "$summary" <<'PY'
import json, sys
report = json.load(open(sys.argv[1]))
if not report.get('success'):
    raise SystemExit('X650 thrust-flight check did not meet its stability or route criteria')
PY
