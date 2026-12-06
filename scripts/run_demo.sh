#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
scenario=
backend=isaac
headless=()
while (($#)); do
  case "$1" in
    --scenario) scenario="$2"; shift 2;;
    --backend) backend="$2"; shift 2;;
    --headless) headless=(--headless); shift;;
    *) echo "unknown argument: $1" >&2; exit 2;;
  esac
done
if [[ "$backend" == test ]]; then
  scenario="${scenario:-baseline}"
  PYTHONPATH=src/construction_autonomy python3 -m construction_autonomy.cli --scenario "$scenario"
elif [[ "$backend" == isaac ]]; then
  scenario="${scenario:-construction_site}"
  exec ./scripts/run_ros_mission.sh --scenario "$scenario" "${headless[@]}"
else
  echo "Unknown backend: $backend" >&2
  exit 2
fi
