#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
isaac_root="${ISAAC_SIM_ROOT:-$HOME/isaacsim}"
if [[ ! -x "$isaac_root/python.sh" ]]; then
  echo "Isaac Python missing: $isaac_root/python.sh" >&2
  exit 2
fi
python3 scripts/build_x650_model.py
manifest=assets/generated/x650_asset_manifest.json
before="$(stat -c '%d:%i' "$manifest" 2>/dev/null || true)"
"$isaac_root/python.sh" scripts/import_x650_isaac.py --workspace "$PWD" --isaac-root "$isaac_root"
after="$(stat -c '%d:%i' "$manifest" 2>/dev/null || true)"
if [[ -z "$after" || "$after" == "$before" ]]; then
  echo 'X650 importer did not publish a new manifest; retry ./scripts/convert_x650_model.sh' >&2
  exit 2
fi
python3 scripts/x650_asset_freshness.py --isaac-root "$isaac_root"
