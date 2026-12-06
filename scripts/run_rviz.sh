#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash
set -u
if [[ -n "${SNAP:-}" ]]; then
  # VS Code installed as a Snap leaks GTK paths that load an incompatible
  # libpthread into the host ROS RViz process.
  unset GTK_PATH SNAP SNAP_NAME SNAP_INSTANCE_NAME SNAP_DATA SNAP_USER_DATA \
        SNAP_COMMON SNAP_LIBRARY_PATH
  export XDG_DATA_DIRS=/usr/local/share:/usr/share
  export QT_QPA_PLATFORM_PLUGIN_PATH=/usr/lib/x86_64-linux-gnu/qt5/plugins/platforms
fi
exec rviz2 -d "$PWD/config/construction.rviz"
