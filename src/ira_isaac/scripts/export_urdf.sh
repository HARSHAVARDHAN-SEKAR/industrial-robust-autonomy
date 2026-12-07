#!/usr/bin/env bash
# Copyright 2026 Harshavardhan Sekar. Apache-2.0
#
# Expand both robot xacros into plain .urdf files for Isaac Sim's importer.
#
# isaac_sim_app.py can do this itself, but only if xacro is importable from
# Isaac's Python. Run this from a sourced ROS 2 shell when it is not:
#
#   ./export_urdf.sh /tmp/ira_urdf
#   ~/isaacsim/python.sh isaac_sim_app.py --profile cleaning \
#       --urdf /tmp/ira_urdf/cleaning_robot.urdf

set -euo pipefail

OUT="${1:-/tmp/ira_urdf}"
mkdir -p "$OUT"

if ! command -v xacro >/dev/null 2>&1; then
  echo "xacro not found; source your ROS 2 install first" >&2
  exit 1
fi

SHARE="$(ros2 pkg prefix ira_description)/share/ira_description/urdf"

for f in cleaning_robot ag_robot; do
  xacro "$SHARE/$f.urdf.xacro" -o "$OUT/$f.urdf"
  echo "wrote $OUT/$f.urdf"
done
