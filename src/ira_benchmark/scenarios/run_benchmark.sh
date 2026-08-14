#!/usr/bin/env bash
# Copyright 2026 Harshavardhan Sekar. Apache-2.0
#
# Run the full benchmark matrix: every scenario, in both baseline and adaptive
# mode, and emit results/comparison.md.
#
#   ./run_benchmark.sh                      # cleaning profile, all scenarios
#   ./run_benchmark.sh agriculture          # agriculture profile
#   ./run_benchmark.sh cleaning kidnapped   # a single scenario
#
# Each run is launched headless, the scenario's faults are injected on a timer,
# and the run is stopped after DURATION seconds.

set -uo pipefail

PROFILE="${1:-cleaning}"
ONLY="${2:-}"
DURATION="${DURATION:-180}"
REPEATS="${REPEATS:-1}"
RESULTS_DIR="${RESULTS_DIR:-$(pwd)/results}"

if [ "$PROFILE" = "agriculture" ]; then
  SCENARIOS=(nominal gnss_outage wheel_slip kidnapped blocked_lane compound)
else
  SCENARIOS=(nominal lidar_dropout kidnapped crowd moved_furniture sensor_degradation compound)
fi

if [ -n "$ONLY" ]; then
  SCENARIOS=("$ONLY")
fi

mkdir -p "$RESULTS_DIR"
echo "benchmark: profile=$PROFILE duration=${DURATION}s repeats=$REPEATS"
echo "scenarios: ${SCENARIOS[*]}"

for scenario in "${SCENARIOS[@]}"; do
  for mode in baseline adaptive; do
    for rep in $(seq 1 "$REPEATS"); do
      echo ""
      echo "=============================================================="
      echo " $scenario | $mode | repeat $rep/$REPEATS"
      echo "=============================================================="

      ros2 launch ira_bringup autonomy.launch.py \
        profile:="$PROFILE" mode:="$mode" rviz:=false \
        record_metrics:=true run_label:="$scenario" \
        results_dir:="$RESULTS_DIR" > "/tmp/ira_${scenario}_${mode}_${rep}.log" 2>&1 &
      LAUNCH_PID=$!

      sleep 8   # let the graph come up and the first map arrive

      if [ "$scenario" != "nominal" ]; then
        ros2 run ira_benchmark fault_injector --scenario "$scenario" \
          >> "/tmp/ira_${scenario}_${mode}_${rep}.log" 2>&1 &
        FAULT_PID=$!
      else
        FAULT_PID=""
      fi

      sleep "$DURATION"

      [ -n "$FAULT_PID" ] && kill "$FAULT_PID" 2>/dev/null
      # SIGINT so the metrics collector flushes its summary to disk.
      kill -INT "$LAUNCH_PID" 2>/dev/null
      wait "$LAUNCH_PID" 2>/dev/null
      sleep 3
    done
  done
done

echo ""
echo "building comparison report..."
ros2 run ira_benchmark compare_runs --results-dir "$RESULTS_DIR"
