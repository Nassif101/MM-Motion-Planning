#!/bin/bash
# Spec 3 Task 6 (design 5.4): F2 + B5 through ROS beside the same cell and seed in process. From the host, at the
# repository root:
#   tools/plant/ros_crosscheck.sh OUT_ROOT [CELL:CONDITION ...] [-- EXTRA_OPTIONS]
# Default runs: the given condition on v2_open_yard_nav, v2_door_105_nav, v2_worker_crossing_nav and the perceived one
# on v2_open_yard_nav. Each run: plant_campaign in process into OUT_ROOT/CELL-CONDITION/inprocess, then the plant stack
# at a real-time factor of 0.05 with arm control and framework_node with the same options into .../ros (the bridge's
# plant_truth.json lands there too). Then the table (compare_ros_crosscheck.py).
set -euo pipefail
OUT=${1:?usage: ros_crosscheck.sh OUT_ROOT [CELL:CONDITION ...] [-- EXTRA_OPTIONS]}
shift
RUNS=()
while [[ $# -gt 0 && "$1" != "--" ]]; do RUNS+=("$1"); shift; done
[[ $# -gt 0 ]] && shift
EXTRA=("$@")
[[ ${#RUNS[@]} -gt 0 ]] || RUNS=(v2_open_yard_nav:given v2_door_105_nav:given v2_worker_crossing_nav:given v2_open_yard_nav:perceived)
CONTAINER=${CONTAINER:-mm-motion-planning-ma-robot-sim-1}
SEED=${SEED:-1}  # both paths; the bridge's start perturbation and noise take the same seed
WS=/workspaces/mm-motion-planning
RTF=${RTF:-0.05}
C() { docker exec "$CONTAINER" bash -lc "source /opt/ros/jazzy/setup.bash && cd $WS/ros2_ws && source install/setup.bash && $*"; }
# everything plant_stack.launch.py starts with arm control (as tools/plant_stack.py's PLANT_PROCESSES)
STACK='[p]lant_stack.launch.py|[p]lant_bridge|[r]obot_state_publisher|[s]tatic_transform_publisher|[r]os2_control_node|[c]ontrol_description|[c]ontroller_manager/spawner'
stop_stack() {  # '[x]yz': the pattern never matches the shell running it
  C "pkill -INT -f '[r]os2 launch mobile_manipulator_plant_ros' || true; for i in \$(seq 1 30); do pgrep -f '$STACK' >/dev/null || exit 0; sleep 1; done; pkill -TERM -f '$STACK' || true; for i in \$(seq 1 10); do pgrep -f '$STACK' >/dev/null || exit 0; sleep 1; done; exit 1" || echo "   WARNING: the plant stack did not stop"
}
trap stop_stack EXIT
for run in "${RUNS[@]}"; do
  cell=${run%%:*}; condition=${run##*:}
  opts="--scenario $cell --mode realistic --routes lattice --stop-check --seed $SEED ${EXTRA[*]:-}"
  [[ $condition == perceived ]] && opts="$opts --perception perceived --lidar --scan-decimation 100"
  dir="$OUT/$cell-$condition"
  mkdir -p "$dir"
  echo "== $cell ($condition): in process"
  C "ros2 run mobile_manipulator_campaign plant_campaign $opts --out $WS/$dir/inprocess" || echo "   in-process run failed"
  echo "== $cell ($condition): through ROS at a real-time factor of $RTF"
  stop_stack
  C "pkill -f '[c]ontrol_description' || true"
  docker exec -d "$CONTAINER" bash -lc "source /opt/ros/jazzy/setup.bash && cd $WS/ros2_ws && source install/setup.bash && ros2 launch mobile_manipulator_plant_ros plant_stack.launch.py cell:=$cell seed:=$SEED real_time_factor:=$RTF arm_control:=true run_dir:=$WS/$dir/ros > /tmp/mm_xcheck_stack.log 2>&1"
  if ! C "for i in \$(seq 1 90); do out=\$(RCUTILS_COLORIZED_OUTPUT=0 timeout 5 ros2 control list_controllers 2>/dev/null); echo \"\$out\" | grep -Eq '^arm_controller +[^ ]+ +active *\$' && echo \"\$out\" | grep -Eq '^arm_joint_state_broadcaster +[^ ]+ +active *\$' && exit 0; sleep 1; done; tail -20 /tmp/mm_xcheck_stack.log; exit 1"; then
    echo "   the arm controllers did not come up: skipping the ROS run"  # the review of Tasks 5-6, M9: the others go on
    stop_stack
    continue
  fi
  C "ros2 run mobile_manipulator_plant_ros framework_node $opts --out $WS/$dir/ros" || echo "   ROS run failed"
  stop_stack
  C "cp /tmp/mm_xcheck_stack.log $WS/$dir/ros/plant_stack.log" || true
done
python3 tools/plant/compare_ros_crosscheck.py "$OUT"
