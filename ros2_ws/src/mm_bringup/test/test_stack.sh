#!/bin/bash
# test_stack.sh [scenario [real time factor]]: the whole stack on the test bed, without RViz. The robot drives to the
# scenario's goal, turns its panel upright and back, and drives to where it started; nothing may be touched. SEED: the
# test bed's seed (1). Exit code 0: all of it worked, and no process of the stack is left.
set -u
scenario=${1:-v2_open_yard_nav}
factor=${2:-${STACK_TEST_FACTOR:-1.0}}
export ROS_DOMAIN_ID=${STACK_TEST_DOMAIN_ID:-87}  # apart from a stack that is running
run=$(mktemp -d)
testbed=$(ros2 pkg prefix --share mujoco_site_testbed) || exit 1
arm_to=$(ros2 pkg prefix mm_bringup)/lib/mm_bringup/arm_to

say() { echo "[stack test] $*"; }

# The processes of this stack: they inherit the variable.
left() { grep -lsz "^STACK_TEST=$run$" /proc/[0-9]*/environ | cut -d/ -f3; }

stop() {
  kill "${client:-}" 2> /dev/null
  [ -n "$(left)" ] && kill -INT -- "-$stack" 2> /dev/null  # as Ctrl-C does: to all of them
  for _ in $(seq 30); do
    [ -z "$(left)" ] && return 0
    sleep 1
  done
  say "still running after 30 s:"
  left | xargs -r ps -o pid=,args= -p | cut -c1-150
  left | xargs -r kill -KILL
  return 1
}

finish() {
  local code=$?
  trap - EXIT INT TERM
  stop || code=1
  [ $code -ne 0 ] && [ -f "$run/log" ] && { say "the end of the log:"; tail -n 40 "$run/log"; }
  rm -rf "$run"
  say "$([ $code -eq 0 ] && echo passed || echo FAILED)"
  exit $code
}
trap finish EXIT
trap 'exit 1' INT TERM

fail() { say "$*"; exit 1; }

# The start (line 1) and the first goal (line 2) of the scenario, as poses.
poses=$(python3 - "$testbed/scenarios/catalog.yaml" "$scenario" << 'PYTHON'
import math
import sys

import yaml

catalog = yaml.safe_load(open(sys.argv[1]))
scenario = catalog.get('scenarios', catalog)[sys.argv[2]]
for x, y, yaw in (scenario['start'], scenario['goals'][0]):
    print(f'{{position: {{x: {x}, y: {y}}}, orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}}}')
PYTHON
) || fail "no scenario $scenario"

drive() {  # <name> <pose>
  local begin=$SECONDS
  timeout 600 ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: $2}}" > "$run/goal" 2>&1 &
  client=$!
  wait $client  # not in the foreground: there bash would handle a signal only after the goal
  grep -q "status: SUCCEEDED" "$run/goal" || fail "the robot did not reach $1: $(tail -n 3 "$run/goal" | tr '\n' ' ')"
  say "reached $1 after $((SECONDS - begin)) s"
}

arm() {  # <pose>
  "$arm_to" "$1" > "$run/arm" 2>&1 &
  client=$!
  wait $client || fail "arm_to $1: $(tail -n 2 "$run/arm")"
  say "arm at $1"
}

set -m  # a process group of its own, in which Ctrl-C works
STACK_TEST=$run ros2 launch mm_bringup stack.launch.py "scenario:=$scenario" "real_time_factor:=$factor" \
  "seed:=${SEED:-1}" "run_dir:=$run" rviz:=false > "$run/log" 2>&1 &
stack=$!
set +m

deadline=$((SECONDS + 120))
until timeout 10 ros2 service call /lifecycle_manager_navigation/is_active std_srvs/srv/Trigger 2> /dev/null |
  grep -q "success=True"; do
  [ $SECONDS -gt $deadline ] && fail "Nav2 is not active after 120 s"
  kill -0 $stack 2> /dev/null || fail "the launch ended"
  sleep 1
done
# An empty costmap would let the planner go through walls.
timeout 20 ros2 topic echo --once --full-length --qos-durability transient_local /global_costmap/costmap \
  nav_msgs/msg/OccupancyGrid --field data 2> /dev/null | grep -q 100 || fail "the global costmap is empty"
until grep -q "boxes, the floor" "$run/log"; do
  [ $SECONDS -gt $deadline ] && fail "MoveIt has no scene after 120 s"
  sleep 1
done
say "the stack is up"

drive "the goal" "$(sed -n 2p <<< "$poses")"
arm vertical_carry
arm carry
drive "the start" "$(sed -n 1p <<< "$poses")"
"$arm_to" nowhere 2>&1 | grep -q "there are: .*carry" || fail "arm_to takes a pose that does not exist"

stop || fail "the stack does not stop"
contacts=$(python3 -c "import json; print(json.load(open('$run/plant_truth.json'))['plant_contacts'])") || fail "no truth"
[ "$contacts" = 0 ] || fail "$contacts steps with a contact"
say "no contact"
