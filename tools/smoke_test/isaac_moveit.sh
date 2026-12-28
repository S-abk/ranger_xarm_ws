#!/bin/bash
# Smoke-test MoveIt in Isaac Sim: generate the arm-only USD (base welded to
# the world), start Isaac headless without sensors, control.launch.py and
# moveit.launch.py, run moveit_probe.py, shut it all down.
#
#   tools/smoke_test/isaac_moveit.sh
#
# Needs what isaac.sh needs. Isolation, logs and exit status are the same.

HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
WS=${WS:-$(cd "$HERE/../.." && pwd)}
LOG_DIR=${LOG_DIR:-$(mktemp -d -t ranger_xarm_smoke.XXXX)}

[ -x "$ISAACSIM_PYTHON_EXE" ] || { echo "set ISAACSIM_PYTHON_EXE to Isaac Sim's python"; exit 2; }
export ROS_DOMAIN_ID=${SMOKE_DOMAIN_ID:-42} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source "$WS/install/setup.bash" || { echo "build the workspace first: $WS/install"; exit 2; }
P=$(ros2 pkg prefix ranger_xarm_isaac)
USD=$LOG_DIR/usd/ranger_xarm.usd

GROUPS_UP=()
stop() {
  for g in "${GROUPS_UP[@]}"; do kill -INT -- -"$g" 2>/dev/null; done
  for _ in $(seq 1 10); do
    alive=; for g in "${GROUPS_UP[@]}"; do kill -0 -- -"$g" 2>/dev/null && alive=1; done
    [ -z "$alive" ] && break; sleep 1
  done
  for g in "${GROUPS_UP[@]}"; do kill -9 -- -"$g" 2>/dev/null; done
  GROUPS_UP=()
}
trap 'stop; ros2 daemon stop >/dev/null 2>&1' EXIT
fail_setup() { echo "FAIL  $1; tail of $2:"; tail -20 "$2"; echo "isaac moveit smoke test FAILED"; exit 2; }
# start LOG CMD...: run CMD in a process group of its own, so stop reaches its children
start() { local log=$1; shift; setsid "$@" > "$log" 2>&1 & GROUPS_UP+=($!); }

echo "=== isaac: generating the arm-only USD"
"$ISAACSIM_PYTHON_EXE" "$P/lib/ranger_xarm_isaac/urdf_to_usd.py" --force --output "$USD" \
    > "$LOG_DIR/urdf_to_usd.log" 2>&1 && [ -f "$USD" ] || fail_setup "USD generation" "$LOG_DIR/urdf_to_usd.log"

echo "=== isaac: isaac_bringup.py --headless --no-sensors"
start "$LOG_DIR/isaac.log" "$ISAACSIM_PYTHON_EXE" "$P/lib/ranger_xarm_isaac/isaac_bringup.py" \
    --headless --no-sensors --usd "$USD"
up=
for _ in $(seq 1 150); do
  timeout 5 ros2 topic echo --once /clock > /dev/null 2>&1 && { up=1; break; }
  kill -0 "${GROUPS_UP[0]}" 2>/dev/null || break
  sleep 1
done
[ -n "$up" ] || fail_setup "Isaac never published /clock" "$LOG_DIR/isaac.log"

echo "=== isaac: control.launch.py"
start "$LOG_DIR/control.log" ros2 launch ranger_xarm_isaac control.launch.py
up=
for _ in $(seq 1 60); do
  # both trajectory controllers: the arm's and the gripper's
  [ "$(ros2 control list_controllers 2>/dev/null | grep -c 'traj_controller .*active')" -ge 2 ] && { up=1; break; }
  kill -0 "${GROUPS_UP[1]}" 2>/dev/null || break
  sleep 1
done
[ -n "$up" ] || fail_setup "controllers never came up" "$LOG_DIR/control.log"

echo "=== isaac: moveit.launch.py"
start "$LOG_DIR/moveit.log" ros2 launch ranger_xarm_isaac moveit.launch.py

python3 "$HERE/moveit_probe.py"; rc=$?
stop
echo "logs: $LOG_DIR"
[ $rc -eq 0 ] && echo "isaac moveit smoke test PASSED" || echo "isaac moveit smoke test FAILED"
exit $rc
