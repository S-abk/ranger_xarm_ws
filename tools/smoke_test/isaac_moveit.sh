#!/bin/bash
# Smoke-test MoveIt in Isaac Sim: generate the USD, start Isaac headless
# without sensors, control.launch.py and moveit.launch.py, run
# moveit_probe.py, shut it all down.
#
#   tools/smoke_test/isaac_moveit.sh [arm|base|grasp|carry]    # default: all, in turn
#
# arm: base welded to the world. base: the wheeled robot, driven off its
# starting point first. grasp: as arm, but picks a block off a table
# (grasp_scene.usda), judged by the contact reports. carry: the same with the
# wheeled robot, which drives up to the table and off with the block.
#
# ISAAC_ARGS as for isaac.sh, e.g. ISAAC_ARGS="--gpu 1 --restrict-cuda".
#
# Needs what isaac.sh needs. Isolation, logs and exit status are the same.

HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
WS=${WS:-$(cd "$HERE/../.." && pwd)}
LOG_DIR=${LOG_DIR:-$(mktemp -d -t ranger_xarm_smoke.XXXX)}

[ -x "$ISAACSIM_PYTHON_EXE" ] || { echo "set ISAACSIM_PYTHON_EXE to Isaac Sim's python"; exit 2; }
export ROS_DOMAIN_ID=${SMOKE_DOMAIN_ID:-42} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source "$WS/install/setup.bash" || { echo "build the workspace first: $WS/install"; exit 2; }
P=$(ros2 pkg prefix ranger_xarm_isaac)
case "${1:-all}" in
  all) SCENARIOS="arm base grasp carry";;
  arm|base|grasp|carry) SCENARIOS=$1;;
  *) echo "usage: $0 [arm|base|grasp|carry]"; exit 2;;
esac

DAEMON_WAS_UP=
ros2 daemon status 2>/dev/null | grep -q "is running" && DAEMON_WAS_UP=1
# Split on spaces into arguments, without file-name expansion.
read -r -a ISAAC_ARGV <<< "$ISAAC_ARGS"
CONV_GPU=$(python3 -I "$P/lib/ranger_xarm_isaac/isaac_settings.py" converter-gpu-args "${ISAAC_ARGV[@]}") \
    || { echo "FAIL  ISAAC_ARGS refused (see above)"; exit 2; }
read -r -a CONV_GPU_ARGV <<< "$CONV_GPU"

GROUPS_UP=()
stop() {
  for g in "${GROUPS_UP[@]}"; do kill -INT -- -"$g" 2>/dev/null; done
  for i in $(seq 1 12); do
    # Isaac ignores SIGINT when a script starts it in the background.
    [ "$i" = 4 ] && for g in "${GROUPS_UP[@]}"; do kill -TERM -- -"$g" 2>/dev/null; done
    alive=; for g in "${GROUPS_UP[@]}"; do kill -0 -- -"$g" 2>/dev/null && alive=1; done
    [ -z "$alive" ] && break; sleep 1
  done
  for g in "${GROUPS_UP[@]}"; do kill -9 -- -"$g" 2>/dev/null; done
  GROUPS_UP=()
}
trap 'stop; [ -n "$DAEMON_WAS_UP" ] || ros2 daemon stop >/dev/null 2>&1' EXIT
fail_setup() { echo "FAIL  $1; tail of $2:"; tail -20 "$2"; echo "isaac moveit smoke test FAILED"; exit 2; }
# start LOG CMD...: run CMD in a process group of its own, so stop reaches its children
start() { local log=$1; shift; setsid "$@" > "$log" 2>&1 & GROUPS_UP+=($!); }

run_scenario() {
  local name=$1 log=$LOG_DIR/$1 drive=false xacro=() probe=() scene=() up
  [[ $name = base || $name = carry ]] && { drive=true; probe=(--base)
    xacro=(use_wheels:=true fix_base_to_world:=false wheels_command_interface:=velocity); }
  [[ $name = grasp || $name = carry ]] && { probe+=(--grasp); scene=(--scene "$HERE/grasp_scene.usda"); }
  mkdir -p "$log"

  echo "=== $name: generating the USD"
  "$ISAACSIM_PYTHON_EXE" "$P/lib/ranger_xarm_isaac/urdf_to_usd.py" "${CONV_GPU_ARGV[@]}" --force \
      --output "$log/usd/ranger_xarm.usd" "${xacro[@]}" > "$log/urdf_to_usd.log" 2>&1 \
      && [ -f "$log/usd/ranger_xarm.usd" ] || fail_setup "USD generation" "$log/urdf_to_usd.log"

  echo "=== $name: isaac_bringup.py --headless --no-sensors"
  start "$log/isaac.log" "$ISAACSIM_PYTHON_EXE" "$P/lib/ranger_xarm_isaac/isaac_bringup.py" \
      --headless --no-sensors --usd "$log/usd/ranger_xarm.usd" "${scene[@]}" "${ISAAC_ARGV[@]}"
  up=
  for _ in $(seq 1 150); do
    timeout 5 ros2 topic echo --once /clock > /dev/null 2>&1 && { up=1; break; }
    kill -0 "${GROUPS_UP[0]}" 2>/dev/null || break
    sleep 1
  done
  [ -n "$up" ] || fail_setup "Isaac never published /clock" "$log/isaac.log"

  echo "=== $name: control.launch.py and moveit.launch.py drive_base:=$drive"
  start "$log/control.log" ros2 launch ranger_xarm_isaac control.launch.py drive_base:=$drive
  # Controllers spawn one after another; wait for the last.
  local last=xarm_xarm_gripper_traj_controller
  [ $drive = true ] && last=ranger_wheel_controller
  up=
  for _ in $(seq 1 120); do
    ros2 control list_controllers 2>/dev/null | grep -q "$last .*active" && { up=1; break; }
    kill -0 "${GROUPS_UP[1]}" 2>/dev/null || break
    sleep 1
  done
  [ -n "$up" ] || fail_setup "controllers never came up" "$log/control.log"
  start "$log/moveit.log" ros2 launch ranger_xarm_isaac moveit.launch.py drive_base:=$drive

  python3 "$HERE/moveit_probe.py" "${probe[@]}" || rc=1
  stop
}

rc=0
for scenario in $SCENARIOS; do run_scenario "$scenario"; done
echo "logs: $LOG_DIR"
[ $rc -eq 0 ] && echo "isaac moveit smoke test PASSED" || echo "isaac moveit smoke test FAILED"
exit $rc
