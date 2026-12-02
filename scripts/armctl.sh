#!/usr/bin/env bash
# Simulation-only operator helper. No sudo, downloads, firmware flashing or real actuator backend.
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
cd "$ROOT"
usage() {
  cat <<'EOF'
Usage: bash scripts/armctl.sh COMMAND [OPTIONS]
  doctor [TTY]   Read-only environment, dependencies and graph diagnosis
  build          Build installed dependencies; no downloads or sudo
  start [TTY | --windows-com COM3] [--headless] [--modes]
                 Start headless Fortress with X/Y on joint_1/joint_2 and optional RViz
  console [--windows-com COM3] [--modes [--panel]]
                 Start the three-terminal console with X/Y on joint_1/joint_2 by default
  accept [--windows-com COM3]
                 Run the physical joystick acceptance in a guided window
  rearm          Request one joystick rearm after restoring the input link
  status         Inspect selected ROS graph and bounded feedback samples
  test           Existing structural and colcon tests (simulation only)
Stop the foreground simulation with Ctrl+C in its own terminal.
Environment: ROS_DOMAIN_ID (default 42), ROS_LOCALHOST_ONLY (default 1),
IGN_PARTITION (default arm-UID-domain). Use identical values in other terminals.
EOF
}
command="${1:-help}"
port=
windows_port=
headless=
paired=
panel=
if (( $# )); then shift; fi
case "$command" in
  help|-h|--help) usage; exit 0;;
  start|accept|console)
    while (( $# )); do
      case "$1" in
        --headless) headless=1;;
        --modes) paired=1;;
        --panel) panel=1;;
        --windows-com)
          [[ -z "$port$windows_port" && "${2:-}" =~ ^COM[1-9][0-9]{0,2}$ ]] || { usage >&2; exit 2; }
          windows_port="$2"; shift;;
        -*|"") usage >&2; exit 2;;
        *)
          [[ -z "$port$windows_port" ]] || { usage >&2; exit 2; }
          port="$1";;
      esac
      shift
    done;;
  doctor) (( $# <= 1 )) || { usage >&2; exit 2; }; port="${1:-}";;
  build|status|test|rearm) (( $# == 0 )) || { usage >&2; exit 2; };;
  *) usage >&2; exit 2;;
esac
if [[ -n "$panel" && ( "$command" != console || -z "$paired" ) ]]; then usage >&2; exit 2; fi
if [[ "$command" == accept ]]; then
  [[ -z "$port$paired" ]] || { usage >&2; exit 2; }
  windows_port="${windows_port:-COM3}"
  headless=1
  if [[ -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" ]]; then
    echo "Joystick acceptance needs a desktop display." >&2; exit 1
  fi
  python3 -c 'import tkinter' || { echo "Joystick acceptance needs Python Tk." >&2; exit 1; }
fi
if [[ "$command" == console ]]; then
  [[ -z "$port" ]] || { usage >&2; exit 2; }
  [[ -t 0 && -t 1 ]] || { echo "Operator console requires an interactive terminal." >&2; exit 1; }
  windows_port="${windows_port:-COM3}"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
if [[ ! "$ROS_DOMAIN_ID" =~ ^[0-9]{1,3}$ ]] || (( 10#$ROS_DOMAIN_ID > 101 )); then
  echo "Use a ROS_DOMAIN_ID from 0 to 101." >&2; exit 2
fi
export ROS_DOMAIN_ID="$((10#$ROS_DOMAIN_ID))"
export IGN_PARTITION="${IGN_PARTITION:-arm-${UID}-${ROS_DOMAIN_ID}}"
if [[ "$ROS_LOCALHOST_ONLY" == 1 ]]; then export IGN_IP="${IGN_IP:-127.0.0.1}"; fi
base=/opt/ros/humble/setup.bash
overlay="$ROOT/install/setup.bash"
if [[ ! -r "$base" ]]; then echo "Missing $base; see docs/ubuntu_setup.md." >&2; exit 1; fi
if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != humble ]]; then echo "Use a fresh Humble shell." >&2; exit 1; fi
source "$base"
if [[ "$command" != build && -r "$overlay" ]]; then source "$overlay"; fi
run_graph() { timeout 12s ros2 "$@"; }
check_packages() {
  local p missing=0
  for p in controller_manager controller_manager_msgs gz_ros2_control ros_gz_sim ros_gz_bridge joint_state_broadcaster joint_trajectory_controller; do
    if ! ros2 pkg prefix "$p"; then echo "MISSING: $p" >&2; missing=1; fi
  done
  if ! ros2 pkg prefix ros2controlcli; then echo "OPTIONAL CLI MISSING: ros2controlcli; use controller service directly."; fi
  if ! command -v ign >/dev/null; then echo "MISSING: ign" >&2; missing=1; fi
  return "$missing"
}
check_overlay() {
  local p prefix
  [[ -r "$overlay" ]] || { echo "Missing workspace overlay; build first." >&2; return 1; }
  for p in robot_arm_bringup robot_arm_control robot_arm_description robot_arm_teleop robot_arm_interfaces; do
    prefix="$(ros2 pkg prefix "$p")" || return 1
    case "$prefix" in "$ROOT/install"|"$ROOT/install/"*) ;; *) echo "Wrong overlay: $p -> $prefix" >&2; return 1;; esac
  done
}
check_port() {
  [[ -z "$port" ]] && return 0
  if [[ ! -c "$port" || ! -r "$port" || ! -w "$port" ]]; then
    echo "TTY missing or inaccessible: $port" >&2; return 1
  fi
  echo "TTY present and accessible (not opened): $port"
}
graph_status() {
  local nodes
  nodes="$(run_graph node list --no-daemon)" || return 1
  printf "Nodes:\n%s\n" "$nodes"
  if [[ -n "$nodes" ]]; then printf "%s\n" "$nodes" | sort | uniq -cd; fi
  run_graph topic list -t || true
  run_graph service list || true
  for t in /joint_states /clock /joy /stm32_joy; do run_graph topic info "$t" -v || true; done
  echo "Controller service (read-only):"
  run_graph service call /controller_manager/list_controllers controller_manager_msgs/srv/ListControllers "{}" || echo "Controller service unavailable or timed out."
  echo "Feedback samples (best-effort compatible):"
  run_graph topic echo /joint_states --once --qos-reliability best_effort || echo "No joint state received."
  run_graph topic echo /clock --once --qos-reliability best_effort || echo "No clock sample received; advancing time requires separate verification."
  run_graph topic echo /arm_trajectory_controller/controller_state --once --qos-reliability best_effort ||
    echo "No controller state received."
}
case "$command" in
  doctor)
    echo "Workspace: $ROOT"; git status --short; git log -1 --oneline; uname -m
    echo "ROS_DISTRO=$ROS_DISTRO ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY IGN_PARTITION=$IGN_PARTITION"
    failed=0; check_packages || failed=1; check_overlay || failed=1; check_port || failed=1
    if command -v ign >/dev/null; then timeout 10s ign gazebo --versions || failed=1; fi
    echo "Doctor checks local prerequisites, not physical hardware or motion."
    exit "$failed";;
  status) graph_status;;
  rearm)
    check_overlay
    echo "Keep all joystick buttons released until a fresh sample is accepted."
    exec python3 scripts/operator_session.py rearm;;
  build)
    MAKEFLAGS="${MAKEFLAGS:--j2 -l2}" colcon build --base-paths src --symlink-install \
      --executor sequential --event-handlers console_direct+;;
  test)
    check_overlay
    python3 -m unittest discover -s tests -v
    failed=0; colcon test --base-paths src --executor sequential --event-handlers console_direct+ || failed=1
    colcon test-result --verbose || failed=1; exit "$failed";;
  start|accept|console)
    check_packages >/dev/null; check_overlay; check_port
    if [[ -n "$windows_port" ]] && ! command -v powershell.exe >/dev/null; then
      echo "Windows COM mode requires WSL interop with powershell.exe." >&2; exit 1
    fi
    command -v flock >/dev/null || { echo "Missing flock (util-linux)." >&2; exit 1; }
    # Lock the selected ROS domain for this user; never kill other processes.
    lockdir="${XDG_RUNTIME_DIR:-$HOME/.cache}/robot-arm"
    umask 077; mkdir -p -- "$lockdir"
    exec 9>"$lockdir/domain-${ROS_DOMAIN_ID}.lock"
    flock -n 9 || { echo "Operator session already running for domain $ROS_DOMAIN_ID." >&2; exit 1; }
    nodes="$(run_graph node list --no-daemon)" || { echo "Graph discovery failed; refusing startup." >&2; exit 1; }
    if [[ -n "$nodes" ]]; then printf "Domain already has nodes; choose an unused domain or stop the old session:\n%s\n" "$nodes" >&2; exit 1; fi
    mkdir -p "$ROOT/log/operator/domain-$ROS_DOMAIN_ID"
    session="$(mktemp -d "$ROOT/log/operator/domain-$ROS_DOMAIN_ID/$(date +%Y%m%d-%H%M%S)-XXXXXX")"
    args=(start "$session")
    if [[ -n "$port" ]]; then args+=(--port "$port"); fi
    if [[ -n "$windows_port" ]]; then args+=(--windows-port "$windows_port"); fi
    if [[ -n "$headless" ]]; then args+=(--headless); fi
    if [[ "$command" == accept ]]; then args+=(--acceptance); fi
    if [[ -n "$paired" ]]; then args+=(--paired); fi
    if [[ -n "$panel" ]]; then args+=(--panel); fi
    if [[ "$command" == console ]]; then args+=(--console); fi
    echo "Simulation only; Ctrl+C to stop. Keep buttons released at startup."
    exec python3 scripts/operator_session.py "${args[@]}";;
esac
