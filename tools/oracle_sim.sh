#!/usr/bin/env bash
# Launch and inspect the local Fortress stack from the same ROS domain.
set -eo pipefail

workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-91}
export ROS_LOCALHOST_ONLY=1
export IGN_IP=127.0.0.1
export IGN_PARTITION="reference-arm-${UID}-${ROS_DOMAIN_ID}"

case "${1:-}" in
    start|stm32)
        mode=$1
        shift
        umask 077
        state_dir="${XDG_RUNTIME_DIR:-$HOME/.cache}/reference-arm"
        mkdir -p -- "$state_dir"
        exec 9>"$state_dir/sim-${ROS_DOMAIN_ID}.lock"
        if ! flock -n 9; then
            printf 'Fortress launch already running in ROS domain %s\n' "$ROS_DOMAIN_ID" >&2
            exit 1
        fi
        args=()
        if [[ $mode == stm32 ]]; then
            port=${STM32_JOY_PORT:-$HOME/.stm32-joystick/joy}
            if [[ ! -c $port ]]; then
                printf 'STM32 relay PTY unavailable at %s\n' "$port" >&2
                exit 1
            fi
            args=(teleop:=true "stm32_joy_port:=$port")
        fi
        exec ros2 launch robot_arm_bringup reference_arm_sim.launch.py "${args[@]}" "$@"
        ;;
    status)
        exec /usr/bin/python3 "$workspace/tools/oracle_sim_status.py"
        ;;
    *)
        printf 'Usage: bash tools/oracle_sim.sh {start|stm32|status} [launch arguments]\n' >&2
        exit 2
        ;;
esac
