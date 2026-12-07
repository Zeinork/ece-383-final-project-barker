#!/usr/bin/env bash
# Run from the Linux host or a host-networked ROS container.
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ros_setup="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
if [[ -f "$ros_setup" ]]; then
    set +u
    source "$ros_setup"
    set -u
fi
if [[ -n "${ROS_WORKSPACE:-}" ]]; then
    workspace_setup="$ROS_WORKSPACE/install/setup.bash"
    if [[ ! -f "$workspace_setup" ]]; then
        printf 'Missing workspace setup: %s\n' "$workspace_setup" >&2
        exit 1
    fi
    set +u
    source "$workspace_setup"
    set -u
fi
exec python3 -u "$script_dir/start_linux.py" "$@"
