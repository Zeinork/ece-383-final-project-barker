# Load everything the guard robot needs. In every new terminal:
#     source ~/guard_ws/guard_env.sh
# Edit the two lines marked EDIT once for your computer.

# EDIT: the workspace you ran Lab 6 from (has MoveIt, pymoveit2 and the Kinova model)
LAB6_WORKSPACE="/root/workspaces/intro-to-robotics-fall-2026-lab-06-calebpuc"
# EDIT: a number no other team in the lab uses (0-101); same in every terminal
export ROS_DOMAIN_ID=42

GUARD_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ -z "$ROS_DISTRO" ]; then
    for distro in jazzy humble iron rolling; do
        if [ -f "/opt/ros/$distro/setup.bash" ]; then source "/opt/ros/$distro/setup.bash"; break; fi
    done
fi
[ -n "$ROS_DISTRO" ] || { echo "guard_env: ROS 2 not found under /opt/ros"; return 1; }

if [ -f "$LAB6_WORKSPACE/install/setup.bash" ]; then
    source "$LAB6_WORKSPACE/install/setup.bash"
else
    echo "guard_env: set LAB6_WORKSPACE in $GUARD_WS/guard_env.sh (not found: $LAB6_WORKSPACE)"
fi

if [ -f "$GUARD_WS/install/setup.bash" ]; then
    source "$GUARD_WS/install/setup.bash"
    echo "guard_env: ROS $ROS_DISTRO, domain $ROS_DOMAIN_ID, guard_robot ready"
else
    echo "guard_env: not built yet. Run:  cd $GUARD_WS && colcon build --packages-select guard_robot --symlink-install"
    echo "           then source this file again."
fi
