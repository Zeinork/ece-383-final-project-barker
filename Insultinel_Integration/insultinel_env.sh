# Load everything the Insultinel controller needs. Use in every terminal:
#   source /root/workspaces/Insultinel_Integration/insultinel_env.sh
source /opt/ros/jazzy/setup.bash
# Uncomment and edit if pymoveit2 lives in a workspace (step 1):
# source /root/workspaces/YOUR_WORKSPACE/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}     # keep the container's value, else 0
cd /root/workspaces/Insultinel_Integration
python3 -c "import rclpy, pymoveit2" 2>/dev/null \
  && echo "Insultinel env ready (ROS $ROS_DISTRO, domain $ROS_DOMAIN_ID)" \
  || echo "WARNING: rclpy or pymoveit2 not found; see step 1"
