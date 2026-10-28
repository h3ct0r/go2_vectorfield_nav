#!/usr/bin/env bash
# Runs in the container after it is created (devcontainer.json postCreateCommand), under
# `sh -c`, so everything is sourced here: imports the sources, resolves what the image does
# not already have, and builds the workspace. Safe to run again by hand.
# shellcheck disable=SC1090,SC1091   # the ROS and underlay setup files
set -eo pipefail   # no -u: ROS setup files read unset variables
cd /home/ubuntu/ros2_ws

# rosdep keys this workspace never installs: pip packages the image pins in the venv, the OCS2
# layer of the ignored controllers, Gazebo plugins, and vectorfield's demo simulators
SKIP_KEYS="python3-mujoco-pip ocs2_legged_robot_ros ocs2_self_collision_visualization ocs2_ros_interfaces \
ocs2_sqp ocs2_ddp ocs2_core ocs2_robotic_tools ocs2_centroidal_model ocs2_pinocchio_interface ocs2_legged_robot \
ocs2_self_collision ocs2_oc ocs2_mpc ocs2_msgs qpoases_colcon gz_quadruped_hardware ros_gz_sim ros_gz_bridge \
ros_gz_interfaces gz_ros2_control nav2_minimal_tb3_sim nav2_minimal_tb4_sim nav2_loopback_sim \
catkin ocs2_sphere_approximation livox_ros_driver2 tf_conversions unitree_api unitree_go tf roscpp convex_plane_decomposition_ros convex_plane_decomposition_msgs"

source "/opt/ros/${ROS_DISTRO}/setup.bash"
[ -f /opt/underlay/install/setup.bash ] && source /opt/underlay/install/setup.bash
[ -f /home/ubuntu/.py3/bin/activate ] && source /home/ubuntu/.py3/bin/activate

# The named volumes start out owned by root
sudo chown "$(id -u):$(id -g)" build install log

mkdir -p src
if [ -f go2_vf_nav.repos ]; then
    vcs import src < go2_vf_nav.repos --recursive --skip-existing
fi

# The image already carries the dependencies (docker/Dockerfile); this catches new ones
if sudo apt-get update; then
    rosdep install --from-paths src /opt/underlay/src --ignore-src --rosdistro "${ROS_DISTRO}" -y -r \
        --skip-keys "${SKIP_KEYS}" || echo "post_create.sh: rosdep left some keys unresolved (see above)" >&2
else
    echo "post_create.sh: no package index (offline?); building with what the image has" >&2
fi

# symlink-install, Release, ccache and the ignored packages come from colcon_defaults.yaml
colcon build
