#!/usr/bin/env bash
# Runs inside the project image (ci.yml): build the workspace, run our packages' tests and,
# with RUN_SIM=1, the headless simulation test.
set -eo pipefail   # no -u: the ROS setup files read unset variables
# shellcheck disable=SC1091   # the ROS, underlay and workspace setup files
source /opt/ros/jazzy/setup.bash
source /opt/underlay/install/setup.bash
source /home/ubuntu/.py3/bin/activate
export COLCON_DEFAULTS_FILE="$PWD/colcon_defaults.yaml"

colcon build --event-handlers console_cohesion-
source install/setup.bash
colcon test --packages-select go2_nav_adapter go2_vf_bringup --event-handlers console_cohesion-
colcon test-result --verbose

if [ "${RUN_SIM:-0}" = 1 ]; then
    colcon build --packages-select go2_vf_bringup --cmake-args -DCMAKE_BUILD_TYPE=Release -DGO2_VF_SIM_TESTS=ON
    source install/setup.bash
    colcon test --packages-select go2_vf_bringup --event-handlers console_direct+
    colcon test-result --verbose
fi
