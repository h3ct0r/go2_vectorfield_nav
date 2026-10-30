# syntax=docker/dockerfile:1.7
# The development image of go2_vectorfield_nav: h3ct0rdcc/ros2_dev:jazzy-full (ROS 2 Jazzy,
# Nav2, RViz, the VNC desktop, MuJoCo) plus what the Go2 stack of unitree_firmware_rl needs,
# mirroring its docker/{ros,sim,ocs2}.Dockerfile without OCS2 (fw_advanced_controller) and
# Gazebo, but with qpOASES (fw_sport_controller):
#   /opt/onnxruntime         ONNX Runtime C++ (fw_rl_controller's policies)
#   /opt/unitree_robotics    unitree_sdk2 (hardware_unitree_sdk2, unitree_mujoco; its own CycloneDDS)
#   /opt/mujoco-<version>    the MuJoCo C library unitree_mujoco links
#   /opt/underlay            quadruped_ros2_control packages and qpOASES, unitree_mujoco (built), BIEVR-LIO
#   ~/.py3                   mujoco-lidar (the simulated lidars), on the base image's mujoco bindings
# and the rosdep dependencies of the workspace's package.xml files, so the container needs no
# network to build. Build it with ./dev.sh build after `vcs import src < go2_vf_nav.repos`
# (docker-bake.hcl, context = the repository; .dockerignore keeps the sources out).
#
# unitree_sdk2's lib dir is NOT on the global LD_LIBRARY_PATH: fw_rl.launch.py adds it per
# process (ros2_control_node, unitree_mujoco). Globally it would make rmw_cyclonedds_cpp
# (ROS_TRANSPORT=bridge) load the SDK's older libddsc and abort.
ARG BASE_IMAGE=h3ct0rdcc/ros2_dev:jazzy-full
FROM ${BASE_IMAGE}

ARG ORT_VERSION=1.23.2
# unitree_sdk2 main: no release tag yet carries include/unitree/dds_wrapper, which unitree_mujoco needs
ARG SDK2_COMMIT=63096d0ac0c5d2dec9d6e0c22cd5233410ca2f36
ARG MUJOCO_VERSION=3.3.6
ARG MUJOCO_LIDAR_VERSION=0.3.5
ARG BIEVR_COMMIT=2306022e341e98ce84244f92ba7d26f047b41dbc

LABEL org.opencontainers.image.source="https://github.com/h3ct0r/go2_vectorfield_nav" \
      org.opencontainers.image.description="ROS 2 Jazzy devcontainer: Unitree Go2 (unitree_mujoco, fw_rl_controller) with vector-field Nav2 navigation" \
      org.opencontainers.image.licenses="Apache-2.0"

USER root
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# --- system packages ----------------------------------------------------------------------
# ros2_control and the robot description (fw_bringup, hardware_unitree_sdk2), the firmware
# controllers' libraries, unitree_mujoco's GUI and Xvfb for headless runs, BIEVR-LIO's solvers
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro ros-jazzy-robot-state-publisher \
      ros-jazzy-joint-state-publisher ros-jazzy-joy ros-jazzy-backward-ros ros-jazzy-ament-cmake-gtest \
      libyaml-cpp-dev nlohmann-json3-dev libeigen3-dev libglfw3-dev libboost-program-options-dev libfmt-dev \
      xvfb xauth libgl1-mesa-dri libglx-mesa0 \
      libgoogle-glog-dev libtbb-dev libsuitesparse-dev liblapack-dev libblas-dev libmetis-dev ninja-build

# --- third-party libraries (slow, rarely change) --------------------------------------------
# ONNX Runtime C++ (fw_rl_controller/cmake/FindOnnxRuntime.cmake reads ONNXRUNTIME_ROOT)
RUN arch=$(uname -m | sed 's/x86_64/x64/') \
    && curl -fsSL --retry 5 "https://github.com/microsoft/onnxruntime/releases/download/v${ORT_VERSION}/onnxruntime-linux-${arch}-${ORT_VERSION}.tgz" \
       | tar -xz -C /opt \
    && ln -s "/opt/onnxruntime-linux-${arch}-${ORT_VERSION}" /opt/onnxruntime

# unitree_sdk2, as the firmware's docker/ros.Dockerfile installs it
RUN git clone -q https://github.com/unitreerobotics/unitree_sdk2.git /tmp/sdk2 \
    && git -C /tmp/sdk2 checkout -q "${SDK2_COMMIT}" \
    && cmake -S /tmp/sdk2 -B /tmp/sdk2/build -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics -DBUILD_EXAMPLES=OFF \
    && cmake --build /tmp/sdk2/build --target install -j"$(nproc)" \
    && rm -rf /tmp/sdk2

# The MuJoCo C library unitree_mujoco links
RUN curl -fsSL --retry 5 "https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO_VERSION}/mujoco-${MUJOCO_VERSION}-linux-$(uname -m).tar.gz" \
    | tar -xz -C /opt

# BIEVR-LIO (ethz-asl, BSD-3): lidar-inertial odometry for the Mid-360 / L1 (fw_bringup/launch/lio.launch.py).
# Ceres 2.2.0 from source with BIEVR's own script; the ROS 2 interface is built into the underlay below
RUN mkdir -p /opt/underlay/src \
    && git clone -q https://github.com/ethz-asl/BIEVR-LIO.git /opt/underlay/src/BIEVR-LIO \
    && git -C /opt/underlay/src/BIEVR-LIO checkout -q "${BIEVR_COMMIT}" \
    && /opt/underlay/src/BIEVR-LIO/docker/scripts/install_ceres.sh

# --- underlay: the firmware's upstream ROS 2 packages, pinned by its deps.repos ------------
# Without the image's colcon defaults (COLCON_HOME): their symlink-install would leave the
# install space pointing into the build directory removed below
RUN --mount=type=bind,source=src/unitree_firmware_rl/deps.repos,target=/tmp/deps.repos \
    cd /opt/underlay && vcs import src < /tmp/deps.repos \
    && source /opt/ros/jazzy/setup.bash \
    && export COLCON_DEFAULTS_FILE=/dev/null \
    && export CMAKE_PREFIX_PATH=/opt/unitree_robotics:${CMAKE_PREFIX_PATH:-} \
    && colcon build --merge-install --event-handlers console_cohesion- \
         --packages-up-to controller_common control_input_msgs go2_description hardware_unitree_sdk2 \
           keyboard_input joystick_input qpoases_colcon bievr_lio_ros2 \
         --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && rm -rf build log

# unitree_mujoco (C++) on the MuJoCo C library, and the flat 1 kHz scene fw_rl.launch.py uses by
# default (scene_fw.xml, as the firmware's docker/sim.Dockerfile writes it)
RUN cd /opt/underlay/src/unitree_mujoco/simulate && ln -sfn "/opt/mujoco-${MUJOCO_VERSION}" mujoco \
    && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=/opt/unitree_robotics \
    && cmake --build build --target unitree_mujoco -j"$(nproc)" \
    && printf '%s\n' '<mujoco model="go2 flat (fw)">' '  <include file="go2.xml"/>' '  <option timestep="0.001"/>' \
         '  <statistic center="0 0 0.1" extent="0.8"/>' \
         '  <visual><headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3" specular="0 0 0"/></visual>' \
         '  <worldbody>' '    <light pos="0 0 1.5" dir="0 0 -1" directional="true"/>' \
         '    <geom name="floor" size="0 0 0.05" type="plane" friction="1 1 1"/>' '  </worldbody>' '</mujoco>' \
         > /opt/underlay/src/unitree_mujoco/unitree_robots/go2/scene_fw.xml

# Every shell gets the underlay between ROS and the workspace overlay (the image's
# /etc/ros_dev.bashrc sources those two); the entrypoint's workspace overlay chains it too
RUN sed -i '\#^source "/opt/ros/${ROS_DISTRO}/setup.bash"$#a [ -f /opt/underlay/install/setup.bash ] \&\& source /opt/underlay/install/setup.bash' /etc/ros_dev.bashrc \
    && grep -q '/opt/underlay/install/setup.bash' /etc/ros_dev.bashrc

ENV ONNXRUNTIME_ROOT=/opt/onnxruntime \
    CMAKE_PREFIX_PATH=/opt/unitree_robotics \
    LD_LIBRARY_PATH=/opt/mujoco-${MUJOCO_VERSION}/lib:/opt/onnxruntime/lib \
    UNITREE_MUJOCO_DIR=/opt/underlay/src/unitree_mujoco/simulate/build

# --- the dev user's Python and the workspace's rosdep dependencies --------------------------
USER ubuntu
# The venv is ubuntu's. The mujoco bindings stay the base image's (they bundle their own
# library; the 3.3.x bindings reject the float32 rays mujoco-lidar casts), held with numpy
# where the base holds them so the ROS extensions keep working
RUN --mount=type=cache,target=/tmp/pip-cache,uid=1000,gid=1000 \
    /home/ubuntu/.py3/bin/python -c 'import mujoco, numpy; print(f"mujoco=={mujoco.__version__}\nnumpy=={numpy.__version__}")' > /tmp/constraint.txt \
    && PIP_CACHE_DIR=/tmp/pip-cache PIP_CONSTRAINT=/tmp/constraint.txt /home/ubuntu/.py3/bin/pip install \
         "mujoco-lidar==${MUJOCO_LIDAR_VERSION}" \
    && rm -f /tmp/constraint.txt

# rosdep for the workspace (only the package.xml files are in the build context) and the
# underlay sources, so the container builds offline. The skipped keys are the same as in
# scripts/post_create.sh: pip packages pinned above, the OCS2 layer of the ignored controllers,
# Gazebo plugins, and vectorfield's demo simulators
RUN --mount=type=bind,source=src,target=/tmp/src \
    --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    source /opt/ros/jazzy/setup.bash && source /opt/underlay/install/setup.bash \
    && sudo apt-get update \
    && rosdep install --from-paths /tmp/src /opt/underlay/src --ignore-src --rosdistro jazzy -y -r \
         --skip-keys "python3-mujoco-pip ocs2_legged_robot_ros ocs2_self_collision_visualization ocs2_ros_interfaces \
ocs2_sqp ocs2_ddp ocs2_core ocs2_robotic_tools ocs2_centroidal_model ocs2_pinocchio_interface ocs2_legged_robot \
ocs2_self_collision ocs2_oc ocs2_mpc ocs2_msgs qpoases_colcon gz_quadruped_hardware ros_gz_sim ros_gz_bridge \
ros_gz_interfaces gz_ros2_control nav2_minimal_tb3_sim nav2_minimal_tb4_sim nav2_loopback_sim \
catkin ocs2_sphere_approximation livox_ros_driver2 tf_conversions unitree_api unitree_go tf roscpp convex_plane_decomposition_ros convex_plane_decomposition_msgs"

WORKDIR /home/ubuntu/ros2_ws
