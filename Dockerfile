# HPHS (IROS 2024) -- headless Gazebo exploration demo, CPU only, ROS 1 Noetic.
#
# Build:
#   docker build --progress=plain -t osrr/bit-lsj__hphs:demo .
# Run (default: HPHS in the bundled "maze" world, prints metrics and [demo] RESULT):
#   docker run --rm --name osrr_hphs -e ROS_DOMAIN_ID=230 osrr/bit-lsj__hphs:demo
# Options (environment variables):
#   WORLD=maze|office|indoor_1|indoor_2   bundled world (default maze)
#   METHOD=hphs|explore_lite              explorer (explore_lite = frontier baseline)
#   TIMEOUT=900                           max sim seconds before the run is stopped
#   NAVFN_TOL=1.5                         navfn default_tolerance (0.0 = upstream as launched)
#   ROS_DOMAIN_ID=N                       ROS master on 11300+N, Gazebo master on 11345+N
#   e.g. docker run --rm -e WORLD=office -e METHOD=explore_lite osrr/bit-lsj__hphs:demo
#
# Stack: upstream README (ROS Noetic + CMU autonomous_exploration_development_environment,
# noetic branch, pinned commit) + move_base + octomap_server. Gazebo runs as gzserver
# only (no GUI, no RViz, camera model not spawned), CPU ray lidar.
FROM osrf/ros:noetic-desktop-full

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-noetic-navigation ros-noetic-octomap-server ros-noetic-octomap-ros \
      ros-noetic-octomap-msgs ros-noetic-tf2-sensor-msgs ros-noetic-explore-lite \
      libusb-dev libbluetooth-dev python3-pip python3-opencv git ca-certificates \
    && pip3 install --no-cache-dir pyquaternion==0.9.9 \
    && rm -rf /var/lib/apt/lists/*

# CMU autonomous exploration development environment (simulation + local planner)
ARG AEDE_COMMIT=bf0cba7
RUN mkdir -p /ws/src && cd /tmp \
    && git clone -b noetic https://github.com/HongbiaoZ/autonomous_exploration_development_environment.git aede \
    && cd aede && git checkout ${AEDE_COMMIT} \
    && cp -r src/* /ws/src/ && rm -rf /ws/src/waypoint_rviz_plugin /ws/src/joystick_drivers/ps3joy \
    && rm -rf /tmp/aede

# Gazebo models referenced by indoor_1 / indoor_2 (maze/office need none)
RUN mkdir -p /root/.gazebo/models && cd /tmp \
    && git clone --depth 1 --filter=blob:none --no-checkout https://github.com/osrf/gazebo_models.git gm \
    && cd gm && git sparse-checkout init --cone && git sparse-checkout set arm_part brick_box_3x1x3 control_console create fountain \
         jersey_barrier kinect piston_rod_part turtlebot cardboard_box cube_20k dumpster \
         fire_hydrant hatchback hatchback_blue hatchback_red husky \
    && git read-tree -mu HEAD \
    && cp -r arm_part brick_box_3x1x3 control_console create fountain jersey_barrier kinect \
         piston_rod_part turtlebot cardboard_box cube_20k dumpster fire_hydrant hatchback \
         hatchback_blue hatchback_red husky /root/.gazebo/models/ \
    && rm -rf /tmp/gm
ENV GAZEBO_MODEL_DATABASE_URI=""

COPY . /ws/src/HPHS
RUN source /opt/ros/noetic/setup.bash && cd /ws \
    && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release 2>&1 | tail -n 30 \
    && test -x devel/lib/vehicle_simulator/vehicleSimulator \
    && test -x devel/lib/local_planner/localPlanner

RUN chmod +x /ws/src/HPHS/docker/*.sh /ws/src/HPHS/docker/*.py
WORKDIR /ws
ENTRYPOINT ["/ws/src/HPHS/docker/run_demo.sh"]
