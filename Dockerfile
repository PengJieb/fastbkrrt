# OSRR replication of FastBKRRT (ICRA 2021), a ROS 1 nav_core local planner plugin
# for Ackermann-steering vehicles (package sst_star_local_planner).
#
# Build:  docker build -t osrr/pengjieb__fastbkrrt:demo .
# Run:    docker run --rm -e NVIDIA_VISIBLE_DEVICES=void --name osrr_fastbkrrt osrr/pengjieb__fastbkrrt:demo
#   Part 1: headless benchmark of the FastBKRRT core on 4 synthetic 10x10 m costmaps (TRIALS=50 each)
#   Part 2: move_base with base_local_planner=sst_star_local_planner/SSTStarPlanner on a 20x20 m map,
#           a kinematic car (pure pursuit, playing the external tracker the plugin expects) follows the plans.
#   Env: TRIALS=<n>, SKIP_NAV=1 (benchmark only), ROS_MASTER_PORT=<port>.
# CPU only; no GPU needed.
FROM ros:noetic-ros-base-focal

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-noetic-navigation ros-noetic-tf2-geometry-msgs build-essential \
    && rm -rf /var/lib/apt/lists/*

COPY . /catkin_ws/src/fastbkrrt
RUN mv /catkin_ws/src/fastbkrrt/docker/bench /catkin_ws/src/fastbkrrt_bench \
    && cp /catkin_ws/src/fastbkrrt/docker/run_demo.sh /run_demo.sh \
    && cd /catkin_ws && . /opt/ros/noetic/setup.sh \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j3

CMD ["/run_demo.sh"]
