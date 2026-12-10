---
venue: ICRA
year: 2021
repo: PengJieb__fastbkrrt
url: https://github.com/PengJieb/fastbkrrt
commit: 8d3181d
paper: Towards an Online RRT-based Path Planning Algorithm for Ackermann-steering Vehicles
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/bench/ (fastbkrrt_bench.cpp, CMakeLists.txt, package.xml, rosconsole_quiet.config, nav/)
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: synthetic
demo: "FastBKRRT core benchmark on 4 synthetic costmaps (50 runs each) + move_base with the plugin driving a kinematic car through a wall gap"
run_command: docker build -t osrr/pengjieb__fastbkrrt:demo . && docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/pengjieb__fastbkrrt:demo
result: success
result_detail: "benchmark 200/200 collision-free paths at goal (10.7-18.3 ms mean with N=2000, slalom 337 ms with N=20000); move_base run reached goal 0.48 m off with 66 FastBKRRT local plans, 0 collisions"
fixes: no upstream test or launch (wrote a C++ benchmark harness and a move_base launch); plugin forwards cmd_vel from external /smart/cmd_vel2, so added a pure-pursuit kinematic car node; local costmap enlarged to 32x32 m because the local goal is hard-coded 300 global-plan poses ahead; added cost_values.h include in harness
image_size: 2.58 GB
build_minutes: 3
work_minutes: 25
date: "2026-12-09"
---

## Summary

FastBKRRT is a ROS 1 `nav_core::BaseLocalPlanner` plugin (named `sst_star_local_planner/SSTStarPlanner`,
because it was built on an SST implementation) that plans kinodynamic local paths for Ackermann vehicles with
circular-arc PTG expansions, adaptive step size and obstacle-aware expansion. The plugin builds cleanly on
ROS Noetic. The repo has no runnable example: the gtest is commented out and refers to an older RRT* API, and
the README only points to the teb_local_planner tutorials. So I added (1) a headless C++ benchmark that calls
the FastBKRRT core (`SSTStar::pathPlanning`) with the plugin's default parameters on synthetic costmaps, and
(2) a move_base integration run where the plugin plans online while a kinematic car follows its plans.
Both pass.

## Repository

- `src/sst_star.cpp`: FastBKRRT core (sampling, nearest neighbours, `Gen_Best_Node`/`Adaptive_Expand`,
  `Obs_Expand`, SST witness pruning). `src/param_trajectory_generator.cpp`: PTG arcs with collision checks.
  `src/sst_star_planner.cpp`: plugin glue.
- The plugin's `computeVelocityCommands()` does not compute a control. It plans a path to a local goal (global
  plan pose index 300, or the last pose), publishes it on `/lcplan`, and returns the twist received on
  `/smart/cmd_vel2`. An external tracker that is not in the repo is expected.
- 13 C++ files, about 1600 lines. No data, no NN.

## Steps

1. Read the sources. Catkin package with deps roscpp, costmap_2d, pluginlib, nav_core, base_local_planner,
   tf/tf2. All are provided by `ros-noetic-navigation`.
2. Dockerfile: `ros:noetic-ros-base-focal` + `ros-noetic-navigation`. `catkin_make` builds the upstream
   package unchanged, together with a replication package `fastbkrrt_bench` (copied from `docker/bench`).
3. First build failed in my harness only (`LETHAL_OBSTACLE is not a member of costmap_2d`). Fixed by adding
   `#include <costmap_2d/cost_values.h>`.
4. Benchmark: 10x10 m costmap at 0.05 m with lethal boxes, origin 0 (the core expects origin-relative
   coordinates). It checks every path pose against the costmap and the final pose against goal tolerance. With
   the plugin default N=2000, the slalom scenario (two staggered walls) failed 20/20. With N=20000 it
   succeeded 20/20, so the slalom uses N=20000 and the other scenarios keep the default.
5. move_base integration, first try: every cycle logged `Goal point chosen (11.18, 9.04) is NOT in the FREE SPACE`.
   The local goal is hard-coded 300 global-plan poses ahead (~15 m), which fell outside my 10x10 m rolling
   local costmap. Enlarging the local costmap to 32x32 m fixed it. Python output was buffered; fixed with
   PYTHONUNBUFFERED.
6. Full run (host load ~7-8, `--cpus=3`): 65 s in total.

## Result

```
sst_star_local_planner /catkin_ws/src/fastbkrrt/sst_star_planner_plugin.xml
[bench] open_field     start=(1.0,5.0,0.00) goal=(9.0,5.0) obstacles=0 | success 50/50, collision-free&at-goal 50/50, mean time 17.3 ms (max 46.9), mean path 8.12 m, mean goal err 0.148 m, N=2000, turning radius p5/median 0.63/6.63 m
[bench] lateral_goal   start=(2.0,2.0,0.00) goal=(3.0,8.0) obstacles=0 | success 50/50, collision-free&at-goal 50/50, mean time 10.7 ms (max 17.7), mean path 6.65 m, mean goal err 0.156 m, N=2000, turning radius p5/median 0.56/4.84 m
[bench] wall_with_gap  start=(1.0,5.0,0.00) goal=(9.0,5.0) obstacles=2 | success 50/50, collision-free&at-goal 50/50, mean time 18.3 ms (max 45.4), mean path 8.19 m, mean goal err 0.156 m, N=2000, turning radius p5/median 0.57/5.62 m
[bench] slalom         start=(1.0,2.0,0.00) goal=(9.0,8.0) obstacles=2 | success 50/50, collision-free&at-goal 50/50, mean time 337.3 ms (max 659.4), mean path 19.50 m, mean goal err 0.150 m, N=20000, turning radius p5/median 0.20/1.28 m
[bench] overall: 200/200 found, 200/200 valid (100.0%)
[bench] RESULT: PASS
[nav] goal sent: (17.0, 15.0) from (3.0, 5.0)
[nav] pose (11.19, 9.81, 0.61), local plans received: 35        <- passing through the gap (wall x 11-11.5, gap y 9-11)
[nav] final pose (16.70, 14.62), distance to goal 0.48 m, FastBKRRT local plans: 66, min turning radius commanded 0.97 m, steps in collision 0
[demo] NAV RESULT: PASS
[demo] local plans found by FastBKRRT in move_base: 66, planner failures: 2
[demo] RESULT: PASS
```

## How to reproduce

```
git clone https://github.com/PengJieb/fastbkrrt.git
cd fastbkrrt
docker build -t osrr/pengjieb__fastbkrrt:demo .
docker run --rm osrr/pengjieb__fastbkrrt:demo
# options: -e TRIALS=<n>  -e SKIP_NAV=1  -e FBK_N=<iterations>  -e ROS_MASTER_PORT=<port>
```

## Limitations / notes

- The paper's experiments (simulation/real vehicle, comparisons with RRT/SST/other planners) are not
  reproduced numerically: the repo has no benchmark scripts, maps or baselines. The demo shows that the
  method plans collision-free, curvature-bounded paths online, in tens of ms for local problems.
- The plugin needs an external path tracker (`/smart/cmd_vel2`). My `nav_check.py` stands in with pure
  pursuit on a kinematic bicycle model, with no physics simulator (no Stage/Gazebo).
- `min_radius` is not a hard bound: PTG max_alpha = 2*atan(10/min_radius) allows radii down to
  min_radius/10, and the benchmark sees p5 radii of 0.2-0.6 m with min_radius=2.0. `c_PTG_gen` takes yaw from
  `Quaternion::getAngle()`, which is unsigned, so negative headings are likely mishandled. Sampling covers
  only the costmap extent starting at its origin.
- The default N=2000 iterations is not enough for the two-wall slalom. It needed N=20000.
- No GPU used. CPU-only by design.
