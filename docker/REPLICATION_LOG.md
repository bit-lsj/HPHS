---
venue: IROS
year: 2024
repo: bit-lsj__HPHS
url: https://github.com/bit-lsj/HPHS
commit: 62914f8
paper: "HPHS: Hierarchical Planning based on Hybrid Frontier Sampling for Unknown Environments Exploration"
languages: Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/hphs_headless.launch, docker/move_base.launch, docker/metrics.py, docker/waypoint_bridge.py
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: bundled (4 Gazebo worlds) + downloaded Gazebo models from osrf/gazebo_models (sparse clone, ~20 MB)
demo: headless gzserver + CMU vehicle sim/local planner + octomap_server + move_base; HPHS explorer.py explores the bundled world until "no more frontiers"; metrics node prints time, path length, explored area; METHOD=explore_lite runs the explore_lite frontier baseline
run_command: docker build --progress=plain -t osrr/bit-lsj__hphs:demo . && docker run --rm --name osrr_hphs -e ROS_DOMAIN_ID=230 [-e WORLD=maze|office|indoor_1|indoor_2] [-e METHOD=hphs|explore_lite] osrr/bit-lsj__hphs:demo
result: success
result_detail: HPHS self-terminated in maze (139 m/135 s, 125 s), office (151 m/150 s, 130 s), indoor_1 (226 m/224 s, 209 s) close to paper (132/171, 136/168, 177/224 m/s); indoor_2 map complete at ~240 s/274 m (paper 198 m/208 s) but never terminates (unreachable frontier); explore_lite baseline less complete/slower
fixes: "dropped RViz and camera model, gzserver headless (own launch copy); NavfnROS default_tolerance 1.5 (upstream typo base_gocal_planner leaves navfn tolerance 0 -> robot stalled forever in maze); Gazebo models fetched by sparse clone (old git: --no-checkout + sparse-checkout init); CMU env pinned (bf0cba7), rviz plugin/ps3joy removed; ROS/Gazebo master ports per domain"
image_size: 4.7 GB
build_minutes: 2
work_minutes: 100
date: "2026-12-06"
---

## Summary

HPHS is a single rospy node (`scripts/explorer.py`) that runs on top of the CMU autonomous exploration development
environment (Gazebo vehicle simulator, terrain analysis, local planner), `octomap_server` (2-D projected map) and
`move_base` (global planner only). A CPU-only Noetic image builds the whole stack in ~2 minutes and runs the paper's
four Gazebo worlds headless (gzserver only). HPHS explored maze, office and indoor_1 to completion and stopped on its
own, with path lengths and times close to Table I of the paper. In indoor_2 the map was complete (789 m², paper
reports 800 m²) after about 240 s, but HPHS kept chasing one unreachable frontier and never reported the end, so the
demo stops it at the timeout. One upstream configuration bug had to be worked around: because of a typo in the launch
file, navfn runs with zero goal tolerance, and the robot stalled for good in the first maze run. The open-source
frontier baseline `explore_lite`, driven through the same CMU stack, explored more slowly, left areas unexplored in
maze and indoor_2, and in indoor_2 oscillated until the timeout. That ordering matches the paper's claim that HPHS
beats frontier-based exploration.

## Repository

- `scripts/explorer.py` (~900 lines): hybrid frontier sampling (gap / infinite / image frontiers from `/sensor_scan` and `/map`),
  frontier filtering, 3x3 subregion grid with ordering via `dtw.py` + permutations, heuristic frontier selection, goal sent to
  `move_base`; the 15th pose of `/move_base/NavfnROS/plan` is forwarded as `/way_point` to the CMU local planner.
- `launch/exploration.launch` (cmu_framework + octomap_server + move_base), `world/` (maze, office, indoor_1, indoor_2), `param/`.
- No Dockerfile and no tests. Dependency: HongbiaoZ/autonomous_exploration_development_environment (noetic branch).

## Steps

1. Read the README, launch files and explorer.py. Downloaded the arXiv PDF for Table I and Table II (scratch dir).
2. Dockerfile on `osrf/ros:noetic-desktop-full` (already present locally). Added navigation, octomap_server, tf2_sensor_msgs,
   explore_lite, python3-opencv and pyquaternion 0.9.9. Cloned the CMU env at bf0cba7 into `/ws/src` and dropped
   `waypoint_rviz_plugin` and `ps3joy`, which are not needed headless. Copied the repo in and ran `catkin_make -j3`.
3. First build failed while fetching the Gazebo models: `git clone --sparse` is not supported by focal's git 2.25.
   Switched to `--no-checkout` + `sparse-checkout init --cone/set` + `read-tree -mu HEAD`. The build then finished
   (catkin layer 70 s, load ~20).
4. `docker/hphs_headless.launch` is the same as `exploration.launch` but with `gui:=false headless:=true`, no RViz
   (upstream starts it unconditionally with respawn) and no camera model (it is unused and would need a GL context).
   `run_demo.sh` starts roscore on 11530 and Gazebo master on 11575, waits for move_base and `/map`, then runs
   `metrics.py` and `explorer.py`.
5. First maze run: the robot moved 40 m and then stood still for good. `/way_point` was fixed 3.4 m away behind a wall,
   and `/move_base/NavfnROS/plan` was empty. Probing the global costmap showed the chosen frontier inside the inflation
   radius of one stray obstacle cell. Upstream `move_base.launch` sets `base_gocal_planner` (typo), so move_base uses
   navfn (consistent with explorer.py subscribing to `NavfnROS/plan`). As a result, the `default_tolerance: 1.5` in
   `base_global_planner_params.yaml` (GlobalPlanner namespace) never applies, and navfn runs with tolerance 0.0.
   Fix: `docker/move_base.launch` (copy + `NavfnROS/default_tolerance`, env `NAVFN_TOL`, default 1.5; 0.0 = upstream).
6. Re-ran maze: HPHS finished by itself. Ran office, indoor_1 and indoor_2, then explore_lite (with
   `docker/waypoint_bridge.py`, which forwards the plan the same way as HPHS) on all four worlds. Added time and
   distance to reach 95% and 99% of the final area to `metrics.py`. Ran a second HPHS trial on all worlds
   (TIMEOUT=600). Trial 1 used an earlier run_demo.sh that printed PASS on timeout; it now prints
   `RESULT: PARTIAL` for a timeout.

## Result

All times are simulated seconds. Gazebo ran at about real time; host load average was 3 to 25 during the runs
(other replications were running in parallel). Path length is integrated from `/state_estimation`. Area is the known
cells of the octomap-projected `/map` × 0.01 m².

| World (paper area) | Run | Dist (m) | Time (s) | Known area (m²) | 99% area reached at | Ended |
|---|---|---|---|---|---|---|
| maze (700) | HPHS t1 | 139.3 | 135.2 | 729.7 | - | finished |
| maze | HPHS t2 | 148.7 | 125.4 | 728.8 | 116.7 s / 143.0 m | finished |
| maze | paper HPHS | 131.7±21.7 | 171.3±28.3 | rate 5.32 m²/m | | |
| maze | explore_lite | 97.5 | 308.9 | 599.9 (82% of HPHS) | 69.5 s / 76.0 m | stopped, area missed |
| office (650) | HPHS t1 | 151.1 | 150.3 | 586.9 | - | finished |
| office | HPHS t2 | 142.3 | 129.7 | 584.9 | 120.2 s / 132.8 m | finished |
| office | paper HPHS | 135.9±22.5 | 167.7±25.6 | | | |
| office | explore_lite | 234.7 | 401.4 | 584.1 | 128.8 s / 134.2 m | finished |
| indoor_1 (850) | HPHS t1 | 225.8 | 224.0 | 758.1 | - | finished |
| indoor_1 | HPHS t2 | 223.6 | 209.2 | 757.7 | 171.0 s / 182.7 m | finished |
| indoor_1 | paper HPHS | 176.9±24.7 | 223.9±32.7 | | | |
| indoor_1 | explore_lite | 180.6 | 445.8 | 753.6 | 183.4 s / 168.7 m | finished |
| indoor_2 (800) | HPHS t1 | 531.1 | 901 (timeout) | 789.0 | map saturated at ~242 s / ~273 m | not terminated |
| indoor_2 | HPHS t2 | 462.0 | 600 (timeout) | 788.9 | 240.1 s / 274.0 m | not terminated |
| indoor_2 | paper HPHS | 197.5±25.9 | 208.2±29.8 | | | |
| indoor_2 | explore_lite | 946.1 | 902 (timeout) | 545.9 (69%) | | oscillating, area missed |

For comparison, the paper's frontier-based baseline: maze 242 m/345 s, office 212 m/294 s, indoor_1 271 m/391 s,
indoor_2 299 m/406 s.

Excerpt (default run, maze):
```
[demo] world=maze method=hphs timeout=900s navfn_tolerance=1.5 ROS_MASTER_URI=http://localhost:11530 GAZEBO_MASTER_URI=http://localhost:11575
[demo] simulation stack up (gzserver, vehicleSimulator, localPlanner, octomap_server, move_base)
[metrics] progress t=30.7s dist=31.9m free_area=307.5m2 known_area=324.7m2 rate=10.19m2/m planner_iter=119.5ms
...
[metrics] FINAL t=135.2s dist=139.3m free_area=682.9m2 known_area=729.7m2 rate=5.24m2/m planner_iter=113.2ms
[demo] explorer status: finished (wall 139s, sim 135.2s)
no more frontiers, end exploration!
[demo] RESULT: PASS (hphs on maze, exploration finished)
```
With upstream navfn tolerance (first run, NAVFN_TOL=0.0 equivalent): `dist=40.0m known_area=357.8m2`, unchanged from t=61 s to t=151 s; the robot was stuck.

One HPHS iteration (frontier sampling to goal) took 108 to 128 ms on CPU in Python. The paper does not give a
comparable per-iteration number.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/bit-lsj__HPHS.git
cd bit-lsj__HPHS
docker build --progress=plain -t osrr/bit-lsj__hphs:demo .
docker run --rm --name osrr_hphs -e ROS_DOMAIN_ID=230 osrr/bit-lsj__hphs:demo                     # HPHS, maze
docker run --rm --name osrr_hphs -e ROS_DOMAIN_ID=230 -e WORLD=indoor_1 osrr/bit-lsj__hphs:demo
docker run --rm --name osrr_hphs -e ROS_DOMAIN_ID=230 -e WORLD=office -e METHOD=explore_lite osrr/bit-lsj__hphs:demo
# keep per-node logs: -v $PWD/out:/tmp/demo ; upstream navfn behaviour: -e NAVFN_TOL=0.0 ; cap: -e TIMEOUT=600
```

## Limitations / notes

- I ran 1 to 2 trials per world, against 10 in the paper. My area is the known cells of the 2-D octomap projection,
  not the paper's own measure. The paper's "exploration rate" is area / distance, and its completion figure uses a
  ground-truth floor area, which I did not compute.
- Distances in maze, office and indoor_1 are close to the paper. Times are a little lower, probably because the CMU
  local planner here runs at its default autonomy speed of 2 m/s; the paper does not give its simulation speed.
- indoor_2: the map saturates in about 240 s, but one frontier at (-31.8, 9.85) stays unreachable and HPHS has no
  blacklist for it, so it never prints "end exploration". This is a weakness of the method/code, not of the
  container. The demo reports this case as `RESULT: PARTIAL` at TIMEOUT.
- The navfn tolerance fix is needed for robust runs. Upstream as launched (tolerance 0) can stall forever; this
  happened in the first maze run.
- Baseline: explore_lite (ros-noetic-explore-lite, a greedy nearest-frontier explorer) stands in for the paper's
  "frontier based" method (cartographer frontier detection). I did not run TDLE or TARE. explore_lite parameters
  were chosen by me (progress_timeout 30 s, min_frontier_size 0.75 m, potential_scale 3).
- move_base's own TrajectoryPlanner logs "Could not transform the global plan" warnings; they do no harm because its
  cmd_vel is remapped away, as upstream intends.
- CPU only (the host GPU is down); no GPU is needed. Gazebo uses the CPU ray lidar.
