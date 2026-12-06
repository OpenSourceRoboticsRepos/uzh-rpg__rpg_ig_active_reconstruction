# CLAUDE.md

## What this is

`ig_active_reconstruction` (Isler, Sabzevari, Delmerico, Scaramuzza, ICRA 2016 "An Information Gain
Formulation for Active Volumetric 3D Reconstruction"; extended in AURO 2017): a modular ROS 1 framework
for next-best-view (NBV) planning. A view planner repeatedly (1) retrieves sensor data from a robot,
(2) asks a world representation (OctoMap with per-voxel IG bookkeeping) for the predicted information
gain of every candidate view by ray casting, (3) moves to the view with the best utility
(weighted sum of IGs minus weighted movement cost). Upstream tested on Ubuntu 14.04 / ROS Indigo.

## Packages (catkin)

- `movements/` – pose / movement description helpers (Eigen).
- `ig_active_reconstruction/` – ROS-independent core: `BasicViewPlanner` (main loop in
  `src/code_base/basic_view_planner.cpp`), `WeightedLinearUtility`, view space, `MaxCallsTerminationCriteria`.
- `ig_active_reconstruction_msgs/` – services/messages between modules.
- `ig_active_reconstruction_ros/` – ROS client/server wrappers; nodes `basic_view_planner`
  (stdin UI: `g` go, `p` pause, `s` stop, `q` quit; params `ig_names`, `ig_weights`, `cost_weight`,
  `max_calls`, `discard_visited`) and `simple_viewspace_module` (reads a view list text file).
- `ig_active_reconstruction_octomap/` – OctoMap world representation node; the IG formulations live
  in `src/code_base/ig/*.inl`: OcclusionAwareIg, UnobservedVoxelIg, RearSideVoxelIg, RearSideEntropyIg,
  ProximityCountIg, VasquezGomezAreaFactorIg, AverageEntropyIg. Publishes occupied voxels on
  `/world/occupied_cells_vis_array` after each inserted cloud (only if subscribed).
- `example/flying_gazebo_stereo_cam/` – Gazebo example: a static "flying" stereo camera teleported with
  `/gazebo/set_model_state` around the Stanford bunny (`model/world.sdf`), `stereo_image_proc` makes
  `/camera/points2`, view spaces `config/dome_{48,80,288,864}_views.txt`.

Services: `robot/{retrieve_data,move_to,movement_cost,current_view}`, `views/{space,add,delete}`,
`world/{information_gain,pcl_input,ig_list,map_metric}`.

## Build / run (native, upstream)

catkin workspace + `catkin build`; then `roslaunch flying_gazebo_stereo_cam robot_interface.launch`,
`flying_gazebo_stereo_cam.launch` (RViz), `ig_active_reconstruction_octomap octomap_world_representation.launch`,
`ig_active_reconstruction_ros basic_view_planner.launch` and type `g`. See the upstream wiki.

## Docker (replication)

- `Dockerfile` – ROS Noetic desktop-full + octomap, catkin build (`-std=c++14` via
  `CMAKE_CXX_FLAGS_RELEASE`, because upstream's `list(APPEND CMAKE_CXX_FLAGS ...)` breaks with a
  non-empty `CMAKE_CXX_FLAGS` and PCL 1.10 needs C++14). CPU only, software GL.
- `docker/demo.launch` – headless stack (gzserver, no RViz; `xacro` instead of removed `xacro.py`).
- `docker/run_demo.sh` – default CMD: for each IG in `$IGS` restarts the stack, starts the planner
  with that IG weight 1 (others 0, cost weight 0), feeds `g` on stdin, waits for
  "Termination criteria was fulfilled" (`MAX_CALLS` views), prints a coverage table and
  `[demo] RESULT: PASS|FAIL`. ROS master on 11300+ROS_DOMAIN_ID, Gazebo on 11345+ROS_DOMAIN_ID.
- `docker/eval_completeness.py` – surface coverage = fraction of bunny mesh vertices
  (scaled 0.735095, z > 2.5 cm) within 1.5 voxels of an occupied voxel, after every view.

```
docker build --progress=plain -t osrr/uzh-rpg__rpg_ig_active_reconstruction:demo .
docker run --rm --name osrr_igar -e ROS_DOMAIN_ID=266 -e MAX_CALLS=10 \
    -v $PWD/out:/results osrr/uzh-rpg__rpg_ig_active_reconstruction:demo
```
