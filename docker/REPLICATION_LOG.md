---
venue: ICRA
year: 2016
repo: uzh-rpg__rpg_ig_active_reconstruction
url: https://github.com/uzh-rpg/rpg_ig_active_reconstruction
commit: e1aa2cd
paper: An information gain formulation for active volumetric 3D reconstruction
languages: C++
ros: "ROS 1 Noetic (upstream: ROS Indigo)"
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/demo.launch, docker/run_demo.sh, docker/eval_completeness.py, docker/make_urdf.sh
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: bundled (Stanford bunny mesh + 48-view dome in example/flying_gazebo_stereo_cam)
demo: headless gzserver (Xvfb, software GL) flying stereo camera around the bunny; for each of 7 IG formulations + the paper's Combined VI the basic_view_planner selects 20 NBVs from the 48-view dome; surface coverage vs. GT mesh (d_reg 8 mm) after every view
run_command: docker build --progress=plain -t osrr/uzh-rpg__rpg_ig_active_reconstruction:demo . && docker run --rm --name osrr_igar -e ROS_DOMAIN_ID=266 -v $PWD/out:/results osrr/uzh-rpg__rpg_ig_active_reconstruction:demo
result: partial
result_detail: "bunny, 8 IG variants x 20 views (CPU, ~2.5 min each): final surface coverage (8 mm) OA 93.3, UV 93.3, RSV 92.9, RSE 93.1, PC 90.2, VG 90.6, AE(Kriegel) 90.7, Combined 93.1 %; paper cs_max 89 %, small differences between VIs as in paper Fig. 5c"
fixes: OctoMap 1.7.2 built from source (code uses pre-1.8 node API getChild/setValue; Noetic base has 1.9); C++14 via CMAKE_CXX_FLAGS_RELEASE (upstream list(APPEND CMAKE_CXX_FLAGS) breaks with non-empty flags, PCL 1.10 needs C++14); old un-prefixed xacro macros patched in a copy and pre-expanded to URDF (xacro.py gone); headless launch without RViz/GUI; Xvfb for gzserver camera rendering; robot_interface respawn (dies if /gazebo/get_model_state not yet up); planner stdin 'g' fed by script; added coverage evaluator
image_size: 4.72 GB
build_minutes: 4
work_minutes: 45
date: "2026-12-06"
---

## Summary

The ICRA 2016 NBV framework (OctoMap world representation with 7 volumetric-information (VI/IG)
formulations, BasicViewPlanner, Gazebo flying stereo camera example) builds on ROS Noetic in Docker
and runs headless and CPU-only. The default `docker run` reproduces the paper's simulation
experiment for the Stanford bunny (48 candidate views on a cylinder+half-sphere dome, 1 cm OctoMap,
visited views removed, 20 iterations per trial, surface coverage with registration distance 8 mm)
for every IG formulation plus the paper's "Combined" VI, and prints a coverage-vs-views table and
`[demo] RESULT: PASS`.

## Repository

- `ig_active_reconstruction` (core planner/utility/view space), `ig_active_reconstruction_msgs`,
  `ig_active_reconstruction_ros` (`basic_view_planner` with stdin UI, `simple_viewspace_module`),
  `ig_active_reconstruction_octomap` (world node; IGs in `src/code_base/ig/*.inl`), `movements`,
  `example/flying_gazebo_stereo_cam` (Gazebo world with bunny, stereo camera teleported via
  `/gazebo/set_model_state`, `stereo_image_proc` point clouds, dome view lists).
- No Dockerfile, no tests; upstream instructions are in the GitHub wiki (Ubuntu 14.04 / Indigo).

## Steps

1. Read README, launch files, planner/world nodes. Planner reads `g` from stdin; the world node
   publishes occupied voxels on `/world/occupied_cells_vis_array` after each inserted cloud (the
   `map_metric` service has no registered metric), so coverage is computed by an external evaluator.
2. Dockerfile on `osrf/ros:noetic-desktop-full` (Gazebo 11, gazebo_ros, stereo_image_proc, pcl_ros
   already present). catkin build -j3.
   - Build 1: `c++: fatal error: no input files` — upstream `list(APPEND CMAKE_CXX_FLAGS "-std=c++11 ${CMAKE_CXX_FLAGS}")`
     turns a non-empty CMAKE_CXX_FLAGS into a ';'-list. Fix: pass `-std=c++14 -w` via CMAKE_CXX_FLAGS_RELEASE.
   - Build 2: `'getChild' is not a member of 'octomap::OcTreeDataNode<float>'`, `AbstractOcTreeNode has no member setValue`
     — OctoMap >= 1.8 API change. Fix: build OctoMap v1.7.2 from source into /usr/local, `-Doctomap_DIR=/usr/local/share/octomap`.
   - Build 3 OK (~4 min, host load ~4).
3. Headless launch `docker/demo.launch` (gzserver only, no RViz). First run: xacro error
   `name 'm' is not defined` (pre-Jade un-prefixed `<macro>`/`<box_inertia>`; `xacro.py` removed) ->
   `docker/make_urdf.sh` patches a copy and pre-expands the URDF at image build time.
4. Second run: `robot_interface` threw "Couldn't get camera pose" (started before
   `/gazebo/get_model_state`) -> `respawn=true`; camera topics never published (gzserver needs an X
   display for OGRE sensors) -> Xvfb :99 + LIBGL_ALWAYS_SOFTWARE.
5. Quick test (OcclusionAwareIg, 4 views) worked: 44.7 -> 88.7 % coverage (15 mm tol). Fixed a hang
   at the end (stdin feeder `sleep` kept `wait` blocked), added 8 mm coverage (paper's d_reg) and the
   paper's Combined VI (AverageEntropy/Kriegel w=30 + RearSideEntropy w=1), default 20 views.
6. Full run: 8 configurations x 20 views, 21 min total (12:11-12:32), host load 13-26 (busy host).

## Result

Each configuration restarts the full stack (fresh map, camera at the spawn pose (0,-1,0.4) = view 1).
Excerpt (OcclusionAwareIg):

```
[demo] ===== OcclusionAwareIg =====
[demo] modules up after 10 s (point cloud received)
[eval] ground truth: 30026 surface points, bbox [-0.152 -0.165  0.028] .. [0.115 0.18  0.362]
[eval] OcclusionAwareIg view  1: coverage 32.4% (8 mm) 44.7% (15 mm)  object voxels 1342  total occupied 2042
[eval] OcclusionAwareIg view  2: coverage 56.0% (8 mm) 68.1% (15 mm)  object voxels 2449  total occupied 3210
[eval] OcclusionAwareIg view  3: coverage 65.0% (8 mm) 76.9% (15 mm)  object voxels 3005  total occupied 3809
[eval] OcclusionAwareIg view  4: coverage 76.9% (8 mm) 88.7% (15 mm)  object voxels 3524  total occupied 4337
[eval] OcclusionAwareIg view  5: coverage 88.4% (8 mm) 94.8% (15 mm)  object voxels 4105  total occupied 4932
[eval] OcclusionAwareIg view  6: coverage 90.2% (8 mm) 95.4% (15 mm)  object voxels 4348  total occupied 5191
```

Summary (surface coverage in %, d_reg = 8 mm to occupied voxel centres):

```
[demo] ===== summary: surface coverage [%] of the bunny vs. number of views (registration distance 8 mm, as in the paper) =====
views:                         1     2     3     4     5     6     7     8     9    10    11    12    13    14    15    16    17    18    19    20
OcclusionAwareIg            32.4  56.0  65.0  76.9  88.3  90.2  90.9  91.0  93.0  93.0  93.0  93.2  93.3  93.3  93.4  93.4  93.4  93.4  93.4  93.3
UnobservedVoxelIg           32.4  56.0  65.0  76.9  88.3  90.2  90.9  91.0  93.0  93.0  93.0  93.2  93.3  93.3  93.4  93.4  93.4  93.4  93.4  93.3
RearSideVoxelIg             32.4  56.0  57.7  81.0  84.5  84.9  85.1  85.1  89.0  90.2  90.8  91.0  90.7  91.0  90.8  90.8  90.8  92.8  92.9  92.9
RearSideEntropyIg           32.4  56.0  57.7  81.4  88.4  88.8  88.5  90.3  90.4  90.7  91.0  91.0  91.0  93.1  93.1  93.1  93.0  93.0  93.2  93.1
ProximityCountIg            32.4  54.9  61.5  69.1  73.6  79.0  88.9  89.3  89.5  89.8  90.5  90.4  90.1  90.0  89.8  90.3  90.4  90.4  90.2  90.2
VasquezGomezAreaFactorIg    32.4  54.9  73.0  73.3  87.6  88.4  88.9  88.7  89.2  89.3  89.2  89.3  89.2  89.2  89.1  89.1  89.1  90.2  90.5  90.6
AverageEntropyIg            32.4  56.0  75.4  83.7  84.7  90.4  90.3  90.3  90.0  89.2  89.4  89.4  89.4  89.5  89.5  89.5  89.7  89.7  89.8  90.7
Combined                    32.4  56.0  57.7  81.4  88.4  88.8  88.5  90.3  90.4  90.7  91.0  91.0  91.0  93.1  93.1  93.1  93.0  93.0  93.2  93.1
[demo] final coverage: OcclusionAwareIg=93.3%(20 views), UnobservedVoxelIg=93.3%(20 views), RearSideVoxelIg=92.9%(20 views), RearSideEntropyIg=93.1%(20 views), ProximityCountIg=90.2%(20 views), VasquezGomezAreaFactorIg=90.6%(20 views), AverageEntropyIg=90.7%(20 views), Combined=93.1%(20 views)
[demo] RESULT: PASS
```

Comparison with the paper (Fig. 5c, bunny, 20 iterations): the paper reports a maximal achievable
coverage of 0.89 for the bunny and only small differences between formulations, with Rear Side Voxel,
Proximity Count and Combined having "a slight advantage in coverage speed". Here all formulations
also converge to a similar plateau (90-93 %) within ~5-9 views; differences are small. Occlusion
Aware / Unobserved Voxel and Rear Side Entropy / Combined reach ~88 % after 5 views; Kriegel's
average entropy is fastest at view 3 (75 %) but plateaus lower (~90 %), Proximity Count is the slowest
here (79 % after 6 views) - so the ranking of the "slight advantages" is not the same as in the paper,
but the qualitative picture (all VIs converge, minor speed differences, our VIs reaching the highest
final coverage) matches. Absolute coverage is higher than the paper's 89 % mainly because our ground
truth excludes vertices below z = 2.5 cm (contact with the ground plane) and uses mesh vertices.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/uzh-rpg__rpg_ig_active_reconstruction.git
cd uzh-rpg__rpg_ig_active_reconstruction
docker build --progress=plain -t osrr/uzh-rpg__rpg_ig_active_reconstruction:demo .
docker run --rm --name osrr_igar -e ROS_DOMAIN_ID=266 -v $PWD/out:/results osrr/uzh-rpg__rpg_ig_active_reconstruction:demo
# subsets / shorter: -e IGS="OcclusionAwareIg Combined" -e MAX_CALLS=10 ; other view spaces: -e VIEWSPACE=dome_80_views.txt
```
Per-view CSVs (`<IG>.csv`: coverage_8mm, coverage_tol (15 mm), object/total occupied voxels) and
logs of every node are written to /results. Run logs: /data/ecervera/replication_scratch/uzh-rpg__rpg_ig_active_reconstruction/run_full.log, /data/ecervera/replication_scratch/uzh-rpg__rpg_ig_active_reconstruction/out_full/.

## Limitations / notes

- CPU only (GPU down on this host); Gazebo cameras rendered with Mesa llvmpipe under Xvfb, still
  fast enough (~2.5 min per 20-view trial). No GPU path needed.
- ROS 1 master on port 11566, Gazebo master on 11611 (inside the container).
- Only the bunny is bundled; the dragon and teapot models of the paper are not in the repo.
  Entropy-reduction and motion-cost plots (Fig. 5d/e) were not reproduced (no map-metric
  implementation in the code); the real-robot experiment needs hardware.
- OcclusionAware and UnobservedVoxel chose identical view sequences here; Combined chose the same
  views as RearSideEntropy (the weighted linear utility just sums raw IG values, and RSE's magnitude
  dominates 30 x average entropy), so the paper's weights do not balance the terms in this setup.
- The first view is the spawn pose, not a dome view. The planner's 3 s wall-clock wait after a move
  was sufficient on this host; stereo point clouds are not deterministic, so numbers vary slightly.
- No upstream files modified; everything is in untracked files.
- Reviewer note (result changed from success to partial): all eight information-gain formulations run in the simulated next-best-view loop and reach final coverage similar to the paper's bunny experiment. The paper's main result, however, is the comparison of the formulations (which ones gain surface fastest). Here the ordering by coverage speed differs from the paper's Fig. 5, and some formulations select identical view sequences, so the comparative claim was not reproduced. Only the bunny model with one seed was run.
