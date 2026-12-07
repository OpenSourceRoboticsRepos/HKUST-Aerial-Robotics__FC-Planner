# CLAUDE.md

## What this is
FC-Planner (ICRA 2024, HKUST Aerial Robotics): skeleton-guided coverage planner for fast
aerial coverage of complex 3D structures. Input: a surface point cloud (.pcd) of the target.
Pipeline: Skeleton-based Space Decomposition (SSD, ROSA skeleton extraction) -> global
mapping -> skeleton-guided viewpoint generation (iterative pose updates) -> hierarchical
coverage planning (global subspace sequence + parallel local paths, both solved with the LKH
TSP solver via `system()`, then local 2-opt refinement) -> MINCO trajectory optimisation
(position, pitch, yaw) -> coverage evaluation with a pinhole camera model.

## Layout
- `FC-Planner/` catkin workspace (ROS 1 Noetic/Melodic), packages in `FC-Planner/src/`:
  - `rosa/` SSD (standalone node `rosa_exec`, scenes in `launch/`, clouds in `data/`)
  - `viewpoint_manager/` viewpoint generation (standalone nodes, skeleton or normal guidance)
  - `hierarchical_coverage_planner/` full planner node `hcplanner_exec` (`src/hcopp.cpp` is the
    entry: subscribes `/move_base_simple/goal` to start planning, `/initialpose` to "fly"
    the trajectory in RViz); scenes `launch/{mbs,christ,pipe}.launch`; data `data/*.pcd`, meshes;
    LKH sources in `solution/LKH`, TSP files written to `solution/{global,local}`, trajectory
    outputs to `solution/Traj/*.txt` (TrajInfo = sampled poses).
  - `plan_env`, `path_searching`, `active_perception`, `traj_utils`, `quadrotor_msgs` helpers.
- `FC-Planner/vis_tool/` (AirSim-based image capture/reconstruction, not used here).

## Build (native)
```
cd FC-Planner && catkin config -DCMAKE_BUILD_TYPE=Release && catkin build
cd src/hierarchical_coverage_planner/solution/LKH && make
```
Deps: PCL, Eigen, OMPL, OpenCV, cv_bridge, tf. No CGAL/Open3D.

## Run
`roslaunch hierarchical_coverage_planner mbs.launch`, then publish any PoseStamped on
`/move_base_simple/goal` (RViz "2D Nav Goal"). Results are printed by `[PathAnalyzer]`,
`[TrajAnalyzer]`, `[CoverageAnalyzer]` log lines. Nodes never exit on their own.

## Docker (replication)
- `Dockerfile` (ros:noetic-ros-base-focal, catkin build -j3, LKH rebuilt).
- `docker/run_demo.sh` (default CMD): starts roscore on `$ROS_MASTER_PORT` (default 11653),
  runs the rosa SSD demo on `$SSD_SCENES` (default `redbird`) and the full planner on
  `$SCENES` (default `mbs`; also `christ`, `pipe`), triggering via `rostopic pub`, waits for
  the coverage evaluation, kills the nodes, copies logs + `solution/Traj/*.txt` to `/out`, and
  prints `[demo] RESULT: PASS|FAIL`.
```
docker build --progress=plain -t osrr/hkust-aerial-robotics__fc-planner:demo .
docker run --rm --cpus=3 -e SCENES="mbs christ pipe" -v $PWD/out:/out osrr/hkust-aerial-robotics__fc-planner:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/hkust-aerial-robotics__fc-planner:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/hkust-aerial-robotics__fc-planner:demo osrr/hkust-aerial-robotics__fc-planner:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
