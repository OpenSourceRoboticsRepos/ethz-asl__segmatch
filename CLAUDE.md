# CLAUDE.md

## What this is

ethz-asl/segmatch (now ethz-asl/segmap, HEAD 7b9b258): segment-based place recognition (SegMatch)
in 3D LiDAR point clouds, combined with the laser_slam pose-graph back-end into an online
single- and multi-robot SLAM system (Dube et al., "An online multi-robot SLAM system for 3D
LiDARs", IROS 2017). Later versions added learned segment descriptors (SegMap, TensorFlow 1.8,
`segmappy/`).

## Layout

- `segmatch/`: C++ library: dynamic voxel grid local map, incremental region-growing segmenters,
  descriptors (eigenvalue-based, ensemble of shape functions, CNN), kNN matcher with a feature
  distance threshold, geometric verification (incremental recognizer), gtests.
- `segmatch_ros/`: ROS wrapper (`SegMatchWorker`): segments the local map of each robot, matches
  against the target map of all robots, and outputs loop closures (`track_id_a/b`, `T_a_b`).
- `segmapper/`: the node. `number_of_robots` laser_slam workers (topics `/<prefix><i>/<cloud>`,
  frames `<prefix><i>/<odom|sensor>`), one `IncrementalEstimator` (GTSAM) shared by all robots;
  inter-robot loop closures remove the priors of the newly linked robots so that their
  trajectories end up in one frame. Launch/config: `segmapper/launch/kitti/`.
- `tf_graph_executor/`: TensorFlow C++ wrapper (CNN descriptors only). `segmappy/`: training.
- `dependencies.rosinstall`: laser_slam (unpinned), libpointmatcher, gtsam, `*_catkin` wrappers,
  tensorflow_ros_cpp.

## Build / run (Docker, replication)

```
docker build --progress=plain -t osrr/ethz-asl__segmatch:demo .
docker run --rm --cpus=6 --name osrr_segmatch -e ROS_DOMAIN_ID=1 -v <data>:/data osrr/ethz-asl__segmatch:demo
```

- `Dockerfile`: ROS Melodic (`ros:melodic-perception-bionic`); rosinstall without
  tensorflow_ros_cpp and pcl_catkin (stubs in `docker/stubs/`), laser_slam pinned to 4aabe54,
  logging-only `sed` patch in the cloned laser_slam printing every loop closure (tracks, times,
  relative pose).
- `docker/fetch_kitti_drive18.sh`: KITTI raw drive 0018 (= odometry seq. 05) Velodyne + OXTS by
  parallel HTTP range requests (~5.5 GB into a sparse zip).
- `docker/kitti_multirobot_bag.py`: cuts the sequence into `ROBOTS` parts, re-stamps them to start
  together, each robot in its own odometry frame; writes the bag and a GT CSV.
- `docker/segmatch_kitti_multirobot.launch`: headless upstream KITTI config with
  `number_of_robots`, per-robot topics and optional LiDAR-only odometry.
- `docker/record_trajectories.py`: keeps the last `nav_msgs/Path` of every robot.
- `docker/eval_multirobot.py`: loop closures vs GT, robot groups, ATE of the merged map, timings.
- `docker/run_demo.sh`: the whole demo; `docker/run_tests.sh`: segmatch gtests (`--user root`).

Env: `ROBOTS` (3), `USE_ODOM` (true = OXTS odometry prior, false = ICP only), `PLAY_RATE`,
`SETTLE_S`, `TRANS_TOL_M`, `ROT_TOL_DEG`, `PASS_MAX_ATE_M`. Outputs in
`<data>/out_<N>robots_odom-<USE_ODOM>/`.

## RA-L 2018 mode (incremental vs batch, `docker/run_ral2018.sh`)

Second paper on the same code: Dube, Gollub et al., "Incremental-Segment-Based Localization in 3-D
Point Clouds" (RA-L 2018). Claim: incremental voxel grid + region growing + partitioned/cached
geometric verification give the same localizations as the batch PCL pipeline at ~7-9x lower
per-step runtime (Table II). The default `docker run` still runs the IROS 2017 multi-robot demo;
the RA-L experiments are a second entry point:

```
docker run --rm --cpus=6 --name osrr_segmatch_ral -e ROS_DOMAIN_ID=1 -v <data>:/data \
    osrr/ethz-asl__segmatch:demo /segmap_docker/run_ral2018.sh
```

- `docker/segmatch_kitti_ral2018.launch`: single robot, `mode:=slam|localization` (upstream
  `kitti_loop_closure.yaml` / `kitti_localization.yaml`), `segmenter:=`/`recognizer:=` overrides
  (incremental = `IncrementalEuclideanDistance`/`Incremental`; batch =
  `SimpleEuclideanDistance`/`Simple`, i.e. pcl Euclidean clustering of the whole local map and pcl
  GeometricConsistencyGrouping), `bench_dir:=` for the Benchmarker per-step files.
- `EXPERIMENT=slam`: KITTI 05 (raw drive 0018, single-robot bag `kitti05_1robots.bag`), loop
  closures checked by `eval_multirobot.py`.
- `EXPERIMENT=localization`: KITTI 00 (raw drive 0027, `docker/fetch_kitti_drive27.sh`, ~8.8 GB).
  The upstream target map (`drive27_target_map.pcd`) is on the dead segmap_data server, so the
  target map is rebuilt: incremental SLAM run on the first `MAP_END_S` (333) s, exported with the
  `export_target_map` service and converted by `target_map_to_pcd.py`; then the rest of the drive
  (bag in the same ground-truth frame, `kitti_multirobot_bag.py --keep-frame`) localizes against it.
  The map run uses `odometry_only:=true` (no ICP factors, negligible loop-closure weight) so that
  the map stays in the OXTS frame. `record_localizations.py` logs every localization's
  correspondences (centroid offsets); `eval_localizations.py` checks them against ground truth.
- Single robot: segmapper only prefixes topics/frames with `na<i>/` when `number_of_robots > 1`,
  so the launch file sets `/na0/velodyne_points`, `na0/world`, `na0/velodyne` explicitly.
- The batch SLAM path (`SimpleEuclideanDistance`) has no segment-ID tracking / target-map
  association: its loop-closure count is not a fair baseline (use it for timings).
- `ral2018_compare.py`: Table II style comparison (voxel = `SM.UpdateLocalMap`, segmentation,
  recognition, others, total) with the paper's numbers, loop-closure / localization quality.
- Outputs in `<data>/ral2018/{slam,loc}_<method>/` and `<data>/ral2018/map_build/`.
- Env: `EXPERIMENT` (all), `METHODS` ("incremental batch"; also `partitioned`, `batchseg`),
  `PLAY_RATE`, `SETTLE_S`, `MAP_END_S`, `LOC_TOL_M` (3 m).
