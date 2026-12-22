# lightning-lm SLAM on the Kawasaki yako Livox Mid-360 bag (12_8)

Date: 2026-12-22 · `run_slam_offline` · config `config/default_yako_livox.yaml` · lidar type 5 (Livox Mid-360 PointCloud2, new)

Map produced by this run: [`data/yako_livox_map/`](../../data/yako_livox_map/)
(the `data/` folder is git-ignored, so the map files exist only on this machine)

## Result

All of the bag was processed: **7084 lidar scans**, i.e. the full 709 s
(first scan 1723173945.588, last 1723174653.886). The "called times : 2000" in
the timer summary of the log is only the number of samples the timer keeps,
not the number of scans.

- **269 keyframes**, trajectory length **128.1 m**; the robot ends 3.4 m from its
  start, the trajectory stays within -0.15..0.44 m in height (flat floor).
- **Loop closure** active: 16 keyframes had loop candidates, the last checks
  succeeded (`success: 3/4`). The optimized trajectory differs from the pure
  LIO trajectory by at most **3.2 cm** (2.1 cm at the end), i.e. the LIO drift
  over the loop was already small.
- **Global map: 569,801 points.** The built-in `DynamicPointFilter` removed
  10,827 of them (1.90 %) as moving objects before saving.
- **Run time per scan** (well below the 100 ms scan period):

  | Step | Mean | Median | 95 % |
  | :--- | ---: | ---: | ---: |
  | Preprocess (Mid-360 handler) | 0.70 ms | 0.60 ms | 1.17 ms |
  | Undistort | 1.58 ms | 1.42 ms | 2.37 ms |
  | Lidar match (ObsModel) | 3.43 ms | 3.13 ms | 6.28 ms |
  | Incremental mapping | 0.78 ms | 0.74 ms | 1.22 ms |
  | 2D occupancy (G2P5, per keyframe) | 2.86 ms | 2.71 ms | 4.15 ms |

  The whole bag took about 2 minutes (UI play speed 10).

- **Start-up**: `lidar_type 5` / `Using Livox Mid-360 Lidar (sensor_msgs::PointCloud2)`;
  IMU initialized with the accelerometer in g (`acc scale: 9.81`, mean
  `-0.044 -0.014 0.990`), gravity aligned to z-up. Only 3 warnings, all during
  IMU initialization (`No point, skip this scan!` / `sync package failed`).

### Trajectory (`traj_lio.txt` / `traj_opt.txt`)

![trajectory](trajectory.png)

Made with [`plot_traj.gp`](plot_traj.gp) (`gnuplot plot_traj.gp` in this folder). Top view: one loop of
~128 m around the warehouse, start (green) and end (red) 3.4 m apart. The loop-closure correction stays
below 0.35 cm until ~500 s and reaches at most 1.4 cm horizontally / 3.2 cm vertically, so the LIO
itself barely drifted. Height: from -0.15 m to +0.44 m (peak around 450-510 s) and back to ~0 m at the
end; not yet checked whether this is the floor or vertical drift. Speed: up to 0.8 m/s; flat stretches
are long gaps between keyframes (robot slow or standing).

### 2D grid map (`map.pgm`, 5 cm/pixel)

![2D grid map](map_2d.png)

The square warehouse loop with the shelving aisles is reproduced cleanly.

### Built-in 3D UI during the run

![lightning-lm UI](ui_screenshot.png)

Window "UI" (Pangolin): 3D map, frontend / backend trajectory, and plots of the
lidar localization confidence, IMU bias and velocity.

## Saved map files ([`data/yako_livox_map/`](../../data/yako_livox_map/))

| File | Contents |
| :--- | :--- |
| `global.pcd` | 3D point cloud map (569,801 points before the dynamic filter) |
| `0.pcd`, `1.pcd`, `index.txt` | the same map in tiles (used by `run_loc_offline` / `run_loc_online`), start pose as functional point |
| `map.pgm` + `map.yaml` | 2D occupancy grid, 1856 x 1744 px, 0.05 m/px (92.8 x 87.2 m), origin (-47.2, -57.6) |
| `traj_lio.txt` | LIO trajectory per keyframe (TUM: t x y z qx qy qz qw) |
| `traj_opt.txt` | trajectory after loop closure / pose graph optimization |

## Input data

- Bag: `~/datalogs/kawasaki/levox/12_8/ros2_bag` (ROS 2, sqlite3, 3.5 GB, 709 s),
  the same bag loc3d uses for its replay tests (map `set2`).
- Topics used: `/livox/lidar` (sensor_msgs/PointCloud2, 10 Hz, fields
  `x y z intensity tag line timestamp`, lines 0-3, timestamp = absolute ns,
  first point = header stamp) and `/livox/imu` (200 Hz). `/tf` and
  `/tf_static` in the bag are not used.
- Sensor: Livox Mid-360 with its built-in IMU, ~0.89 m above the floor,
  ~2.5 deg pitched (loc3d notes).

## How it was run

In the `ros2-humble-lightning-lm-env` image (container `ros2-humble-lightning-lm-run`,
same mounts as `docker/docker_run.sh`, `DISPLAY=:1`), with the package built
with `-DENABLE_3DGS=OFF`:

```bash
cd /ros2_map_ws/src/lightning-lm
ros2 run lightning run_slam_offline --config ./config/default_yako_livox.yaml \
  --input_bag /datalogs/kawasaki/levox/12_8/ros2_bag
```

From the host, the same with the scripts:

```bash
docker/docker_run.sh run_slam_offline --config ./config/default_yako_livox.yaml \
  --input_bag /datalogs/kawasaki/levox/12_8/ros2_bag
```

Full log: [`run_slam_offline.log.gz`](run_slam_offline.log.gz).

## Code and configuration used

- **New lidar type 5 `LIVOX_MID360`** (`src/core/lio/pointcloud_preprocess.{h,cc}`,
  `src/common/point_def.h`, `src/core/lio/laser_mapping.cc`,
  `src/core/localization/localization.cpp`): reads the Livox driver PointCloud2
  as faster-lio's `LidarType::LIVOX` (lidar_type 6 there). Drops lines
  >= `scan_line` and points flagged as noise in `tag`, applies
  `point_filter_num`, `blind` and the `roi` height window, point time =
  (timestamp - header stamp) in ms.
- **IMU outlier filter** (ported from faster-lio commit 450864e) is compiled in
  but **off** for this run (`IMU outlier filter: off`); the Mid-360 IMU data is
  clean.
- `config/default_yako_livox.yaml` (was an unchanged copy of `default.yaml`):

  | Setting | Value |
  | :--- | :--- |
  | `lidar_topic` / `imu_topic` | `/livox/lidar` / `/livox/imu` |
  | `livox_lidar_topic` | `/livox/unused` (CustomMsg path off) |
  | `lidar_type`, `scan_line`, `blind` | 5, 4, 0.5 m |
  | `point_filter_num`, `filter_size_scan/map` | 2, 0.3 m / 0.3 m |
  | `extrinsic_T` / `extrinsic_R` | `[-0.011, -0.02329, 0.04412]` / identity (Mid-360 built-in IMU, as faster-lio `mid360.yaml`) |
  | `align_gravity` | true |
  | `roi.height_min/max` | -1.5 / 6.0 m (lidar frame; floor at -0.89 m kept) |
  | `g2p5.floor_height`, `min/max_th_floor`, resolution | -0.89 m, 0.10 / 1.20 m, 0.05 m |
  | `system.map_path` | `./data/yako_livox_map/` |

## Known issues

1. **Exit code 250 after the map was saved.** After `map saved` and `done`, the
   program aborted while closing the 3D UI:
   `epoxy_get_proc_address: Couldn't find current GLX or EGL context`. All
   output had already been written. The UI ran with software OpenGL in the
   container (`libEGL warning: DRI2: failed to authenticate`), and its context
   was gone at shutdown. `system.with_ui: false` avoids it for runs without the
   UI.
2. **Map frame differs from loc3d's `set2`.** The map is gravity-aligned, but
   x points along the sensor's heading at the start of the bag, so it is not in
   the `set2` (or `maps/old`) frame.
3. **Offline tool only.** `run_slam_offline` shows the built-in UI and does not
   publish ROS topics; for RViz use `run_slam_online` while playing the bag with
   `ros2 bag play`.
