# Lightning-LM: quick start (Docker, local GUI, RViz)

[Quick start](./README.md) | [Full English README](./README_EN.md) | [中文](./README_CN.md)

Lightning-LM is a 3D LiDAR SLAM and localization system (AA-FasterLIO front end, loop closure, 2D grid map, map tiles, smooth localization). This README explains how to build it in Docker and run it on recorded bags, with the **built-in 3D UI** (Pangolin) or with **RViz 2**. The algorithm itself is described in [README_EN.md](./README_EN.md).

What this fork adds on top of upstream:

| Addition | Where |
| :--- | :--- |
| Docker image + scripts (source mounted at runtime, non-root user, persistent or throw-away container) | [`docker/`](./docker/README.md) |
| Lidar type 5: Livox Mid-360 `sensor_msgs/PointCloud2` (`x y z intensity tag line timestamp`) | `src/core/lio/pointcloud_preprocess.{h,cc}` |
| IMU outlier filter for corrupted IMU drivers (`fasterlio.imu_outlier_*`, off by default) | `src/core/lio/laser_mapping.{h,cc}` |
| Configs for the Kawasaki yako site: Livox Mid-360 and tugbot2 Velodyne VLP-16 | `config/default_yako_livox.yaml`, `config/default_yako16.yaml` |
| RViz config and helper for online localization | `config/rviz/lightning_loc.rviz`, `scripts/loc_rviz_demo.sh` |
| Test result on the yako Mid-360 bag | [`results/yako_livox_12_8_20261222/result.md`](./results/yako_livox_12_8_20261222/result.md) |
| Map timestamp folders (`<map_path>/<MM-DD-HH-MM>/` + `latest`) | `src/core/system/slam.cc`, `src/core/localization/localization.cpp` |
| Notes: dynamic object removal, keyframes, map resolution | [`doc/map_building_and_dynamic_removal.md`](./doc/map_building_and_dynamic_removal.md), [`src/core/maps/README.md`](./src/core/maps/README.md) |
| Notes: the `miao` graph optimization library (loop closure, localization smoothing) | [`src/core/miao/README.md`](./src/core/miao/README.md) |

---

## 1. Build

Requirements on the host: Docker, an X11 desktop (for the UI / RViz). Everything else is in the image.

```bash
cd lightning-lm
docker/docker_build.sh                  # image ros2-humble-lightning-lm-env (ROS 2 Humble, ~10 min)
docker/docker_run.sh --build            # compile the mounted package, then a shell in the container
```

The build result is kept on the host in `docker/tmp/ws/{build,install,log}`, so later builds only recompile what changed. The 3DGS module needs CUDA / LibTorch / TensorRT, which are not in the image; the scripts build with `-DENABLE_3DGS=OFF`.

Inside the container (`/ros2_map_ws`), rebuild by hand after code changes:

```bash
colcon build --packages-select lightning --cmake-args -DCMAKE_BUILD_TYPE=Release -DENABLE_3DGS=OFF
source install/setup.bash
```

Container overview (details in [`docker/README.md`](./docker/README.md)):

| Command (on the host) | What it does |
| :--- | :--- |
| `docker/docker_run.sh` | throw-away container `ros2-humble-lightning-lm-run`, shell, no build |
| `docker/docker_run.sh --build` | build, then shell |
| `docker/docker_run.sh <exe> [args]` | `ros2 run lightning <exe> [args]` from the package folder, then shell |
| `docker/docker_run.sh --build <exe> [args]` | build first, then as above |
| `docker exec -it ros2-humble-lightning-lm-run /entrypoint.sh bash` | another shell in the running container |
| `docker/container_run.sh`, `login.sh`, `start_container.sh`, `stop_container.sh`, `stop_delete_container.sh` | persistent container `ros2-humble-lightning-lm-cont` |

Mounts: the package at `/ros2_map_ws/src/lightning-lm`, `~/datalogs` at `/datalogs` (`LIGHTNING_DATALOGS` for another folder), X11 for the GUIs.

## 2. Data and configuration

Lightning-LM reads **ROS 2 bags** (sqlite3 `.db3`). ROS 1 bags must be converted first:

```bash
# on the host (needs the Python package rosbags: pip install rosbags);
# in the container first run: pip install --user rosbags
python3 scripts/ros1_to_ros2_bag.py input.bag output_ros2_bag [--topics /imu/data /omni_points]
```

Choose the config for your sensor (all in `config/`):

| Config | Sensor / data | `lidar_type` |
| :--- | :--- | :---: |
| `default_yako_livox.yaml` | Livox Mid-360 PointCloud2 + built-in IMU (yako site, e.g. `kawasaki/levox/12_8/ros2_bag`) | 5 |
| `default_yako16.yaml` | tugbot2 Velodyne VLP-16 `/omni_points` + `/imu/data` (IMU upside down, corrupted samples filtered) | 2 |
| `default_livox.yaml`, `default.yaml` | Livox `CustomMsg` (`livox_ros_driver2`) | 1 |
| `default_nclt.yaml`, `default_utbm.yaml` | Velodyne datasets | 2 |
| `default_vbr.yaml` | Ouster | 3 |
| `default_robosense.yaml` | RoboSense | 4 |

`lidar_type`: 1 Livox CustomMsg, 2 Velodyne, 3 Ouster, 4 RoboSense, 5 Livox Mid-360 PointCloud2. The most important keys of a new config are `common.lidar_topic` / `imu_topic`, `fasterlio.lidar_type`, `scan_line`, `blind`, `extrinsic_T/R` (LiDAR pose in the IMU frame), `roi.height_min/max` (in the LiDAR frame) and `system.map_path` (where maps are saved and loaded).

## 3. Mapping with the built-in UI (tested)

Offline mapping reads the bag directly, as fast as the computer allows, and shows the **built-in 3D UI** (a window titled "UI") when `system.with_ui: true`:

```bash
# from the host
docker/docker_run.sh run_slam_offline --config ./config/default_yako_livox.yaml \
  --input_bag /datalogs/kawasaki/levox/12_8/ros2_bag

# or inside the container, from /ros2_map_ws/src/lightning-lm
ros2 run lightning run_slam_offline --config ./config/default_yako_livox.yaml \
  --input_bag /datalogs/kawasaki/levox/12_8/ros2_bag
```

UI controls (left panel): `Follow` the robot, draw frontend / backend trajectory, `Reset 3D View`, `Step` (with `system.step_on_kf: true`), `Play speed`, point `intensity`. The right panels plot the lidar localization confidence, IMU bias and velocity. With `system.with_2dui: true` a second window shows the 2D grid map while it is built.

At the end the map is saved into a **new sub-folder named after the start time of the run** (month-day-hour-min) inside `system.map_path` (or `--map_path <dir>`), and a `latest` link points to the newest map:

```
data/yako_livox_map/
├── 12-22-17-17/        # run started on 22 Dec at 17:17
├── 12-22-18-05/
└── latest -> 12-22-18-05
```

Localization with the same config finds the map by itself: when `system.map_path` holds no map, it uses `<map_path>/latest/`; to localize on an older map, set `system.map_path` to its folder (e.g. `./data/yako_livox_map/12-22-17-17/`). `system.map_timestamp_folder: false` restores the old behavior (save directly into `map_path`, replacing it). Files in each map folder:

| File | Contents |
| :--- | :--- |
| `global.pcd` | 3D point cloud map (dynamic objects removed) |
| `0.pcd`, `1.pcd`, ..., `index.txt` | map tiles, used by localization |
| `map.pgm` + `map.yaml` | 2D occupancy grid (ROS map_server format) if `system.with_g2p5: true` |
| `traj_lio.txt`, `traj_opt.txt` | keyframe trajectory (TUM) before / after loop closure |

Example run (yako Mid-360 bag, 709 s processed in ~2 min): [`results/yako_livox_12_8_20261222/result.md`](./results/yako_livox_12_8_20261222/result.md).

![built-in UI](results/yako_livox_12_8_20261222/ui_screenshot.png)

### Online mapping (live sensor or `ros2 bag play`) (tested)

`run_slam_online` subscribes to the topics of the config and runs in real time:

```bash
# terminal 1 (container)
ros2 run lightning run_slam_online --config ./config/default_yako_livox.yaml
# terminal 2 (docker exec ... bash): play the bag, only the sensor topics
ros2 bag play /datalogs/kawasaki/levox/12_8/ros2_bag --topics /livox/lidar /livox/imu
# terminal 3: save the map when done -> ./data/new_map/<MM-DD-HH-MM>/ (map_id = folder name under
# ./data/, timestamp = start of run_slam_online; saving again in the same run overwrites it)
ros2 service call /lightning/save_map lightning/srv/SaveMap "{map_id: new_map}"
```

To localize on that map later, set `system.map_path: ./data/new_map/` in the config (the newest map via `latest/` is used).

## 4. Localization with the built-in UI

Localization loads the map from `system.map_path` of the config and starts at the map origin (the place where mapping started). `run_loc_online` is tested (see the RViz section); `run_loc_offline` uses the same code but was not run in this setup:

```bash
# offline, from a bag
ros2 run lightning run_loc_offline --config ./config/default_yako_livox.yaml \
  --input_bag /datalogs/kawasaki/levox/12_8/ros2_bag

# online, from live topics / ros2 bag play
ros2 run lightning run_loc_online --config ./config/default_yako_livox.yaml
```

Another start pose or map: service `/lightning/loc_cmd` (`srv/LocCmd.srv`: `CMD_LOC_INIT_POSE` with `x y z`, `CMD_LOC_SET_MAP` with `map_id`).

## 5. RViz 2

What Lightning-LM publishes to ROS:

| Mode | ROS output |
| :--- | :--- |
| `run_loc_online` | **TF `map -> base_link`** (`base_link` = IMU body frame), at IMU rate, if `system.pub_tf: true` |
| `run_slam_online` | only the `/lightning/save_map` service; no TF, cloud or map topics |
| offline tools | nothing (built-in UI only) |

So **RViz works for localization**: the saved map, the live scan and the robot pose. For mapping, use the built-in UI.

### Localization in RViz (tested)

One command inside the container starts online localization, publishes the saved `global.pcd` on `/cloud_pcd`, adds the static TF `base_link -> <lidar frame>` (from `extrinsic_T`), opens RViz with `config/rviz/lightning_loc.rviz` and plays the bag with `--clock`:

```bash
docker/docker_run.sh                        # on the host
cd /ros2_map_ws/src/lightning-lm            # in the container
scripts/loc_rviz_demo.sh ./config/default_yako_livox.yaml /datalogs/kawasaki/levox/12_8/ros2_bag 1.0
```

Arguments: config, bag, playback rate. `LIDAR_FRAME` = `header.frame_id` of the scans (default `velodyne`, which is what the yako Mid-360 bag uses). Ctrl+C stops everything. The bag's own `/tf` is not played, because it would conflict with `map -> base_link`.

![RViz localization](results/yako_livox_12_8_20261222/rviz_localization.png)

Saved map (colored by height), live Mid-360 scan in red, aligned on the map; localization confidence ~2.8 (threshold 1.8).

The same by hand (each in its own shell in the container):

```bash
ros2 run lightning run_loc_online --config ./config/default_yako_livox.yaml
ros2 run pcl_ros pcd_to_pointcloud --ros-args -p file_name:=./data/yako_livox_map/global.pcd \
  -p tf_frame:=map -p publishing_period_ms:=2000 -p use_sim_time:=true
ros2 run tf2_ros static_transform_publisher --x -0.011 --y -0.02329 --z 0.04412 \
  --frame-id base_link --child-frame-id velodyne
rviz2 -d ./config/rviz/lightning_loc.rviz --ros-args -p use_sim_time:=true
ros2 bag play /datalogs/kawasaki/levox/12_8/ros2_bag --clock --topics /livox/lidar /livox/imu
```

### Viewing a saved map in RViz

```bash
ros2 run pcl_ros pcd_to_pointcloud --ros-args -p file_name:=./data/yako_livox_map/global.pcd -p tf_frame:=map
rviz2 -d ./config/rviz/lightning_loc.rviz     # "Saved map" display, fixed frame map
```

`map.pgm` needs `nav2_map_server`, which is not in the image (`sudo apt install ros-humble-nav2-map-server` in the container, then `ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=.../map.yaml` and activate it with `ros2 lifecycle set /map_server configure` / `activate`).

## 6. Troubleshooting

| Symptom | Cause / fix |
| :--- | :--- |
| No UI / RViz window | on the host: `xhost +local:` (the scripts do it); `DISPLAY` must be set when the container starts |
| `libEGL warning: DRI2: failed to authenticate` | the container falls back to software OpenGL; UI and RViz work, just slower |
| Exit code 250 with `epoxy_get_proc_address: Couldn't find current GLX or EGL context` after `map saved` | harmless crash while closing the UI; everything is already saved. `system.with_ui: false` avoids it |
| `ERROR: container ros2-humble-lightning-lm-run already exists` | one throw-away container at a time: `docker exec -it ros2-humble-lightning-lm-run /entrypoint.sh bash`, or `docker rm -f ros2-humble-lightning-lm-run` |
| `Error LiDAR Type` / no points | `lidar_type` does not match the message (e.g. Mid-360 PointCloud2 needs 5, not 1); `livox_lidar_topic` must not be the PointCloud2 topic |
| Map tilted or drifting in height | check `extrinsic_R/T` and `align_gravity: true`; IMU in g is detected automatically |
| `IMU outlier filter: rejected N corrupted samples` | expected with a faulty IMU driver (tugbot2); tune `fasterlio.imu_outlier_max_gyro_jump` / `imu_outlier_max_acc_jump` |
| `not built yet: run with --build` | first run: `docker/docker_run.sh --build` |
