# Map building: dynamic object removal, frames, resolution

How Lightning-LM builds the saved map (`global.pcd`, tiles, 2D grid), when moving objects are removed, and where to change which frames go into the map, how many, and at what resolution. Line numbers refer to the code as of 2026-12-22 and may shift.

Back to the [quick start](../README.md). The dynamic removal parameters are also listed next to the code in [src/core/maps/README.md](../src/core/maps/README.md).

---

## 1. Dynamic object removal

### When it runs

| Phase | Applied? |
| :--- | :--- |
| While mapping (`run_slam_offline` and `run_slam_online`) | **No.** Each keyframe scan, moving objects included, goes into the LIO map (iVox) and the keyframe list as it is |
| **When the map is saved** | **Yes, once.** `SlamSystem::SaveMap()` (`src/core/system/slam.cc`, ~line 325-360) filters the assembled global map before writing `global.pcd` and the tiles. This covers the end of `run_slam_offline` and every `/lightning/save_map` call of `run_slam_online` |
| During localization | A different feature: the **dynamic layer** of the map tiles (section 1.3) |

So moving objects disappear from the **saved files only**; they stay in the LIO map used for matching during the run.

### 1.1 How it works

`DynamicPointFilter` (`src/core/maps/dynamic_point_filter.{h,cc}`) is an offline multi-keyframe visibility filter (DUFOMap-style 3D ray casting):

1. The global cloud is put into voxels (`voxel_size`, default 0.15 m); local surface normals (`planar_voxel_size`) and the local ground height (`ground_grid_size`) are estimated.
2. For every keyframe, rays are cast from the LiDAR origin (keyframe pose x LiDAR-IMU extrinsic) to each measured point (3D DDA). A voxel that a ray passes cleanly through counts a **free** vote for that keyframe; a voxel containing a ray end point counts an **occupied** vote.
3. A voxel is **dynamic** when at least `min_free_votes` keyframes see through it and free votes >= `free_to_occ_ratio` x occupied votes (stricter for frequently observed static voxels, `max_static_occ_votes`).
4. Protections: points within `ground_protect_height` of the local ground and above `max_dynamic_height` are never removed; rays nearly parallel to a surface (`min_incidence_sin`) and rays that only graze a voxel (`max_ray_perp_dist`) do not vote.
5. Optional one-step growth around dynamic voxels removes leftovers (`enable_cluster_grow`).

Example (yako Mid-360 bag 12_8): 10,827 of 569,801 points removed (1.90 %) in 4.9 s, see [results/yako_livox_12_8_20261222/result.md](../results/yako_livox_12_8_20261222/result.md).

### 1.2 Settings

On by default. `config/default_yako_livox.yaml` sets `system.remove_dynamic_points: true` and `dynamic_filter.save_removed_pcd: true`; all other keys use the defaults from `dynamic_point_filter.h`. All keys are optional (read in `SlamSystem::Init()`, `slam.cc` ~line 91-115):

```yaml
system:
  remove_dynamic_points: true   # on / off
dynamic_filter:
  enable: true                  # same as remove_dynamic_points
  voxel_size: 0.15              # visibility voxel [m], 0.15-0.20 recommended
  planar_voxel_size: 1.0        # parent voxel for local surface normals [m]
  ground_grid_size: 1.0         # 2D grid for the local ground height [m]
  ground_protect_height: 0.30   # never remove points this close to the ground [m]
  max_dynamic_height: 2.8       # only remove up to this height above ground [m]; <= 0: no limit
  min_range: 0.6                # ray length range that votes [m]
  max_range: 40.0
  hit_margin_base: 0.30         # rays stop max(hit_margin_base, hit_margin_ratio * range) before the hit
  hit_margin_ratio: 0.03
  max_ray_perp_dist: 0.075      # ray must pass this close to the voxel's point centroid [m]
  min_incidence_sin: 0.26       # ~sin(15 deg): grazing rays do not vote (protects floor, walls, car roofs)
  min_free_votes: 3             # keyframes that must see through a voxel
  free_to_occ_ratio: 2.0        # free / occupied vote ratio (protects poles, parked cars, statues)
  max_static_occ_votes: 4       # above this many occupied votes a 4x free majority is required
  enable_cluster_grow: true     # also clean weakly supported neighbors of dynamic voxels
  save_removed_pcd: false       # true: also write global_dynamic_removed.pcd (to inspect what was removed)
  max_threads: 16
```

Tuning: more removal with lower `min_free_votes` / `free_to_occ_ratio` or a higher `max_dynamic_height`; less (to protect things that were removed wrongly) the other way round. Turn on `save_removed_pcd` and open `global_dynamic_removed.pcd` next to `global.pcd` to check.

### 1.3 Localization: dynamic layer (not removal)

During localization the tiled map can keep a separate **dynamic layer** that is updated with localized scans; the static map itself is never changed.

| Key | Meaning |
| :--- | :--- |
| `lidar_loc.update_dynamic_cloud` | add localized scans (z filter 0.5 m .. `filter_z_max` in the body frame) to the dynamic layer (`lidar_loc.cc` ~line 738-760, `TiledMap::UpdateDynamicCloud`) |
| `maps.dyn_cloud_policy` | `short` / `long` / `persistent`: how long dynamic points are kept |
| `maps.load_dyn_cloud`, `save_dyn_when_quit`, `save_dyn_when_unload` | load / save the dynamic layer (`<id>_dyn.pcd` in the map folder) |
| `maps.max_pts_dyn_chunk` | max points per dynamic tile |
| `maps.with_dyn_area` | use polygons from `dynamic_polygon.txt` as dynamic areas |

---

## 2. Which frames go into the map, how many, at what resolution

### 2.1 How `global.pcd` is built

`LaserMapping::GetGlobalMap()` (`src/core/lio/laser_mapping.cc`, ~line 945-990), called from `SlamSystem::SaveMap()`:

1. Only **keyframes** are used, not every scan. Each keyframe holds one undistorted scan, stored in the IMU (body) frame (`MakeKF()`, ~line 466, from `scan_undistort_`, i.e. after `point_filter_num`, `blind` and `roi`, **before** the `filter_size_scan` voxel filter).
2. Each keyframe scan is voxel-filtered to `res` (default 0.1 m).
3. It is transformed to the map frame with the loop-closed pose (`GetOptPose`), or the LIO pose (`GetLIOPose`) when `system.with_loop_closing: false`.
4. All scans are merged and voxel-filtered again to `res`.
5. `DynamicPointFilter` runs (section 1), then `global.pcd` and the tiles (`TiledMap::ConvertFromFullPCD`) are written.

Keyframe rule (`laser_mapping.cc` ~line 398): a new keyframe when the robot moved more than `kf_dis_th` **or** turned more than `kf_angle_th` since the last keyframe (in localization mode also every 2 s).

### 2.2 Where to change what

| What | Where | Current value (yako configs) |
| :--- | :--- | :--- |
| **Number of keyframes** (frames in the map) | config `fasterlio.kf_dis_th` [m], `fasterlio.kf_angle_th` [deg] | 1.0 m, 10 deg. Lower: more keyframes, denser map, more memory, slower save |
| **Points kept per scan** | config `fasterlio.point_filter_num` (every N-th point), `fasterlio.blind` [m], `roi.height_min/max` [m, LiDAR frame] | Mid-360: 2, 0.5, -1.5..6.0; VLP-16: 2, 0.8, -1.0..5.0 |
| **Pose used for the map** | `slam.cc` `SaveMap()`: `use_lio_pose = !options_.with_loop_closing_` | loop-closed poses (`system.with_loop_closing: true`) |
| **Resolution of `global.pcd`** | config `system.global_map_resolution` [m] (default 0.1), passed as `res` to `GetGlobalMap(bool use_lio_pose, bool use_voxel, float res)` (`src/core/lio/laser_mapping.h` line 120) in `slam.cc` `SaveMap()` | **0.05 m** in `default_yako_livox.yaml` (0.1 m in the other configs) |
| **Voxel filter of `global.pcd` on / off** | config `system.global_map_voxel` (default true), passed as `use_voxel`; `false` (or `global_map_resolution <= 0`) keeps **all** keyframe points (large file, slower dynamic removal) | on |
| **Resolution inside the map tiles** (used by localization) | **code**: `TiledMap::Options::voxel_size_in_chunk_`, `src/core/maps/tiled_map.h` line 53 | 0.1 m |
| **Tile size** | **code**: `chunk_size_` / `inv_chunk_size_`, `tiled_map.h` lines 51-52 | 100 m |
| **Tiles loaded / unloaded around the robot** (localization) | config `maps.load_map_size`, `maps.unload_map_size` | 2, 4 |
| **LIO matching map** during the run (not saved) | config `fasterlio.filter_size_map`, `fasterlio.ivox_grid_resolution` | 0.3 m, 0.5 m |
| **Scan downsampling for LIO matching** (not used for `global.pcd`) | config `fasterlio.filter_size_scan` | 0.3 m |
| **2D grid map** (`map.pgm`) | config `g2p5.grid_map_resolution`, `floor_height`, `min_th_floor`, `max_th_floor`, `system.with_g2p5` | 0.05 m, -0.89 m (Mid-360), 0.10 / 1.20 m |
| **Save folder** | config `system.map_path` or `--map_path`; sub-folder `<MM-DD-HH-MM>/` + `latest` link (`system.map_timestamp_folder`) | `./data/yako_livox_map_2/` |
| **Dynamic removal** | config `system.remove_dynamic_points`, `dynamic_filter:` | on, defaults |

### 2.3 Notes

- **`filter_size_scan` does not change `global.pcd`.** For a denser map lower `point_filter_num`, `kf_dis_th` / `kf_angle_th`, and `system.global_map_resolution` (and `voxel_size_in_chunk_` for the tiles).
- Two values are **only in code**: the 0.1 m tile resolution and the 100 m tile size, so the tiles used by localization stay at 0.1 m even with a 0.05 m `global.pcd`. Exposing them (e.g. `maps.tile_resolution`, `maps.tile_size`) is a small change in `TiledMap` / `lidar_loc.cc`.
- Keyframe clouds are in the **IMU frame**. On robots whose IMU is mounted upside down (tugbot2, `config/default_yako16.yaml`) they have z pointing down, which breaks the 2D grid map and the localization dynamic-layer z filter; both are disabled in that config.
