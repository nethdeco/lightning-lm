# src/core/maps

| File | Contents |
| :--- | :--- |
| `dynamic_point_filter.{h,cc}` | `DynamicPointFilter`: offline dynamic object removal on the saved global map |
| `tiled_map.{h,cc}`, `tiled_map_chunk.{h,cc}` | `TiledMap`: the map split into tiles (`0.pcd`, `1.pcd`, ..., `index.txt`) for localization, with a static and a dynamic layer |

More background (keyframes, map resolution, which frames go into `global.pcd`): [doc/map_building_and_dynamic_removal.md](../../../doc/map_building_and_dynamic_removal.md).

---

## Dynamic object removal (`DynamicPointFilter`)

Offline multi-keyframe visibility filter (DUFOMap-style 3D ray casting): rays are cast from the LiDAR origin of every keyframe to its measured points; voxels of the global map that several keyframes see **through** are dynamic and are removed. Ground, high structures, grazing rays and frequently observed static objects are protected.

### Parameters

All keys are optional; a missing key keeps its default (`Options` in `dynamic_point_filter.h`). They are read in `SlamSystem::Init()` (`src/core/system/slam.cc`).

**On / off** (`system:` section):

| Key | Default | Meaning |
| :--- | :--- | :--- |
| `system.remove_dynamic_points` | `true` | Dynamic object removal on / off |

**Details** (`dynamic_filter:` section):

| Key | Default | Meaning | Effect of a larger value |
| :--- | :--- | :--- | :--- |
| `enable` | `true` | Same as `remove_dynamic_points` (wins if both are set) | - |
| `voxel_size` | 0.15 m | Voxel size for the free / occupied voting | coarser, faster, less precise |
| `planar_voxel_size` | 1.0 m | Parent voxel for local surface normals (protects floors, walls, car roofs) | smoother normals |
| `ground_grid_size` | 1.0 m | 2D grid for the local ground height | coarser ground estimate |
| `ground_protect_height` | 0.30 m | Points this close to the local ground are never removed | protects more near the floor (e.g. low pallets) |
| `max_dynamic_height` | 2.8 m | Only removes up to this height above the ground; `<= 0`: no limit | also removes higher objects |
| `min_range` / `max_range` | 0.6 / 40 m | Range of LiDAR measurements whose rays vote | more evidence (longer rays) |
| `hit_margin_base` | 0.30 m | Rays stop this far before the measured point ... | more cautious near surfaces |
| `hit_margin_ratio` | 0.03 | ... or 3 % of the range, whichever is larger | more cautious at long range |
| `max_ray_perp_dist` | 0.075 m | A ray must pass this close to a voxel's point centroid to count as "seen through" | more free votes -> more removal |
| `min_incidence_sin` | 0.26 (~15 deg) | Rays hitting a surface at a shallower angle do not vote | protects walls / floors more |
| **`min_free_votes`** | **3** | Number of keyframes that must see through a voxel | **removes less** (more cautious) |
| **`free_to_occ_ratio`** | **2.0** | "Seen through" votes must exceed "hit" votes by this factor | **removes less** (protects poles, parked cars, shelves) |
| `max_static_occ_votes` | 4 | Voxels hit by more keyframes than this need a 4x free majority | - |
| `enable_cluster_grow` | `true` | Also removes weakly supported non-ground neighbours of dynamic voxels (leftovers at feet / edges) | - |
| `save_removed_pcd` | `false` | Also write the removed points to `global_dynamic_removed.pcd` | - |
| `max_threads` | 16 | Number of CPU threads | faster |

Most useful for tuning (bold): if static structure is removed by mistake (e.g. shelving rows), raise `free_to_occ_ratio` (e.g. 3.0) and / or `min_free_votes` (e.g. 4-5); if moving objects remain, lower them. `max_dynamic_height` and `ground_protect_height` limit the height band that can be cleaned at all.

Example (`config/default_yako_livox.yaml`):

```yaml
system:
  remove_dynamic_points: true
dynamic_filter:
  save_removed_pcd: true        # check global_dynamic_removed.pcd next to global.pcd
  # free_to_occ_ratio: 3.0      # more cautious
  # min_free_votes: 4
```

### Where and when it is called

**One call site:** `SlamSystem::SaveMap(path)` in `src/core/system/slam.cc`:

1. builds the global map from all keyframes (`LaserMapping::GetGlobalMap`, resolution `system.global_map_resolution`);
2. if enabled, runs `DynamicPointFilter::Filter(...)` once (the 3DGS high-resolution path calls the same filter);
3. writes the filtered cloud to `global.pcd` and the localization tiles, and `global_dynamic_removed.pcd` if `save_removed_pcd` is on.

The algorithm is in `dynamic_point_filter.cc`, `DynamicPointFilter::Filter()`.

| Situation | Removal runs? |
| :--- | :--- |
| `run_slam_offline`, at the end of the bag (`src/app/run_slam_offline.cc`, `slam.SaveMap(save_path)`) | **yes**, once |
| `run_slam_online`, at every `ros2 service call /lightning/save_map ...` | **yes**, at every call |
| `run_slam_online` stopped without calling `save_map` | **no** (nothing is saved) |
| While mapping (per scan / keyframe) | **no**: the LIO map used for matching keeps moving objects |
| `run_slam_offline --external_pose_file ... --external_map_pcd ...` (`SaveMapExternal`) | **no**: the external map is used as it is |
| `run_frontend_offline`, `run_loop_offline` (`LaserMapping::SaveMap()`) | **no** |
| Localization (`run_loc_*`) | **no**: separate dynamic layer, see below |

Moving objects are therefore removed **only from the saved map files**, and only when the map is saved through `SlamSystem::SaveMap`. Typical cost: ~5-7 s for 1.9 million points / 475 keyframes (yako Mid-360 bag, 0.05 m map, 43,401 points = 2.3 % removed).

### Not the same: the localization dynamic layer

`TiledMap` keeps a separate **dynamic layer** (`<id>_dyn.pcd`) that localization updates with localized scans (`lidar_loc.update_dynamic_cloud`, `TiledMap::UpdateDynamicCloud`); it never removes points from the static map. Keys: `maps.dyn_cloud_policy` (`short` / `long` / `persistent`), `maps.load_dyn_cloud`, `maps.save_dyn_when_quit`, `maps.save_dyn_when_unload`, `maps.max_pts_dyn_chunk`, `maps.with_dyn_area`.
