# A+ Residential Area (A+小区, Self-Collected Robot-Dog Data): 3DGS Reconstruction Feasibility and Quality Evaluation Report

- **Date**: 2026-12-10
- **Input data**: `data/A+小区/bag/rosbag2_2026_11_21-14_51_04` (about 700 s / 46 GB ROS2 bag)
- **Reference map**: `data/A+小区/map/L2_A+小区（0.6.3-rc.1）/`
- **Run configuration**: `results/a_plus_p0p1_20261210/a_plus_p0p1.yaml` (based on `config/default_a_plus_gs_v2.yaml`, synchronized with the latest full set of P0+P1 outdoor parameters)
- **Reconstruction output directory**: `results/a_plus_p0p1_20261210/` (point cloud map, `gs3d/point_cloud.ply`, `gs3d/planar_atlas/`, `gs3d/tour.mp4` and the run log `results/a_plus_p0p1_20261210_run.log`)

---

## 1. Summary of conclusions

**The 3DGS reconstruction runs through completely, and the visual quality and dynamic-object removal on the middle section / main residential roads are good. However, LIO elevation drift / local loop-closure ghosting caused by the single front LiDAR + heavy high-frequency IMU packet loss, together with the low viewpoint of the robot dog, keep the overall quantitative metrics (Novel FG-PSNR `17.21 dB`) clearly below well-aligned public datasets (e.g. S3E `20.50 dB`, VBR `23.48 dB`).**

- **Engineering feasibility**: the latest P0+P1 offline mapping and 3DGS pipeline (`bin/run_slam_offline`) **ran through the full 700 s bag in one go with zero errors** on a single RTX PRO 5000 (72 GB), in **29 min 43 s** total, producing the 3DGS point cloud, the ground differentiable texture atlas (`PlanarAtlas`), 1,396 evaluation comparison images and a 1280×720 45 s fly-through video (`results/a_plus_p0p1_20261210/gs3d/tour.mp4`).
- **Effective reconstruction**: on ordinary road sections, building facades, sign lettering (e.g. "Zhongguancun Robot Industry Innovation Center", 中关村机器人产业创新中心), parked vehicles, brick walls, traffic cones and railings are clearly recognizable; SAM3 + offline dynamic point filtering removes pedestrians and cyclists in the road very cleanly; the ground `PlanarAtlas` stably covers `3,387.5 m²` of road. On the best residential road sections Train FG-PSNR reaches **21.9–23.1 dB** and Novel FG-PSNR reaches **20.1–20.5 dB**.
- **Core bottleneck**: the bag's `/front_lidar/imu` has severe packet loss (14,030 frames lost in total / 70.15 s / 10,126 gaps), causing about 36 m of elevation drift and a 13.4° world-frame tilt in the front-LiDAR-only LIO; ~0.54 m of pose misalignment remains at the loop 1 closure, causing ghosting and haze in the start / loop 1 junction section (down to 12.5–15.3 dB).

---

## 2. Data characteristics and sensor check

| Item | Measured | Notes |
| :--- | :--- | :--- |
| Duration and size | 699.5 s (~11.7 min), 46.0 GB | The trajectory is a "dumbbell" with two loops (innovation-center loop + passage + residential loop) |
| `/front_lidar` | 6,892 frames (10 Hz), 96-line RoboSense front LiDAR | 103 frames lost (10.3 s, longest continuous loss 0.367 s); forward hemisphere field of view, tall buildings and tree crowns exceed the elevation range |
| `/front_lidar/imu` | 139,740 frames (200 Hz) | **14,030 frames lost (70.15 s in total, 10,126 gaps)**, the main cause of the LIO elevation drift |
| `/front_stereo_camera/left/compressed` | 6,993 frames (10 Hz), 1920×1536 KB4 fisheye | Downsampled to 640×512 with KB4 undistortion; the vignetting from the housing in the top-right corner is cropped automatically; the image is sharp |
| Other available topics (not used this time) | `/rear_lidar` (6,980), `/odom/mc_odom` (34,975), `/rtk_pvh` (6,995) | The reference L2 map uses multi-sensor fusion to keep the Z extent of the whole map within 2.67 m |
| Calibration file check | LiDAR-camera extrinsics in `calibration_results.yaml` are accurate | `R[1,1]` of `lidar_front_to_imu_front` in the original file has a one-digit decimal typo (`0.0012368`); fixed and orthogonalized in `config/default_a_plus_gs_v2.yaml`; the 3DGS 7-DoF pre-calibration correction is only `0.061° / 0.171 cm / 2.92 ms` |

---

## 3. Full reconstruction metrics

This run uses `image_skip=5` (2 Hz, 1,396 frames in total) and `select_every_k_frame=2` (698 training views + 698 unseen novel views), with the full set of P0+P1 modules enabled (offline dynamic point filtering, SAM3 sky/dynamic masks, PromptDA-Large depth completion of the 5cm global map, ground `PlanarAtlas` + 4-level anisotropic mip, RaDe-GS/Median Depth, 3D bilateral grid, `offline_max_gaussians=0`, `batch_size=4`, 55 passes/view for 9,598 steps in total).

### 3.1 Mapping, mask and model size statistics

| Module | Key statistics |
| :--- | :--- |
| LIO + loop-closure mapping | 765 keyframes, total trajectory length **615.3 m** (reference L2 trajectory 639.5 m), 8 loop closures detected; loop 1 closure residual `6.39 m → 0.54 m`, loop 2 `8.32 m → 0.22 m` |
| Offline dynamic point filtering (`DynamicPointFilter`) | Global point cloud `3,835,419` points; `53,807` dynamic points (**1.40%**) removed in `1.27 s`; `13,397` points cleaned in the trajectory corridor |
| SAM3 semantic masks (1,396 frames) | Mean sky share **11.2%** (max 27.4%), mean dynamic-object share **0.59%** (pedestrians/e-scooters/bicycles detected in 849/1,396 frames) |
| Ground `PlanarAtlas` | 70 ground Super-Planes, total coverage **`3,387.52 m²`**, texture resolution `4176 × 4032` |
| 3DGS model size | Initial `2,037,557` (including `216,031` PromptDA completion Gaussians) → `1,365,481` after the ground takeover → final **`1,363,468`** Gaussians |
| Joint calibration fine-tuning | Global LiDAR-camera extrinsic `rot=0.064°`, `trans=0.262 cm`, `dt_img=2.47 ms`; mean continuous trajectory residual `0.243° / 0.697 cm` |
| Training and total time | Stage-2 training `1,161.8 s` (19.4 min), whole pipeline `29m 43s` |

### 3.2 Rendering quality and depth accuracy

| Metric set | Full PSNR (dB) | **FG_PSNR (Non-Sky, dB)** | SSIM | LPIPS |
| :--- | :---: | :---: | :---: | :---: |
| **Training View (698 views)** | 12.43 | **19.73** | 0.426 | 0.4817 |
| **In-Sequence Novel View (698 views)** | 11.73 | **17.21** | 0.264 | 0.5178 |

> Note: because `mask_sky: true` is enabled (sky pixels set to black and not reconstructed), Full PSNR is pulled down by the ~11% black sky area; the actual foreground quality should be judged by `FG_PSNR(Non-Sky)`.

- **Split by top/bottom image half (non-black foreground pixels)**:
  - **Training View**: bottom half (near-field road `PlanarAtlas`) mean **21.00 dB** vs top half (buildings/vehicles/tree crowns) **16.51 dB**; best single frame **23.08 dB** (`train_0955`), worst concentrated in `train_0103–0109` (13.7–14.2 dB).
  - **Novel View**: bottom half mean **18.59 dB** vs top half **14.78 dB**; best single frame **20.46 dB** (`test_1222`), worst concentrated in `test_0104/0106` (12.55–12.84 dB).
- **8-frame hybrid median depth accuracy (vs 5 cm LiDAR)**:
  - Per-frame MAE: `1.037, 2.669, 2.244, 1.338, 1.244, 1.294, 1.562, 0.987 m` → mean **`1.547 m`**
  - Per-frame RMSE: `3.421, 8.040, 6.138, 4.169, 4.247, 3.727, 4.399, 3.858 m` → mean **`4.750 m`**

### 3.3 Side-by-side comparison with other outdoor datasets of this project (same P0+P1 pipeline)

| Dataset | Scene and sensors | Final Gaussians | Novel FG-PSNR / SSIM / LPIPS | 8-frame depth MAE (m) |
| :--- | :--- | :---: | :---: | :---: |
| `VBR campus_train1_04` | Vehicle-mounted 128-line Ouster + camera | 666k | 23.48 dB / 0.728 / 0.2057 | 0.760 |
| `S3E_Square_2` | Unmanned vehicle VLP-16 + camera | 2,620k | 20.50 dB / 0.539 / 0.3185 | 1.120 |
| **`A+小区` (this run)** | Robot dog, 96-line front LiDAR (IMU packet loss) + low-mounted fisheye | **1,363k** | **17.21 dB / 0.264 / 0.5178** | **1.547** |

---

## 4. Qualitative visual analysis and key outputs

- **Unseen novel-view comparison mosaic** (6 representative segments: `test_0106` loop 1 failure case, `test_0200` innovation center, `test_0400` glass entrance, `test_0600` road cones, `test_0996` brick-wall lane, `test_1222` residential parking road): `results/a_plus_p0p1_20261210/novel_view_grid.jpg`
- **8-frame all-stage diagnostic comparisons**: `results/a_plus_p0p1_20261210/gs3d/stage2_vis/`
- **Trajectory vs reference L2 comparison**: `results/a_plus_p0p1_20261210/traj_compare.jpg`
- **720p fly-through video and preview frames**: `results/a_plus_p0p1_20261210/gs3d/tour.mp4`, `results/a_plus_p0p1_20261210/tour_preview.jpg`

### Highlights
1. **High structural clarity in the middle and later sections**: the innovation-center plaza, glass curtain-wall passage, red-brick residential buildings, parked cars (Audi/SUV wheel hubs and body outlines), traffic cones and sidewalk brick joints are all clearly reproduced in unseen views (`test_0200 / 0400 / 0600 / 0996 / 1222` reach 17.7–20.5 dB).
2. **Outstanding dynamic-object removal**: the cyclist in the middle of the road (`frame_0797`) and walking pedestrians (`frame_1395`) are removed completely, with almost no trails left.
3. **Continuous ground geometry without floating**: after the `PlanarAtlas` takes over 3,387 m² of road, the near-field ground depth is very smooth and accurate, with no obvious floating road artifacts.

### Main defects and root causes
1. **High-frequency IMU packet loss causes LIO elevation drift and local ghosting at loop 1 (the biggest loss of score)**:
   - `/front_lidar/imu` lost 14,030 frames in total (10,126 intermittent gaps), causing `36 m`-level Z drift in pure LIO (plane-fit out-of-plane RMS `3.02 m`) and a **13.4° overall world-frame tilt** (the reference L2 map's full Z extent is only `2.67 m`).
   - Loop 1 drifted `6.39 m` before closure and was pulled back to `0.54 m` by a single loop-closure edge only; combined with the robot standing still / making small adjustments in place for a long time during the first 54 s (76 of the first 150 frames are within 0.5 m of the start) and strong backlight, the loop 1 junction area (`frame_0001`, `test_0104–0106`, `train_0103–0109`, `train_0533`) shows clear double images and gray haze (12.5–15.3 dB).
   - The 13.5° world-frame tilt also offsets the horizon and the HUD altitude reading in the fly-through video (`ALT -12.6m`).
2. **Vertical field-of-view limit of the forward LiDAR + boundary artifacts at sky and tree crowns**:
   - Tall buildings and tree crowns in the top half have no LiDAR ground-truth support and rely entirely on PromptDA monocular completion; depth errors are large at boundaries between branches and bright blue sky, under strong backlight and at reflective glass (`frame_0199 / 0399` depth MAE 2.24–2.67 m). A few sky-colored fringes and blurry patches remain at edges, so the top-half Novel PSNR (14.78 dB) is clearly below the bottom half (18.59 dB).
3. **High-frequency near-field asphalt texture from the robot dog's low viewpoint lowers SSIM**:
   - The camera is only ~0.4–0.5 m above the ground and ~45% of the bottom of the image is pixel-level coarse-grained asphalt; `planar_atlas_texel_size=0.025` (2.5 cm/texel) smooths slightly in the 1–3 m near field, and combined with pitch jitter from the robot dog's gait, Novel SSIM drops to `0.264`.

---

## 5. Optimization suggestions for robot-dog data

1. **Fix pose quality first (largest gain, expected Novel FG-PSNR +3~5 dB)**:
   - Import the high-accuracy dual-LiDAR fused poses of `data/A+小区/map/L2_A+小区（0.6.3-rc.1）/` directly into the offline 3DGS (Z extent only 2.67 m, no 13.5° tilt), or feed the `/rear_lidar`, `/odom/mc_odom` and `/rtk_pvh` already in the bag into the front end; this would completely remove the loop 1 junction ghosting and the elevation drift.
2. **Motion filtering and denser sampling**:
   - Skip the first 30–50 s of standing still / small in-place adjustments at the start (avoiding 76 frames piled up within 0.5 m that waste training weight), and reduce `image_skip` on moving segments from `5` to `2–3`, shortening the baseline between adjacent training views of the robot dog's gait.
3. **Tuning for low-viewpoint road surfaces and tall-structure completion**:
   - Refine the ground `planar_atlas_texel_size` from `0.025` to `0.015` to better reproduce near-field asphalt grain and improve SSIM;
   - If later mapping imports the stitched front + rear dual-LiDAR point cloud, point coverage of tall buildings and tree trunks will improve further, reducing reliance on PromptDA extrapolation.
4. **Hardware check for future data collection**:
   - Investigate the driver/bandwidth/CPU scheduling cause of the 10,126 dropouts (70 s in total) of the 200 Hz `/front_lidar/imu`, to secure front-end LIO accuracy at the source.

---

## 6. Optimization #1 measured: reusing the high-accuracy L2 dual-LiDAR poses and map (`a_plus_l2pose_20261210`)

### 6.1 Implementation
A generic offline 3DGS import mode for external high-accuracy trajectories and global maps (`--external_pose_file`, `--external_map_pcd`, `--external_max_pose_gap`) was added in `src/core/gs3d/lidar_cam_sync.h/.cc`, `src/core/system/slam.h/.cc` and `src/app/run_slam_offline.cc`:
- The 2,354 dual-LiDAR fused poses $T_{\text{world,base}}$ in `data/A+小区/map/L2_A+小区（0.6.3-rc.1）/poses/poses_0.db3` are converted with the calibrated extrinsic $T_{\text{base,imu}}$ into a world-frame IMU TUM trajectory `results/a_plus_l2pose_20261210_poses_imu.txt` (full Z extent only `2.67 m`, zero tilt, loop 1 closure residual only `8.5 cm / dz=3 mm`); the 14.5 s standing-still segment at the start and pause segments are skipped automatically (`max_pose_gap=1.0 s`, `1,278` frames synchronized = `639` training + `639` unseen views).
- The dual-LiDAR fused 5 cm global map `data/A+小区/map/L2_A+小区（0.6.3-rc.1）/map.pcd` is reused directly (`4,786,184` points; NDT voxels grow from `160.6k` to `252.6k`, covering tall buildings and tree trunks).
- The 3DGS hyper-parameters (`results/a_plus_l2pose_20261210.yaml`) are kept exactly the same as the previous single-front-LiDAR LIO baseline to ensure a fair comparison.

### 6.2 Quantitative comparison (single front LiDAR LIO vs L2 dual-LiDAR high-accuracy poses + map)

| Dimension | Single front LiDAR LIO + loop closure (`a_plus_p0p1_20261210`) | **L2 dual-LiDAR poses + map (`a_plus_l2pose_20261210`)** | Change |
| :--- | :---: | :---: | :---: |
| Trajectory tilt / elevation extent | Tilt **13.4°**, Z extent **56.0 m** | **0° level**, Z extent **2.67 m** | Elevation drift and tilt completely removed |
| Loop 1 closure residual | 0.54 m (6.39 m before closure) | **0.085 m** (`dz=0.003 m`) | Loop 1 ghosting completely removed |
| Global point cloud / NDT voxels | 3.78M points / 160.6k voxels | **4.79M points / 252.6k voxels** | +57.3% geometric support |
| Ground `PlanarAtlas` coverage | 70 planes, 3,387.5 m² | **69 planes, 3,654.4 m²** | +7.9% continuous ground coverage |
| Final Gaussians | 1,363k | **1,869k** | Richer detail |
| **Train FG-PSNR / SSIM / LPIPS** | 19.73 dB / 0.426 / 0.4817 | **20.59 dB / 0.469 / 0.4459** | **+0.86 dB / +0.043 / -0.0358** |
| **Novel FG-PSNR / SSIM / LPIPS** | 17.21 dB / 0.264 / 0.5178 | 17.09 dB / 0.257 / **0.4888** | **LPIPS -0.0290 (sharper image)** |
| **Novel FG-PSNR after pixel alignment** *(removing the 3.3 Hz turning offset)* | 16.77 dB *(raw 16.48, +0.28)* | **17.26 dB** *(raw 16.43, +0.84)* | **+0.49 dB** |
| **8-frame depth MAE / RMSE (m)** | 1.547 / 4.750 | **1.272 / 3.767** *(median 0.89 m)* | **MAE -17.8% / RMSE -20.7%** |
| Typical sharp segment (innovation-center plaza) | Novel ~16.5 dB (blurry sign) | **Train 23.99 dB / Novel 21.45 dB** (sharp sign) | **+4.9 dB** |

### 6.3 Visual results and key findings
Comparisons: `results/a_plus_l2pose_20261210/lio_vs_l2_compare.jpg`, `results/a_plus_l2pose_20261210/tour_preview.jpg` and the fly-through video `results/a_plus_l2pose_20261210/gs3d/tour.mp4`:
1. **Big jump in visual quality and geometric accuracy**:
   - The purple haze and double images in the start / loop 1 junction area (`test_0002` / `frame_0001`) disappear completely (Novel +1.87 dB, Train SSIM doubles to 0.367, depth MAE drops from 1.037 m to 0.767 m).
   - The innovation-center plaza (`test_0148` / `frame_0183`) and the building atrium (`test_0202`) reach near-photographic sharpness (Novel +3.2~+4.9 dB, sign lettering and glass window panes sharp, depth MAE down to `0.582 m`).
   - The horizon in the 720p fly-through video is fully level (`ALT +1.1m` instead of the earlier `-12.6m`), building facades and parked vehicles are continuous and sharp, and overall **Novel LPIPS improves strongly by `-0.0290`** (0.5178 → 0.4888).
2. **Newly found bottleneck: why does Train gain +0.86 dB and Novel LPIPS improve clearly, while raw Novel PSNR stays at 17.09 dB?**
   - **Root cause precisely located: `poses_0.db3` contains only `3.3 Hz` sparse keyframe poses (spacing `0.2–0.4 s`), not `200 Hz` high-frequency IMU poses!**
   - Phase-correlation pixel offset statistics confirm this directly:
     - **Straight segments (`<10 deg/s`)**: L2 Novel FG-PSNR is already higher than LIO (`16.70 vs 16.54 dB`);
     - **Turning segments (`>20 deg/s`)**: linear SLERP between 3.3 Hz keyframes cannot capture instantaneous yaw acceleration and the robot dog's gait sway, so L2 unseen views get a mean **horizontal pixel offset of `2.94 px` (p90 as high as `8.45 px`)** (200 Hz IMU only `1.36 px` / p90 `2.92 px`), and Novel PSNR on turning segments drops by `-1.50 dB` (e.g. `test_0066` at a yaw rate of 24.9°/s, only 11.65 dB).
     - A 2D translation compensation alone immediately raises L2 Novel PSNR by **`+0.84 dB`** (overtaking LIO by `+0.49 dB`).
3. **Most cost-effective next step**:
   - Fuse the **drift-free 3.3 Hz global L2 keyframe poses** with **high-frequency attitude increments from the bag (`/odom/mc_odom` at 50 Hz or gyroscope integration of `/front_lidar/imu` at 200 Hz for local interpolation between keyframes)** to get both "drift-free / ghost-free global geometry" and "high-frequency camera attitude without turning lag"; together with a finer ground `planar_atlas_texel_size=0.015` and denser frame sampling (`image_skip=2~3`), Novel FG-PSNR and SSIM are expected to rise together to the 20+ dB level.

---

## 7. Optimization #2 measured: 100 Hz fused trajectory (L2 + IMU + odometry) + fine road atlas + denser sampling (`a_plus_l2hf_20261211`)

### 7.1 Changes made
1. **100 Hz high-frequency Lie-group bridging fused trajectory** (`scripts/fuse_l2_imu_poses.py` → `results/a_plus_l2hf_20261211_poses_imu.txt`, 63,851 frames):
   - A time-offset sweep precisely located the alignment offset between L2 keyframes and the 200 Hz IMU at `+10 ms` (rotation residual on turning segments down from `0.426°` to `0.355°`, p90 only `0.580°`).
   - Between each pair of adjacent L2 keyframes $[t_k, t_{k+1}]$, **an $SO(3)$ bridge anchored at both ends by gyroscope integration of the 200 Hz `/front_lidar/imu`** (automatically cancelling constant gyro bias and fully keeping instantaneous turning acceleration and the robot dog's gait pitch/roll jitter) is used, plus **a position bridge anchored at both ends by the loss-free 50 Hz `/odom/mc_odom`**; static segments with `dt > 1.0 s` are skipped.
   - Projection check on sharp-turn frames (`turn_0066` 4.10°, `turn_0896` 5.43°): building corners and railings of `map.pcd` converge from 24–32 px misalignment to 0 px pixel-level alignment.
2. **Fine near-field road atlas & engineering detail fixes**:
   - `src/core/gs3d/planar_atlas.h/.cc`, `gs_params.h`, `gs_mapping.cc`: exposed the `planar_atlas_max_dim` setting (set to `6656` + `planar_atlas_texel_size=0.016` in this experiment, producing a `6368 × 6544` atlas, **2.4×** the ground pixel density); fixed the timestamp precision of the `cameras.json` export (`std::fixed << std::setprecision(9)`).
   - `src/core/system/slam.cc`: an external 100 Hz trajectory is automatically downsampled at 0.20 s to generate `external_kfs_` (keeping `traj_opt.txt` and the fly-through trajectory compact), while the full 100 Hz is kept for exact image interpolation.
3. **Denser frame sampling**: `image_skip` from `5 → 3` (`2,128` valid frames = `1,064` training views + `1,064` unseen views; training spacing reduced from ~1.0 m to ~0.58 m; 45 passes/view, 11,970 steps, total time 48m 39s).

### 7.2 Full-metric comparison of the three versions

| Metric | v1: single front LiDAR LIO (`a_plus_p0p1`) | v2: 3.3 Hz L2 poses + map (`a_plus_l2pose`) | **v3: 100 Hz fused + fine atlas + denser (`a_plus_l2hf`)** | v3 vs v1 |
| :--- | :---: | :---: | :---: | :---: |
| Valid training / unseen views | 698 / 698 | 639 / 639 | **1,064 / 1,064** | Parallax baseline 42% smaller |
| Ground `PlanarAtlas` resolution | `4176 × 4032` (2.5 cm) | `4432 × 4384` (2.5 cm) | **`6368 × 6544` (1.6 cm, 3,678 m²)** | 2.4× ground pixel density |
| Final Gaussians | 1,363k | 1,869k | **1,859k** | More compact and sharper |
| Trajectory residual `delta(t)` | `0.243° / 0.697 cm` | `0.243° / 0.570 cm` | **`0.141° / 0.498 cm`** | **Rotation residual -42%** |
| Unseen-view pixel offset `\|dx\| / \|dy\|` | `1.36 / 0.83 px` *(p90 2.92)* | `2.94 / 0.89 px` *(p90 8.45)* | **`0.52 / 0.30 px` *(p90 1.24)*** | **Sub-pixel alignment (-82% vs v2)** |
| **Train FG-PSNR / SSIM / LPIPS** | 19.73 / 0.426 / 0.4817 | 20.59 / 0.469 / 0.4459 | **21.02 dB / 0.495 / 0.4140** | **+1.29 dB / +0.069 / -0.0677** |
| **Novel FG-PSNR / SSIM / LPIPS** | 17.21 / 0.264 / 0.5178 | 17.09 / 0.257 / 0.4888 | **19.05 dB / 0.367 / 0.4357** | **+1.84 dB (+1.96 vs v2) / +0.103 (+39%) / -0.0821** |
| **Straight / turning Novel FG-PSNR** *(non-black pixels)* | 16.54 / 16.05 dB | 16.70 / 15.20 dB | **18.23 / 17.41 dB** *(best 22.33 dB)* | **Turning +2.21 dB vs v2** |
| **8-frame depth MAE / RMSE (m)** | 1.547 / 4.750 | 1.272 / 3.767 | **1.252 / 3.660** *(median 0.85 m)* | **MAE -19.1% / RMSE -22.9%** |

### 7.3 Visual outputs and conclusion
- Same-view comparison of the three versions: `results/a_plus_l2hf_20261211/v1_v2_v3_compare.jpg`
- 8-frame all-stage diagnostic comparisons: `results/a_plus_l2hf_20261211/gs3d/stage2_vis/` (among them `frame_0001` jumps from v1's `15.27 dB / SSIM 0.184` to `20.98 dB / SSIM 0.504`; the depth MAE of `frame_0607` drops to `0.563 m`)
- 720p fly-through video and preview: `results/a_plus_l2hf_20261211/gs3d/tour.mp4`, `results/a_plus_l2hf_20261211/tour_preview.jpg`

After two rounds of targeted optimization, the 3DGS reconstruction of the self-collected robot-dog data `data/A+小区` reaches a usable engineering level: **sub-pixel alignment across the whole scene (`0.52 / 0.30 px`), Novel FG-PSNR `19.05 dB` (best segment `22.3 dB`), median depth error `0.85 m`, no residual trails of dynamic pedestrians/cyclists, and a level, smooth 720p fly-through video**.

---

## 8. Plan A controlled ablation and the upper limit at the original `1920×1536` resolution (`a_plus_ablation_20261211`)

### 8.1 Setup
- Fixed an anti-aliasing bug in image downscaling in [src/core/gs3d/lidar_cam_sync.cc](../src/core/gs3d/lidar_cam_sync.cc): when the target resolution is smaller than the original, the default `cv::INTER_LINEAR` is replaced by `cv::INTER_AREA`.
- The same **first 280 frames as a representative segment (140 training + 140 unseen views, about 84 m, covering the starting road, a sharp turn and the innovation-center plaza)**, the same 100 Hz fused trajectory and 80 passes/view (`11,200` views) are fixed, comparing resolution, densification threshold and the `PlanarAtlas` switch as controlled variables.

### 8.2 Summary of the five controlled comparisons

| Experiment | Resolution and configuration | Final Gaussians | Train FG-PSNR / SSIM / LPIPS | **Novel FG-PSNR / SSIM / LPIPS** *(native)* | **Novel FG-PSNR in the same frequency domain @640×512** *(top/bottom half)* | Time |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| *Reference: full v3, same segment* | `640×512 INTER_LINEAR`, model shared over 625 m, 45 ep | 1.86M *(global)* | — | 18.47 dB / — / — | 18.47 dB | — |
| **A0 (640 atlas baseline)** | `640×512 INTER_AREA`, `PlanarAtlas=ON`, `thresh=0.00048` | **1,145k** | 24.48 / 0.674 / 0.300 | **20.37 dB** / 0.517 / 0.337 | **20.23 dB** (20.58 / 20.17) | 8m 40s |
| **A1 (640 atlas, denser)** | `640×512 INTER_AREA`, `PlanarAtlas=ON`, `thresh=0.00026` | 1,956k | 24.60 / 0.681 / 0.293 | 20.34 dB / 0.515 / 0.333 | 20.20 dB (20.54 / 20.15) | 9m 40s |
| **A2 (640 pure 3DGS)** | `640×512 INTER_AREA`, **`PlanarAtlas=OFF`**, `thresh=0.00026` | 4,249k | **26.73 / 0.784 / 0.191** | 20.16 dB / **0.525** / **0.267** | 20.04 dB (20.55 / 19.89) | 9m 15s |
| **A4 (1280 pure 3DGS)** | **`1280×1024 INTER_AREA`**, `PlanarAtlas=OFF`, `thresh=0.00030` | 5,296k | 23.71 / 0.700 / 0.254 | 18.04 dB / 0.428 / 0.327 | 18.67 dB (19.21 / 18.50) | 11m 30s |
| **A3b (1920 original)** | **`1920×1536 original, no scaling`**, `PlanarAtlas=OFF`, `thresh=0.00038` | 4,748k | 21.31 / 0.607 / 0.343 | 16.72 dB / 0.376 / 0.407 | 17.89 dB (18.25 / 17.84) | 13m 59s |

*(Note: another run, A3, set `offline_max_gaussians=6M`, which unexpectedly triggered the per-round limit `kMaxAddPerRound=50,000` in `gaussian.cpp:1800`, so it only grew to 1.36M Gaussians; A3b changed it to `0` and densified naturally to 4.75M.)*

### 8.3 Visual and engineering conclusions (2× zoomed comparison in `results/a_plus_ablation_20261211/ablation_final_compare.jpg`)
1. **`INTER_AREA` anti-aliasing + sufficient training of a local block gives the largest gain (`+1.90 dB`)**: on the same segment, A0 jumps from the full v3's `18.47 dB` Novel FG-PSNR to **`20.37 dB`**, with SSIM `0.517` and LPIPS down to `0.337`. This shows that **independent training per spatial block** in large scenes (giving every 100 m its own 1–2 million Gaussians and 80 passes) combined with `INTER_AREA` downscaling is the most robust way to raise the score.
2. **Visible detail: `1280×1024` / `1920×1536` clearly beat `640×512`**: at 2× zoom, A4 (`1280`) and A3b (`1920`) are almost identical to the 1920p ground truth on the "Zhongguancun Robot" (中关村机器人) sign lettering, the glass revolving door, awning louvers, vehicle license plates, water buckets and stone joints of buildings; `1280×1024` is already close to the original sharpness to the eye, and its metrics are better than `1920×1536` across the board (native PSNR +1.32 dB, LPIPS -0.080).
3. **Why is the numerical PSNR of the original `1920×1536` lower than `640×512`?**
   - Physics: the same `0.14°` attitude residual is only `0.5 px` at `640`, but becomes **`1.5–2.5 px`** at `1920`; on high-frequency asphalt grain in the very near field (<1.5 m), the SH-3 of pure 3DGS overfits sub-millimeter grain into view-dependent purple-green color blotches (see the bottom left of row 3 of `ablation_final_compare.jpg`), dragging down the global pixel-level PSNR.
4. **Recommended best engineering combinations**:
   - **For metrics + compact storage / real-time fly-through**: **`640×512 (INTER_AREA)` + `PlanarAtlas=ON`** (A0, only 1.14 million Gaussians per 84 m, Novel `20.37 dB`, clean road surface without blotches); for the best look at `640` with enough GPU memory, use **pure 3DGS (A2, Novel LPIPS `0.267`, SSIM `0.525`)**.
   - **For the best visible high-definition quality (sharp buildings/signs/vehicles)**: **`1280×1024 (INTER_AREA)` + spatial blocks + ground `PlanarAtlas=ON` kept** (`1280` gives near-original building sharpness, while the ground `PlanarAtlas` suppresses the SH-3 purple blotches on near-field asphalt and halves the Gaussian count).

---

## 9. Final product measured: full 625 m `1280×1024 + PlanarAtlas=ON` high-definition version (v4: `a_plus_l2hf_1280_20261211`)

### 9.1 280-frame pilot verification (A5: `1280×1024 + PlanarAtlas=ON`)
The combination "`1280×1024 INTER_AREA` + ground `PlanarAtlas=ON`" was verified on the 280-frame representative segment (see `results/a_plus_ablation_20261211/a5_compare_grid.jpg`):
- Building sharpness in the top half is identical to A4 pure 3DGS (`19.21 dB` at `@640` for both); signs, the glass revolving door and license plates are sharp;
- The purple-green blotches of A4 on very-near-field asphalt are completely removed; the bottom-half road surface improves by **`+0.86 dB`** (`18.50 → 19.36 dB`); native 1280p Novel FG-PSNR reaches **`18.54 dB`** (**`19.18 dB`** at `@640`, `+0.51 dB` vs A4); the final Gaussian count is halved to **`2.45 million`** (`-53.7%`).

### 9.2 Evolution of the four full 625 m versions (v1 → v4)

| Version | Core approach | Resolution | Final Gaussians | Train FG-PSNR / SSIM / LPIPS | **Novel FG-PSNR / SSIM / LPIPS** *(native)* | Novel FG-PSNR in the same frequency domain `@640×512` |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **v1** (`a_plus_p0p1`) | Single front LiDAR LIO + loop closure | `640×512` (`INTER_LINEAR`) | 1,363k | 19.73 / 0.426 / 0.4817 | 17.21 / 0.264 / 0.5178 | 17.21 dB |
| **v2** (`a_plus_l2pose`) | 3.3 Hz L2 poses + dual-LiDAR map | `640×512` (`INTER_LINEAR`) | 1,869k | 20.59 / 0.469 / 0.4459 | 17.09 / 0.257 / 0.4888 | 17.09 dB |
| **v3** (`a_plus_l2hf`) | 100 Hz fused poses + denser sampling + fine atlas | `640×512` (`INTER_LINEAR`) | 1,859k | 21.02 / 0.495 / 0.4140 | 19.05 / 0.367 / 0.4357 | 19.05 dB |
| **v4 (`a_plus_l2hf_1280`)** | **100 Hz fused + `INTER_AREA` + `1280p` + `PlanarAtlas=ON`** | **`1280×1024`** *(4× pixels)* | **2,465k** | **21.03 / 0.482 / 0.4158** | **19.19 dB / 0.386 / 0.4352** *(new best on all metrics!)* | **19.89 dB** *(Top 19.20 / Bot 20.75, **+2.68 dB vs v1**)* |

### 9.3 Final deliverables
- **2× high-definition visual comparison** (plaza sign, vehicles at the start, mid-section buildings and dynamic cyclist removal, parking area and pylon at the end): `results/a_plus_l2hf_1280_20261211/hd1280_vs_640_compare.jpg`
- **720p fly-through video and preview frames**: `results/a_plus_l2hf_1280_20261211/gs3d/tour.mp4`, `results/a_plus_l2hf_1280_20261211/tour_preview.jpg`
- **Full 3DGS point cloud and ground differentiable atlas**: `results/a_plus_l2hf_1280_20261211/gs3d/point_cloud.ply` (2.465 million Gaussians), `results/a_plus_l2hf_1280_20261211/gs3d/planar_atlas/` (65 ground Super-Planes, `3,678 m²`, `6368×6544`)
- **Reproduction config and log**: `results/a_plus_l2hf_1280_20261211.yaml`, `results/a_plus_l2hf_1280_20261211_run.log`
