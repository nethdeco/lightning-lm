# Next-Phase Evolution Design and Priority Plan for NDT-Anchored 3DGS and Large-Plane Texturing (PlanarAtlas)

- **Date**: 2026-12-10
- **Related design documents**:
  - `design/large_scale_3dgs_optimization.md`
  - `design/planar_ndt_textured_splatting.md`
  - `design/outdoor_campus_3dgs_psnr_depth_research.md`
- **Scope**: one unified pipeline for all scenes: outdoor campuses (`S3E_Square_2`, `VBR`, `UoSM-Campus`, `A+ residential area`) and urban street scenes (`FAST-LIVO2 CBD_Building_01`, `Retail_Street`)

---

## 1. Current empirical evaluation and core problems

Based on the latest end-to-end re-test results on 5 datasets (6 configurations):
1. **NDT initialization and local anchoring (NDT-Anchored 3DGS)**: the conclusion clearly holds. On `CBD_Building_01` (Novel `27.58 / 0.909 / 0.0380`) and `Retail_Street` (Novel `24.85 / 0.794 / 0.0627`) it clearly outperforms the original Gaussian-LIC and Gaussian-LIC2, and the rendered depth MAE converges to `0.187–0.390 m`.
2. **Large NDT plane modeling (`Super-Plane + PlanarAtlas`)**:
   - **Outdoor ground-only mode** is proven to be strongly effective: on `S3E` / `VBR` / `UoSM` it cuts the Gaussian count by **16.8%–20.5%** while improving `FG_PSNR` / `FG_Inner` and depth accuracy across the board;
   - **Mode including walls (`Retail_Street`)** currently has a structural bottleneck: ~24% Gaussian compression and excellent depth (`0.190 m`), but Novel PSNR (`24.74–24.78 dB`) is slightly below pure 3DGS (`24.85 dB`).

The main bottlenecks currently limiting overall accuracy, geometric fit and cross-scene robustness fall into **4 categories**:
1. **Limits of `PlanarAtlas` hybrid rendering and the rigid-plane assumption**: the post-processing soft Z-buffer misjudges front/back occlusion; binary hard hole-cutting causes seams at glass/relief edges; the strict coplanarity assumption cannot fit gently sloped roads and slightly uneven walls.
2. **Ceiling of the outdoor volume-rendering expected-depth error (~1.2 m)**: no surface concentration constraint or exact ray-intersection depth; semi-transparent tree crowns and airborne floaters bias the mean depth.
3. **Single-scale NDT voxels, no LiDAR anchors for distant scenery, and overfitting in urban scenes**: the fixed `0.5 m` voxel compromises between fine structures and large planes; distant scenery `>50 m` relies on PromptDA blind-spot completion; pure 3DGS on `Retail_Street` has a `5.0 dB` Train–Novel gap and bloats to 2.16 million Gaussians.
4. **SAM 3 false detections in edge cases**: very dark indoor ceilings misclassified as sky (`UoSM`), a human statue in a plaza misclassified as a dynamic pedestrian (`S3E`).

---

## 2. Priority overview matrix

> Prioritization criteria: ranked by combining **expected metric gain (PSNR / LPIPS / depth MAE / Gaussian compression)**, **change complexity and regression risk**, and **cross-scene generality**.

| Priority | ID | Improvement | Core benefit | Modules involved | Estimated effort | Risk |
| :---: | :---: | :--- | :--- | :--- | :---: | :---: |
| **P0** | P0-0 | **Standalone offline point-cloud dynamic object removal (`DynamicPointFilter`)** (multi-keyframe 3D DDA ray-traversal visibility filtering, decoupled from 3DGS) | Removes pedestrian/vehicle trails in `global.pcd` at the source; protects road NDT/PlanarAtlas from being broken up; eliminates cross-frame ghost `map_depth`; cleans the map assets | `src/core/maps/dynamic_point_filter.{h,cc}`, `src/core/system/slam.{h,cc}`, `src/CMakeLists.txt` | 0.5–1 day | Low |
| **P0** | P0-1 | **Early-Z depth-truncated blending inside the CUDA rasterizer** (replacing the image-space soft Z-buffer) | Fixes front/back occlusion misjudgment, black edge seams and background bleed-through at the root; clearly improves `PlanarAtlas` wall and ground quality | `src/core/gs3d/rasterizer/cuda_rasterizer/{forward,backward,rasterizer_impl}.{h,cu}`, `renderer.cpp`, `planar_atlas.cc` | 1–2 days | Medium |
| **P0** | P0-2 | **Geometric gating protection for SAM 3 sky/pedestrian masks** (no false carving in dark indoor scenes + exemption for static statues) | Eliminates false carving of the dark `UoSM` ceiling and blurring of the static `S3E` statue; almost zero cost | `src/core/gs3d/gs_mapping.cc`, `ndt_anchor.cc` | 0.5 day | Low |
| **P0** | P0-3 | **Enable Mip-Splatting 3D filtering + Opacity/SH regularization in urban scenes + re-verify the fixed Planar** | Narrows the 5 dB overfitting gap on `Retail_Street`, cuts the pure-3DGS Gaussian count by 25–35%, confirms the real ceiling of Planar with walls | `config/default_fastlivo2{_planar,}_gs.yaml`, `gaussian.cpp` | 0.5 day | Low |
| **P1** | P1-1 | **Differentiable continuous opacity map `alpha_atlas_` for `PlanarAtlas`** (replacing warm-start binary hard hole-cutting) | Glass/reflections/door-frame reliefs smoothly yield to 3DGS automatically in Stage-2, breaking the Novel PSNR ceiling with walls | `src/core/gs3d/planar_atlas.{h,cc}`, `planar_atlas_kernel.cu`, `gaussian.cpp` | 1–2 days | Medium |
| **P1** | P1-2 | **RaDe-GS / Median Depth ($T=0.5$) + Depth Distortion Loss + LiDAR Free-Space carving** | Brings the `S3E` / `VBR` depth MAE from `1.16–1.20 m` down to **0.3–0.6 m** and fully clears invisible fog blobs in tree crowns/wall corners | `src/core/gs3d/rasterizer/cuda_rasterizer/{forward,backward}.cu`, `gaussian.cpp` | 2–3 days | Medium-high |
| **P1** | P1-3 | **Multi-level mipmaps (3–4 levels) + grazing-angle anisotropic filtering for `PlanarAtlas`** | Eliminates aliasing flicker on road surfaces at 20–60 m, improves Novel SSIM/LPIPS in large outdoor scenes | `src/core/gs3d/planar_atlas.{h,cc}`, `planar_atlas_kernel.cu` | 1 day | Low |
| **P2** | P2-1 | **2.5D height residual map (displacement map, ±10 cm) for `PlanarAtlas`** | A single plane fits gentle road slopes, curbs and slightly uneven walls, greatly reducing the number of plane pieces and seams | `src/core/gs3d/planar_atlas.{h,cc}`, `planar_atlas_kernel.cu` | 2–3 days | Medium |
| **P2** | P2-2 | **Multi-scale adaptive NDT voxels (`0.25 / 0.5 / 1.0 m`)** | Combines compact merging of large planes with sharp edges for poles/door frames/car bodies, improving initialization quality | `src/core/gs3d/ndt_anchor.{h,cc}`, `gs_params.h` | 2 days | Medium |
| **P2** | P2-3 | **Multi-view visual triangulation of distant anchors beyond LiDAR range (50–150 m)** | Replaces unreliable PromptDA extrapolation in distant blind spots, reduces `FreeCompletion` floaters and improves PSNR on distant buildings | `src/core/gs3d/ndt_anchor.cc`, `gs_mapping.cc` | 2–3 days | Medium |
| **P3** | P3-1 | **Evaluation and system loop closure**: out-of-sequence cross-trajectory novel-view evaluation + trajectory ATE RMSE benchmark + write-back of learned spatio-temporal extrinsics | Verifies the large-extrapolation advantage of large planes; completes the localization comparison with FAST-LIVO2; closes the mapping–calibration loop | `src/core/gs3d/gaussian.cpp`, evaluation scripts | 1–2 days | Low |

---

## 3. Detailed technical plans per priority

### P0: implement immediately (immediate effect, removes known structural distortions)

#### P0-0: Standalone offline point-cloud dynamic object removal (`DynamicPointFilter`, decoupled from 3DGS)
- **Current problem**: `LaserMapping::GetGlobalMap` only concatenates and voxel-downsamples the loop-closed keyframe clouds, so moving pedestrians, cars, cyclists etc. leave many floating trail points in `global.pcd`. This not only pollutes the navigation/localization point-cloud map assets but also causes downstream:
  1. Road `0.5 m` NDT voxels polluted by dynamic trail points degrade from `PLANAR` to `VOLUMETRIC`, punching holes in the `PlanarAtlas` ground;
  2. After a pedestrian passes, `map_depth` of other frames projects 2–5 m floating "ghost depth" onto empty road, contaminating both PromptDA and the Tier-1 LiDAR ground-truth depth supervision;
  3. Floating dynamic points occlude the real static walls/road behind them (false occlusion).
- **Design** (pure C++17 + Eigen + PCL + OpenMP, in `src/core/maps/dynamic_point_filter.{h,cc}`, zero Torch/CUDA/3DGS dependencies, works with spinning Velodyne/Ouster and non-repetitive solid-state Livox LiDARs):
  1. **Build a 0.15 m fine voxel map index + local plane normals from 0.50 m parent voxels**: index only voxels actually occupied by `global_cloud` (~150–400k voxels); compute the local surface normal $\mathbf{n}$ and the planarity flag `is_planar` by PCA of the `0.50 m` parent voxel.
  2. **Multi-keyframe 3D DDA ray-traversal visibility voting (DUFOMap idea)**:
     - For each keyframe $k$, transform `kf->GetCloud()` (IMU frame) into the world frame; the sensor origin is $\mathbf{o}_k = (\mathbf{T}_{w,\text{imu}}^{(k)}\mathbf{T}_{\text{imu},\text{lidar}}).\mathbf{t}$;
     - **Pass A (hits and self-protection)**: record hit voxels `occ_votes++` (deduplicated per keyframe), and mark the hit voxels and their 26-neighborhood as self-protected for this frame (rays of this frame may not wrongly carve this frame's own surface);
     - **Pass B (3D Amanatides-Woo DDA traversal)**: after deduplicating rays by end voxel, step from `r_start` to $r - \max(d_p,\; \alpha_r r)$ (default $d_p=0.25\text{ m},\; \alpha_r=0.025$); if an occupied map voxel is hit that is not self-protected for this frame, and for planar voxels the non-grazing condition $|\mathbf{d}\cdot\mathbf{n}| \ge \sin(10^\circ)$ holds, count `free_votes++`.
  3. **Conservative dynamic decision + 1-step non-planar neighborhood cleanup**:
     - A core dynamic voxel must satisfy `free_votes >= min_free_votes` (default 2) and `free_votes >= free_to_occ_ratio * occ_votes` (default 1.5; raised to `3.0x` for frequently observed static voxels with `occ_votes > 4`, 100% protecting thin lamp posts, branches and static statues);
     - Optionally expand 1 step into non-planar, weakly supported (`occ_votes <= 2 && free_votes >= 1`) 26-neighbors to clean up residue around pedestrians' feet/outlines.
  4. **Single integration point in `SlamSystem::SaveMap`**: run once before writing `global.pcd`, splitting the `TiledMap` and passing data to `BuildOfflineFromNDT` (filter only once to avoid repeated computation); switchable with YAML `system.remove_dynamic_points` and tunable via `dynamic_filter:` parameters.
- **Acceptance criteria**:
  - Processing time per scene `< 3 s` (OpenMP multithreaded);
  - Removal rate `> 90%` for moving pedestrian/vehicle trails on the roads of `VBR campus_train1_04` and `S3E_Square_2`, with a false removal rate `< 0.5%` for static road, building facades, parked cars and the `S3E` plaza statue.

#### P0-1: Early-Z depth-truncated blending inside the CUDA rasterizer
- **Current problem**: `PlanarAtlas::CompositeHybrid` (`src/core/gs3d/planar_atlas.cc:499-523`) blends, after full 3DGS rasterization, using only the per-pixel mean depth `d_fg` and `hit.depth` with `sigmoid((hit.depth + 0.08 - d_fg) / 0.025)`. If a pixel has both "railings/leaves in front of the plane" and "building Gaussians behind the plane", the mean `d_fg` lands at a wrong depth, so the foreground disappears or the background shows through.
- **Design**:
  1. In `renderer.cpp`, when `use_planar` is enabled, first run `planar_atlas_->IntersectRays(...)` to get an `[H, W]` termination depth buffer `plane_depth` (`1e9f` where nothing is hit);
  2. Pass `const float* plane_depth` as an optional read-only pointer into `CudaRasterizer::Rasterizer::forward` and `backward` (`forward.cu` / `backward.cu`);
  3. In the ordered Gaussian traversal loop of `renderCUDA`, test each pixel by depth $z_i$: if $z_i > d_{\text{plane}}(x, y) + \epsilon_{\text{z}}$ (suggested $\epsilon_{\text{z}} = 0.03\text{ m}$), `break` immediately to stop accumulating further background Gaussians for that pixel (also recording `n_contrib` so `backward` stays strictly aligned);
  4. The final color and depth compositing simplifies to physically exact front-to-back transparency compositing:
     $$C_{\text{hyb}} = C_{\text{fg}} + T_{\text{fg}} \cdot C_{\text{plane}}, \qquad D_{\text{hyb}} = D_{\text{raw,fg}} + T_{\text{fg}} \cdot d_{\text{plane}}$$
     Back-propagation directly reuses the `dL_dfinal_T` path already verified to an accuracy of `< 5e-4`, and skipping the many Gaussians behind walls also **speeds up forward and backward rasterization**.
- **Acceptance criteria**:
  - Finite-difference check of forward/backward gradients with `plane_depth` truncation: relative error `< 1e-3`;
  - `Retail_Street (Planar-Hybrid)` Novel PSNR matches and exceeds pure 3DGS (target `>= 24.90 dB`, LPIPS `< 0.064`), rendering speed up `>= 10%`.

#### P0-2: Geometric gating protection for SAM 3 sky/pedestrian masks
- **Current problems**:
  1. In dark indoor corridor frames of `UoSM-Campus` (e.g. `frame_0599`, `frame_0994`), the whole image is so dark that SAM 3 misclassifies the ceiling as sky (`avg_sky=20.8%`);
  2. A human statue in the middle of the `S3E_Square_2` plaza is mislabeled as a dynamic target by the `"person"` text prompt, so its edges become blurred after multi-view masking.
- **Design** (lightweight geometric gating in `gs_mapping.cc` after loading the SAM 3 masks, no need to re-run SAM 3):
  1. **Sky geometry + illumination gating**: for pixels with `sky_mask == 1`, force them to `0` (not sky) if any of the following holds:
     - the 5 cm global static LiDAR map depth `map_depth` has a valid near/mid-range return (e.g. `0.3 m < map_depth < 35.0 m`) and the LiDAR coverage of the surrounding $5\times 5$ neighborhood is `> 40%` (clearly a solid ceiling or white wall, not a stray projection noise point);
     - the mean gray level of the whole frame is `< 0.08` (very dark indoor/tunnel frames are assumed to have no outdoor sky).
  2. **Static sculpture exemption gating**: for each connected component of `dynamic_mask`, check the share of valid `map_depth` inside it in the global static voxel map and its cross-view photometric consistency (if more than `60%` of the component's pixels hit already built static `NDT` voxels and the 3D points remain dense after multi-frame static filtering, classify it as a static object such as a statue/mannequin and remove it from `dynamic_mask`).
- **Acceptance criteria**: `sky_mask` false detection rate on `UoSM` corridor frames `< 1%`; the `S3E` plaza statue stays complete and sharp while moving pedestrians are still 100% removed.

#### P0-3: Anti-overfitting tuning for urban scenes + full re-verification of the fixed version
- **Current problem**: pure 3DGS on `Retail_Street` reaches Train `29.87 dB` vs Novel `24.85 dB` (5.0 dB gap, 2.16 million Gaussians); and `Retail_Street (Planar)` and `UoSM` are still the outputs from before the `08:41` final-round pruning fix.
- **Design**:
  1. Re-test `Retail_Street (Planar)` and `UoSM-Campus` with the current `bin/run_slam_offline` that has the final-round pruning fix, and update the unified baseline table;
  2. On `config/default_fastlivo2_gs.yaml` and `config/default_fastlivo2_planar_gs.yaml`, verify the already implemented `use_mip_filter: true` (Mip-Splatting 3D filtering) and introduce a lightweight Opacity L1 sparsity regularization (e.g. `lambda_opac_reg = 0.001`) and a high-order SH decay regularization.
- **Acceptance criteria**: `Retail_Street` Gaussian count back within `1.3–1.6 million`, Novel PSNR `>= 24.90 dB`, Train–Novel gap narrowed by `>= 0.5 dB`.

---

### P1: core breakthroughs (sub-meter depth and image quality on complex facades across the board)

#### P1-1: Differentiable continuous opacity map `alpha_atlas_` for `PlanarAtlas`
- **Design**:
  1. Add a low-resolution differentiable opacity parameter `alpha_logit_` (`[1, 1, H_a/4, W_a/4]`) to `PlanarAtlas`, initialized from the warm-start residual (low initial values for high-residual glass/reliefs, high initial values for clean walls/ground);
  2. Extend the compositing formula to:
     $$C_{\text{hyb}} = C_{\text{fg}} + T_{\text{fg}} \cdot \alpha_{\text{plane}} \cdot C_{\text{plane}} + T_{\text{fg}} (1 - \alpha_{\text{plane}}) \cdot C_{\text{bg}}$$
     (combined with the Early-Z of P0-1, the background is hard-truncated only at pixels with $\alpha_{\text{plane}} > 0.9$; semi-transparent / cut-out areas let background 3DGS render through);
  3. Add a lightweight binarization-encouraging regularizer $\mathcal{L}_{\text{bin}} = \lambda_{\text{bin}} \cdot \text{mean}(\alpha(1-\alpha))$, pushing planes to converge to clean "solid surface + transparent openings" and avoiding global semi-transparent blur.
- **Acceptance criteria**: artifacts at glass shop windows and door-frame edges on `Retail_Street (Planar)` essentially disappear, and Novel PSNR consistently exceeds pure 3DGS.

#### P1-2: RaDe-GS / Median Depth + Depth Distortion + LiDAR Free-Space carving (tackling outdoor depth)
- **Design**:
  1. **Median Depth ($T=0.5$) and ray-intersection depth**: in `forward.cu`, record the median depth $D_{\text{med}}$ where the transmittance first crosses `0.5` (or, following RaDe-GS, replace the Gaussian center depth $z_i$ with the depth $z_i(\mathbf{r})$ of the maximum-response point of the ray on the local Gaussian ellipsoid), fully removing depth steps caused by tilted elongated Gaussians;
  2. **Depth Distortion Loss**: in `forward.cu/backward.cu`, accumulate two-channel prefix sums online in the 2DGS / Mip-NeRF 360 form and compute $\mathcal{L}_{\text{dist}} = \sum_{i,j} w_i w_j |z_i - z_j|$ (weight `0.005–0.01`), forcing the volume-rendering weights of each ray to collapse onto a single thin surface;
  3. **LiDAR Free-Space carving**: for pixels with 5 cm LiDAR ground-truth depth $D_{\text{lidar}}$, penalize in the rasterizer the accumulated opacity $1 - T(D_{\text{lidar}} - 0.15)$ at depths strictly smaller than $D_{\text{lidar}} - 0.15\text{ m}$, directly carving away airborne floaters and fog at the front of tree crowns.
- **Acceptance criteria**: the 8-frame depth MAE of `S3E_Square_2` and `VBR` drops from `1.16–1.20 m` to **`0.35–0.65 m`**, while Non-Sky Novel PSNR rises rather than falls.

#### P1-3: Multi-level mipmaps + grazing-angle anisotropic filtering for `PlanarAtlas`
- **Design**:
  1. Upgrade the two-level `tex_coarse_` / `tex_fine_` structure to a 4-level mip pyramid (`1×, 1/2×, 1/4×, 1/8×`); in `planar_atlas_kernel.cu`, compute the major/minor axis footprint lengths $(\sigma_{\max}, \sigma_{\min})$ directly from the screen-space Jacobian of the ray's $(u, v)$, $J = \frac{\partial (u,v)}{\partial (x,y)}$;
  2. `mip_level` is set by the minor axis $\log_2(\sigma_{\min})$; when the aspect ratio $\sigma_{\max}/\sigma_{\min} > 2$, take 2–4 lightweight anisotropic taps along the major axis (with direct back-propagation into the texture).
- **Acceptance criteria**: no moiré or flicker on distant low-grazing-angle road surfaces (20–60 m); clearly better temporal stability in fly-through videos (`tour.mp4`).

---

### P2: architecture upgrades (for larger scales and more complex terrain)

#### P2-1: 2.5D height residual map (displacement map) for `PlanarAtlas`
- **Design**: attach a `1/4`-resolution height residual map `disp_atlas_` to each `Super-Plane` (range `±0.10 m`, initialized directly from the projection of the 5 cm global LiDAR cloud, with a smoothing TV constraint); after hitting the base plane in `planar_atlas_kernel.cu`, run 2 steps of parallax mapping to correct the intersection $(u, v, d)$.
- **Value**: gentle outdoor road slopes, curbs and slightly uneven brick walls are no longer cut into pieces or lose their fit because of the `0.06 m` RMS threshold.

#### P2-2: Multi-scale adaptive NDT voxels (`0.25 / 0.5 / 1.0 m`)
- **Design**: in `NDTAnchorMap::Build`, first aggregate at `1.0 m`, then recursively subdivide voxels whose eigenvalues meet neither the strong-planar nor the strong-linear criterion and that have enough points into `0.5 m → 0.25 m`. Large planes are represented directly with coarse `1.0 m` voxels (greatly reducing anchor and child-Gaussian overhead), while lamp posts/window frames/vehicle edges are automatically refined to `0.25 m` (preventing mixed voxels from degrading to `VOLUMETRIC`).

#### P2-3: Multi-view visual triangulation of distant anchors beyond LiDAR range (50–150 m)
- **Design**: for regions of training keyframes that are `~sky_mask & ~dynamic_mask` and have no valid `map_depth`, use feature matching between adjacent keyframes + triangulation with the known poses (rejecting outliers with reprojection error `> 1.5 px` or triangulation parallax angle `< 1.5°`) to generate reliable distant 3D anchors, replacing the `FreeCompletion` Gaussians that rely heavily on PromptDA inference.

---

### P3: evaluation system and system loop closure

#### P3-1: Cross-trajectory generalization evaluation, localization benchmarking and spatio-temporal calibration loop
1. **Out-of-sequence novel-view evaluation**: extract fully independent test segments from road sections with loops / multiple passes (e.g. train on the outbound run, test on the return run, or laterally shifted camera viewpoints) to quantitatively verify the large-viewpoint extrapolation advantage of `NDT-Anchored + PlanarAtlas` over pure 3DGS;
2. **Localization accuracy (ATE RMSE) benchmarking**: on `S3E` (`alpha_gt.txt`) and `VBR` (`campus_train1_gt.txt`), automatically compute the trajectory ATE RMSE of Faster-LIO + Loop Closing and FAST-LIVO2 to complete the side-by-side comparison table;
3. **Spatio-temporal extrinsic write-back**: serialize the 7-DoF extrinsic residual (`rot / trans / dt_img`) that converges stably in Stage-2 to `calibrated_extrinsic.yaml`, which can be fed directly back into the front end or used for a second run.

---

## 4. Suggested iteration rhythm and regression set

Verify every change on the following unified regression set (to avoid over-tuning to one scene):
- **Urban scenes**: `FAST-LIVO2 / CBD_Building_01`, `Retail_Street` (pure 3DGS + Planar-Hybrid)
- **Large outdoor campuses**: `S3E_Square_2`, `VBR campus_train1_04`, `UoSM-Campus UF-01-D`
- **Unified reported metrics**: Full / Static Non-Sky `FG_PSNR` & `FG_Inner`, SSIM, LPIPS, 8-frame rendered depth vs 5 cm LiDAR `MAE / RMSE`, final Gaussian count + atlas GPU memory, end-to-end time.

**Recommended implementation order**:
1. **Sprint 1 (all of P0, ~2–3 days)**: `P0-0` (standalone offline point-cloud dynamic removal `DynamicPointFilter`) + `P0-2` (SAM 3 geometric gating) + `P0-3` (urban Mip/regularization and re-test of the fixed version) + `P0-1` (CUDA Early-Z depth-truncated blending);
2. **Sprint 2 (P1 core, ~4–5 days)**: `P1-1` (`alpha_atlas_` differentiable opacity map) + `P1-2` (Median/RaDe depth + Distortion + Free-Space carving) + `P1-3` (multi-level mip / anisotropic filtering);
3. **Sprint 3 (P2/P3 as needed)**: depending on measured bottlenecks in campus and urban scenes, prioritize `P2-1` (2.5D height residual) and `P2-3` (distant visual triangulation), and complete the `P3-1` evaluation loop.
