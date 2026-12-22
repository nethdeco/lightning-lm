# Outdoor Campus 3DGS Reconstruction: Research on PSNR Improvement and LiDAR Depth Fitting, with a Phased Design

- **Date**: 2026-12-09
- **Target scenes**: large-scale outdoor campus / university scenes (`S3E-Campus`, `VBR-Campus`, `UoSM-Campus`, `A+ residential area`, etc.)
- **Design constraint**: **do not model sky geometry** (`skybox_points_num = 0`; no sky sphere shell or mid-air sky floaters are generated in the PLY asset, keeping the 3D map asset clean and compact and the depth free of sky contamination)
- **Code involved**:
  - `src/core/gs3d/depth_completer.{h,cpp}`
  - `src/core/gs3d/ndt_anchor.{h,cc}`
  - `src/core/gs3d/camera.h`, `src/core/gs3d/gs_params.h`, `src/core/gs3d/gs_mapping.cc`
  - `src/core/gs3d/gaussian.{h,cpp}`
  - `src/core/gs3d/planar_atlas.{h,cc}`
  - `src/core/gs3d/rasterizer/cuda_rasterizer/{rasterizer_impl.h,rasterizer_impl.cu,backward.h,backward.cu}`

---

## 1. Current-state diagnosis and root causes

Based on the measured logs, training curves and per-frame `stage1_vis` / `stage2_vis` comparison images of `data/s3e_campus_gs/` (Val PSNR 20.49 dB, Gaussians bloated to 3.005 million, depth error `vs 5cm LiDAR` MAE 2.65–4.79 m / RMSE 4.52–7.97 m) and `data/vbr_campus_train1_04_gs/` (Val PSNR 24.38 dB), 5 core bottlenecks were identified:

1. **Unbounded Voronoi spreading in the PromptDA pre-processing contaminates the sky (P0)**:
   - `buildDensePromptDepth` in `src/core/gs3d/depth_completer.cpp` performs an unbounded `cv::distanceTransform` nearest-neighbor fill for all pixels without a LiDAR return, so the depth of near street lamps / tree crowns (3–8 m) floods the entire sky region.
   - The Step-3 Free blind-spot completion in `src/core/gs3d/ndt_anchor.cc` then generates large numbers of mid-air floaters at 3–10 m in the sky (a single `s3e_campus` frame shows `Free=103,054`, far more than `Planar=67,382`), damaging both cross-view PSNR and depth accuracy.
2. **Stage-2 discards the 5 cm LiDAR ground-truth depth supervision, and the sky dome blows up the expected depth (P0)**:
   - `src/core/gs3d/gs_mapping.cc` uses `promptda_map` directly as `cam->original_depth_`, discarding the accurate 5 cm `map_depth`; `promptda_map` itself already has 2.34 m MAE relative to the 5 cm map.
   - The `R = 450 m` sky sphere shell takes part in the alpha-blending depth integral: as long as tree tops / building edges have 5% residual transmittance, the expected depth is biased by `+22.5 m`.
   - The depth loss uses a linear metric Huber and decays to 0.25× at `t >= 0.6`, so in many scenes `ema_depth` actually rises again late in training (`s3e`: 0.384 → 0.424, `vbr`: 0.415 → 0.485).
3. **Forward/backward inconsistency in back-propagation of the CUDA normalized expected depth (P0)**:
   - `forward.cu` outputs the normalized expected depth $D_{\text{norm}} = \frac{\sum w_i z_i}{1 - T_{\text{final}}}$, and `rasterizer_impl.cu` stores the normalized result in `imgState.pixel_depth`.
   - `backward.cu`, however, subtracts the unnormalized prefix sum `sampled_ad` directly from the normalized `pixel_depth`, and omits the $1/(1-T_{\text{final}})$ scaling and the quotient-rule term for the derivative with respect to $T_{\text{final}}$, so the depth gradients of all semi-transparent pixels (edges, sparse initialization, PlanarAtlas foreground layer) are biased.
4. **Ground aliasing, poor slope handling and interference from dynamic objects (P1)**:
   - `planar_atlas.cc` hard-codes `g_mu.z() < 0.8` to classify ground, which cannot handle outdoor campus ramps and plazas with elevation changes >1 m; long gentle slopes easily exceed the RMS threshold after merging and are discarded.
   - Grazing-angle road surfaces lack Mip-Splatting anti-aliasing; dynamic objects such as pedestrians / vehicles have no mask suppression, producing ghosting and floating depth blobs above the road.
5. **Outdoor backlight/shadow dynamic range exceeds the global 3×4 exposure model (P1)**:
   - The per-frame affine exposure `delta_e` in `gaussian.cpp` is limited to `[-0.18, 0.18]` and spatially uniform, so it cannot represent local tone differences between a strongly backlit sky and dark tree shade in the same frame.

---

## 2. Per-element treatment strategy (no-sky-modeling principle)

### 2.1 Sky (not modeled, sky floaters fully cleaned) and dynamic pedestrians (removed with SAM 3 semantics)
- **Disable the sky sphere shell**: outdoor campuses default to `skybox_points_num: 0`; the PLY map asset contains only the real 3D static scene.
- **SAM 3 offline batch semantic segmentation (main path, `use_sam3_masks: true`)**:
  - A standalone worker script `scripts/sam3_mask_worker.py` (running in the isolated environment `/data/gaoxiang/Code/starVLA/.venv-sam3/bin/python` + local weights `/data/gaoxiang/Code/starVLA/playground/Pretrained/sam3`, `HF_HUB_OFFLINE=1`) is called automatically in batches by the C++ `gs_mapping.cc` during Stage-1 and releases 100% of GPU memory on exit (results are cached in `<save_path>/sam3_cache/` and reused automatically);
  - Each batch shares the visual encoder features of `model.get_vision_features()` and outputs both an accurate `sky_mask` (`"sky"`) and a `dynamic_mask` (`"person"`, dilated with a 5 px ellipse to cover edges and small shadows at the feet);
  - If SAM 3 is not enabled, it falls back automatically to the dependency-free geometric + photometric sky estimate `NDTAnchorMap::EstimateSkyMask`.
- **Key differences between sky and pedestrian handling**:
  1. **Preventing PromptDA contamination**: `sky_mask` pixels are filled with a far depth `d_far = clamp(1.25 * p98_lidar, 35m, 65m)`; for `dynamic_mask` pixels the single-frame / map LiDAR depth is cleared, so pedestrian ranges do not disturb the background.
  2. **Isolating initial child Gaussians and `PlanarAtlas`**:
     - `Planar` ray coloring, best-view voting and the `PlanarAtlas` warm start all skip `dynamic_mask`, so pedestrian clothing colors / shadows are never baked into the road;
     - `Linear/Volumetric` skip observation frames falling inside `dynamic_mask` (moving points seen only in pedestrian regions are discarded automatically);
     - Step-3 Free completion skips both `sky_mask` and `dynamic_mask`.
  3. **Stage-2 training (the key difference)**:
     - Both `sky_mask` and `dynamic_mask` block RGB/SSIM/Grad gradients and Tier-1/Tier-2 depth supervision;
     - **Only `sky_mask & ~dynamic_mask` gets an empty-space transmittance penalty** $\mathcal{L}_{\text{sky-empty}} = \lambda_{\text{sky}}\cdot\text{mean}_{\text{sky}}(1 - T_{\text{final}})$ (keeping the sky clean and transparent); **never apply `T_final -> 1` to `dynamic_mask`**, so the real static road and buildings behind pedestrians are filled in naturally from other unoccluded views!
  4. **Evaluation reporting**: report both **FG_PSNR(Static, Non-Sky)** (excluding sky and dynamic pedestrians) and **Full PSNR / SSIM / LPIPS**.

### 2.2 Ground and flat large surfaces (upgraded `PlanarAtlas` + anti-aliasing)
- **Trajectory-relative elevation test**: classify ground relative to the elevation of the nearest camera/keyframe (`mu.z < cam_z + 0.25 && mu.z > cam_z - 4.5` and $|n_z| > 0.85$), replacing the hard-coded `g_mu.z() < 0.8`.
- **Spatial extent limit (Piecewise Planar Super-Planes)**: BFS coplanar growing limits the maximum extent of a single large plane (e.g. `max_plane_span_m = 25 m`), so gentle campus slopes are automatically split into several low-RMS textured pieces.
- **Phase 1/2 advanced work**: introduce multi-level mipmaps for `PlanarAtlas`, and Mip-Splatting (3D smoothing + 2D mip kernel) in the 3DGS rasterizer.

### 2.3 Dynamic objects and vegetation (Phase 1/2)
- Introduce lightweight offline dynamic object masks (pedestrians/vehicles), or robust IRLS down-weighting based on cross-view residuals in mid-training (SpotLessSplats idea), to suppress dynamic ghosting;
- Add maximum physical scale pruning and abnormal aspect-ratio pruning for `VOLUMETRIC` and `FREE` Gaussians, to stop tree crowns and blind spots from bloating into huge semi-transparent fog blobs.

---

## 3. Techniques for making 3DGS depth fit the mapping depth measurements closely

### 3.1 Phase 0 (implement immediately)
1. **Dual-Tier Depth Supervision (decoupled)**:
   - **Tier-1 (5 cm LiDAR map ground truth `lidar_depth_ = map_depth ∪ planar_depth`)**: excluding sky and depth-discontinuity edges, use a **Log-Depth + mild Huber composite loss**:
     $$\mathcal{L}_{\text{lidar}} = 0.6 \cdot |\log(\hat{D} + \epsilon) - \log(D_{\text{lidar}} + \epsilon)| + 0.4 \cdot \text{Huber}_{0.25}(\hat{D} - D_{\text{lidar}})$$
     The weight `lambda_lidar_depth` (default `0.08`) decays only gently to `0.6×` late in training, preventing the late depth rebound;
   - **Tier-2 (PromptDA dense prior, only in non-LiDAR, non-sky regions)**: keep a weakly weighted Log-Depth + depth-gradient consistency supervision that neither overrides real LiDAR measurements nor contaminates the sky.
2. **Fix the back-propagation of the CUDA normalized expected depth**:
   - Save `pixel_final_T` in `ImageState`, and back-propagate strictly by the quotient rule in `PerGaussianRenderCUDA`:
     $$\frac{\partial L}{\partial D_{\text{raw}}} = \frac{1}{1 - T_{\text{final}}}\frac{\partial L}{\partial D_{\text{norm}}}, \qquad \Delta\left(\frac{\partial L}{\partial T_{\text{final}}}\cdot T_{\text{final}}\right) = \frac{D_{\text{norm}}\cdot T_{\text{final}}}{1 - T_{\text{final}}}\frac{\partial L}{\partial D_{\text{norm}}}$$
     and restore `Shared_pixels_depth` to the unnormalized $D_{\text{raw}} = D_{\text{norm}}(1 - T_{\text{final}})$.
3. **Scale and aspect-ratio floater pruning**: in `densifyAndPruneNDT`, remove oversized Gaussians (e.g. Free `> 0.8 m`, Anchored `> 0.5 m`) and extremely elongated needle-like floaters.

### 3.2 Phase 1–2 (advanced plan)
- **Phase 1**: Bilateral Grid local tone/exposure compensation (replacing the global 3×4 affine), robust transient masks for dynamic objects, multi-level mipmaps for `PlanarAtlas`.
- **Phase 2**: RaDe-GS / PGSR exact ray-Gaussian-plane depth + **Median Depth ($T=0.5$)** + **Depth Distortion Loss** + **LiDAR Free-Space carving penalty** + Mip-Splatting / AbsGS densification.

---

## 4. Phased verification metrics

| Phase | Core deliverables | Acceptance targets (`S3E-Campus` / `VBR-Campus`) |
| :--- | :--- | :--- |
| **Phase 0** | Sky mask and bounded Voronoi fix, Dual-Tier LiDAR depth supervision, CUDA normalized-depth backward fix, floater scale pruning, `PlanarAtlas` slope handling | 1. Relative finite-difference error of depth gradients `< 1e-3`;<br>2. No floating Gaussians in the sky, no sky sphere in the PLY;<br>3. Large drop in depth MAE `vs 5cm LiDAR` (target `< 0.5–0.8 m`), clearly higher Non-Sky PSNR with fewer Gaussians. |
| **Phase 1** | Bilateral Grid local exposure, robust dynamic-object masks, PlanarAtlas mipmaps | Clearly lower error in backlit/shadowed and dynamic-pedestrian regions; Novel PSNR up by another `+1.0 ~ +2.0 dB`. |
| **Phase 2** | RaDe-GS ray-intersection depth + Median Depth + Distortion Loss + Free-Space carving + Mip-Splatting / AbsGS | Depth MAE `vs 5cm LiDAR` down to `0.10–0.25 m`; no needle-like aliasing on grazing-angle ground. |
