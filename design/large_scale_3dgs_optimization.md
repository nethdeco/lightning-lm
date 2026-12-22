# Design Document: Upgrading the Offline 3DGS Optimization Pipeline for Large Scenes

- **Date**: 2026-12-08
- **Code involved**: `src/core/gs3d/gs_params.h`, `src/core/gs3d/gaussian.h`, `src/core/gs3d/gaussian.cpp`, `src/core/gs3d/gs_mapping.cc`
- **Configs involved**: `config/default_s3e_campus_gs.yaml`, `config/default_vbr_gs.yaml`, `config/default_uosm_campus_gs.yaml`, `config/default_fastlivo2_gs.yaml`, `config/default_fastlivo2_hku_gs.yaml`

---

## 1. Background: 5 bottlenecks of the original pipeline in large scenes

As scenes grow from a few hundred frames (e.g. FAST-LIVO2 with 230~270 training frames) to campus/city-scale scenes (e.g. S3E-Campus, VBR, with 1,000~3,000+ training frames and spatial extents of hundreds of meters), the original `optimizeOfflineNDT` exposes the following structural bottlenecks:

1. **A fixed `offline_total_iters` dilutes the number of optimization passes per image**: when the number of images $M$ grows to 1,500+, a fixed 15k~30k iterations means each image is visited only 10~20 times on average, far below the 55~65 times of small scenes, causing local Gaussians to underfit.
2. **The ADC densification period and warmups are cut off by hard thresholds tuned for small scenes**: the original `kDensifyInterval = clamp(n_cams * 2, 500, 1000)` is clamped to 1,000 when $M > 500$, so **densification is triggered and `grad_accum` is cleared before even one full pass over all views is complete**; the fixed warmups for extrinsics/poses/exposure (300 / 1000 iter) are likewise released too early, before one pass is finished.
3. **Pure sampling with replacement, without spatial density balancing along the trajectory or online hard-example mining**: the original `std::discrete_distribution` sampling with replacement easily misses views; it is weighted only by image gradients and ignores the spatial imbalance of SLAM trajectories ("extremely dense frames while standing still, extremely sparse frames on fast segments"), and does not use the live rendering error during training to focus on high-error views.
4. **Single-view `batch_size = 1` causes high-frequency optimizer overhead and single-view overfitting**: every rendered frame triggers one `SparseGaussianAdam` step over millions of Gaussians plus per-frame pose/exposure updates. In large scenes this adds kernel launch overhead, and the high variance of single-view gradients widens the Train/Novel overfitting gap.
5. **The GPU pre-cache limit is conservative and there is no convergence-curve monitoring**: the 2 GiB hard limit falls back to PCIe copies too early on 48/72 GB GPUs; the log only prints the instantaneous single-frame loss, so it is impossible to tell when Train/Val converge or diverge.

---

## 2. Upgrade design

### 2.1 Adaptive per-image pass budget and whole-scene aligned scheduling
- **Total view-rendering budget**:
  $$\text{target\_views} = \min\!\Big(\text{offline\_max\_total\_iters},\; \max\!\big(\text{offline\_total\_iters},\; \lceil M \cdot \text{offline\_min\_passes\_per\_view}\rceil\big)\Big)$$
  Small scenes (e.g. 234~279 training frames, minimum 55 passes/view) automatically keep the original 15,000 view renderings without slowing down; large scenes (e.g. 1,500 training frames) automatically extend to 82,500 view renderings, ensuring every region converges fully.
- **Progress and thresholds are all driven by the "number of views seen" `views_seen`**:
  - Densification interval: `kDensifyIntervalViews = clamp(2M, 500, target_views / 10)`, ensuring at least ~2 full passes over all views before each ADC;
  - Extrinsic / per-frame pose / exposure warmups scale adaptively with `1.5M`, `4M`, `4M` respectively (with lower/upper bounds);
  - GPU pre-cache limit relaxed to `min(8 GiB, free_vram / 4)`: on large-memory GPUs 1,500+ training frames can stay resident, while low-memory GPUs still fall back safely to asynchronous pinned-CPU transfers.

### 2.2 Spatial blocks + trajectory density × texture × online hard-example mixed sampling
1. **Trajectory spatial density weight `w_spatial`**: define a 6-DoF local pose distance from the camera world centers and viewing directions, $d_{ij} = \|p_i - p_j\| + 1.5(1 - f_i \cdot f_j)$; take the mean distance to the $k=4$ nearest neighbors of each view and normalize it relative to the median into `[0.5, 2.0]`. This automatically suppresses redundant frames from standing still and raises the weight of sparse, fast-moving segments.
2. **XY spatial blocks (`offline_spatial_block_size`)**: partition the training cameras on an XY grid into spatial blocks of 35~40 m side length, and merge edge fragment blocks with fewer than `max(8, 2B)` frames into their nearest neighbor block.
3. **75% without-replacement full-coverage backbone + 25% online hard-example importance sampling**:
   - **Backbone (without-replacement epoch queue)**: every 4th epoch (including epoch 0) is a global random shuffle, ensuring cross-block and global calibration consistency; the other epochs generate the queue as "random across blocks + random within a block", so the views in one batch naturally have overlapping 3D frusta.
   - **Online hard-example boosting (`offline_hard_view_ratio = 0.25`)**: an EMA of the photometric loss (`0.7 / 0.3`) is maintained per frame in real time; at the end of each epoch the hard-example distribution is refreshed as $w_{\text{prior},i} \cdot (\text{ema}_i / \text{med})^{0.75}$. Once a hard-example anchor is drawn, the remaining views of the same batch are sampled from its spatial block, combining hard-example focus with multi-view geometric coherence.

### 2.3 Multi-view gradient-accumulation batch optimization (`offline_batch_size`)
- Each optimization `step` renders `B = offline_batch_size` views:
  - Each frame back-propagates `loss / B` to accumulate gradients, and the `visible` masks are merged with a bitwise OR, `batch_visible |= visible`; one batch performs only one `SparseGaussianAdam::step()`, one global extrinsic update, and one row-sparse pose/exposure update;
  - **Learning-rate scaling**: the Gaussian and camera/exposure Adam learning rates are scaled by $\sqrt{B}$ (and the base learning rate of `sparse_optimizer_` is restored at the end of optimization);
  - **ADC threshold invariance**: the 2D norm of `screenspace_pts.grad()` is multiplied back by `B` before being accumulated into `grad_accum`, so the densification gradient threshold `kGradThresh = 0.00017` is strictly equivalent for any `B`;
  - **Amortized planar regularization**: the planar flatness and normal regularization is computed only once per batch at `b == 0` (weight multiplied by `B` to cancel the `1/B`), reducing repeated computation.

### 2.4 Built-in training curve and read-only Val-PSNR monitoring (`training_curve.csv`)
- Smoothed EMA metrics are maintained (`ema_loss`, `ema_l1`, `ema_ssim`, `ema_depth`, $\alpha=0.02$);
- Every `eval_step_interval` (by default automatically ~10 checkpoints), under `torch::NoGradGuard`, `SubPSNR` is computed on 24 uniformly sampled training views and 24 test views (strictly using linear timestamp interpolation, zero test-GT leakage); the result is logged and written to `<save_path>/training_curve.csv`.

---

## 3. New configuration options

| Parameter | Default | Description |
| :--- | :---: | :--- |
| `offline_min_passes_per_view` | `55.0` | Adaptive minimum number of visits per image for large scenes; `<= 0` falls back to the fixed `offline_total_iters` |
| `offline_max_total_iters` | `150000` | Upper limit of the adaptive total number of view renderings; `<= 0` means no limit |
| `offline_batch_size` | `2` (`4` for large scenes) | Number of views accumulated per optimization step; `1` is the original single-image behavior |
| `offline_spatial_block_size` | `35.0` (`40.0` for large scenes) | Spatial block side length (m); `<= 0` disables blocks |
| `offline_hard_view_ratio` | `0.25` | Ratio of online hard-example weighted sampling (recommended `0.15~0.35`) |
| `offline_eval_interval` | `0` | `0` automatically uses ~10 points; `> 0` interval in number of view renderings; `< 0` disables |
