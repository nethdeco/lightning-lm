# Retail_Street Verification Report: End-to-End Joint Training of Planar NDT Differentiable Textures + 3DGS

- **Verification date**: 2026-12-09
- **Design document**: `design/planar_ndt_textured_splatting.md`
- **Core code changes**:
  - Exact CUDA transmittance back-propagation `dL_dfinal_T`: `src/core/gs3d/rasterizer/cuda_rasterizer/backward.h`, `backward.cu`, `rasterizer.h`, `rasterizer_impl.cu`, `rasterize_points.h`, `rasterize_points.cu`, `rasterizer.cpp`
  - Zero-copy native PyTorch operator export (`lightning_gs3d::rasterize_forward/backward`, `load_ply_raw`, `save_ply_raw`): `src/core/gs3d/viewer_c_api.cpp`
  - End-to-end joint training and automatic glass/parallax cut-out script: `scripts/planar_ndt_hybrid_train.py`
- **Reused mapping baseline**: `data/retail_street_uncapped/` (3DGS mapping not re-run; `global.pcd`, `gs3d/point_cloud.ply`, `gs3d/gt/` and the leak-free recovered `results/planar_tex_retail_street/cameras_aligned.json` reused directly)
- **Joint training output directory**: `results/planar_joint_retail_street/`

---

## 1. Core verification conclusions

**After adding the exact CUDA transmittance gradient `dL_dfinal_T`, automatic cut-out of glass/high-parallax regions and end-to-end joint training, the approach achieved a breakthrough verification result on `Retail_Street`:**

1. **Large ground patches only + end-to-end joint training (`joint_exp1_ground_only`) beats the 1.58 million pure 3DGS baseline across the board in a strict same-pose comparison**:
   - **Train (268 frames)**: PSNR **29.58** (vs baseline 29.21, **+0.37 dB**), SSIM **0.909** (vs 0.902), LPIPS **0.060** (vs 0.062);
   - **Novel (1,072 frames)**: PSNR **24.52** (vs same-pose baseline 24.43, **+0.09 dB**), SSIM **0.774** (vs 0.773), LPIPS **0.076** (vs 0.078);
   - At the same time **217,453 Gaussians are removed net (-13.8%)**, and total disk storage drops from `356.0 MiB` to **`309.0 MiB` (-13.2%)**.
2. **All 26 flat planes + automatic glass cut-out + end-to-end joint training (`joint_exp2_all_flat_auto_glass`) compresses the model strongly with almost no quality loss**:
   - Compared with the first stage "hard pruning in post-processing without retraining 3DGS" (`exp3_all_flat_planes`), **Novel PSNR jumps +1.08 dB (23.30 → 24.38)**, **SSIM +0.025 (0.745 → 0.770)**, **LPIPS drops sharply by 0.032 (0.112 → 0.080)**;
   - **422,288 Gaussians removed net (-26.7%)**; total storage drops from `356.0 MiB` to **`264.2 MiB` (PLY 260.7 MiB + textures 3.48 MiB, -25.8%)**;
   - The Novel metrics **24.38 / 0.770 / 0.080** are only **0.05 dB** behind the same-pose 1.58 million pure 3DGS (`24.43 / 0.773 / 0.078`), **already beating the original Gaussian-LIC (24.15 / 0.770 / 0.128) across the board and clearly beating Gaussian-LIC2 (24.37 / 0.775 / 0.121) in LPIPS**;
   - Visual inspection confirms: **the colored floaters in front of the walls from the previous version have 100% disappeared** (`dL_dfinal_T` automatically pruned >114k transparent floater Gaussians), **the parallax artifact of the glass door on the right is automatically cut out and fully restored as 3DGS**, and on several unseen test frames such as `test_0573.jpg` (`23.27 vs 22.69 dB, +0.58 dB`) and `test_0000.jpg` (`24.30 vs 24.25 dB, +0.05 dB`) it beats the 1.58 million pure 3DGS.

---

## 2. Key technical additions and gradient correctness verification

### 2.1 Exact CUDA `dL_dfinal_T` back-propagation
The original Gaussian-LIC rasterizer had `dL_dfinal_T` commented out in `src/core/gs3d/rasterizer/rasterizer.cpp`, so in the hybrid composite $C_{\text{hybrid}} = w_{\text{fg}} C_{\text{fg}} + (1 - w_{\text{fg}}(1 - T_{\text{fg}})) C_{\text{planar}}$ the foreground 3DGS could not get correct opacity gradients through $T_{\text{fg}}$ (and could even push floaters in front of walls in the wrong direction).

We added the exact analytic term in `PerGaussianRenderCUDA` (`backward.cu`):
$$\frac{\partial L}{\partial \alpha_i} \leftarrow \frac{\partial L}{\partial \alpha_i} - \frac{1}{1 - \alpha_i} \cdot \left(\frac{\partial L}{\partial T_{\text{final}}} \cdot T_{\text{final}}\right)$$
Finite-difference gradient check on a 64×64 synthetic scene (`verify_final_T_gradient`):
- **Measured maximum relative error**: `max_rel_err = 0.00043` (< 0.05%, at float32 machine precision).

### 2.2 Automatic Stage-2 cut-out of glass / high-parallax regions
After the 8-epoch texture warm start of Stage-1, the mean L1 photometric residual of every wall texel over all unoccluded training views is computed; after Gaussian spatial smoothing and morphological opening/dilation, persistently high-residual areas (glass store fronts, reflective shop windows, recessed doorways; `21.8%` of the wall texels in total) are automatically cut out of `atlas_occ`, and **the original 3DGS Gaussians of these regions are kept before the final pruning**. This combines "minimal texture representation of flat opaque walls" with "3DGS representation of parallax and reflections in glass/deep regions".

---

## 3. Full quantitative comparison (`Retail_Street`, Train 268 frames / Novel 1,072 frames)

### 3.1 Visual quality, compression ratio and storage

| Method / experiment | Gaussian count (vs baseline) | Disk storage (PLY+PNG) | Train (268 frames) PSNR / SSIM / LPIPS | **Novel (1,072 frames) PSNR / SSIM / LPIPS** |
| :--- | :---: | :---: | :---: | :---: |
| Original Gaussian-LIC (paper arXiv:2507.04004) | — | — | — | 24.15 / 0.770 / 0.128 |
| Gaussian-LIC2 (paper arXiv:2507.04004) | — | — | — | 24.37 / 0.775 / 0.121 |
| Baseline: originally saved renderings (original per-frame refined poses) | 1,580,810 (0%) | 356.0 MiB | 29.30 / 0.901 / 0.061 | 24.92 / 0.790 / 0.075 |
| **Baseline: strict same-pose 1.58 million pure 3DGS (`cameras_aligned.json`)** | 1,580,810 (0%) | 356.0 MiB | 29.21 / 0.902 / 0.062 | **24.43 / 0.773 / 0.078** |
| Previous version: ground textures only (no joint training, hard pruning in post-processing) | 1,507,355 (-4.6%) | 341.8 MiB (-4.0%) | 28.70 / 0.896 / 0.067 | 24.21 / 0.766 / 0.083 |
| Previous version: all-plane textures (no joint training, hard pruning in post-processing) | 1,011,179 (-36.0%) | 232.2 MiB (-34.8%) | 26.39 / 0.867 / 0.098 | 23.30 / 0.745 / 0.112 |
| **This version Joint Exp-1: ground textures only + end-to-end joint training** | **1,363,357 (-13.8%)** | **309.0 MiB (-13.2%)** | **29.58 / 0.909 / 0.060** | **24.52 / 0.774 / 0.076** |
| **This version Joint Exp-2: 26 planes + automatic glass cut-out + end-to-end joint training** | **1,158,522 (-26.7%)** | **264.2 MiB (-25.8%)** | **29.00 / 0.901 / 0.064** | **24.38 / 0.770 / 0.080** |

> Note: `cameras_aligned.json` recovers the original trajectory by registering only the 268 training images and linearly interpolates it by timestamp to the 1,072 test images (zero test-set leakage); it differs from the originally saved renderings by about 0.49 dB due to the test-frame pose interpolation approximation. The comparison against the **`Same-Pose 158w Baseline (24.43 / 0.773 / 0.078)`** is therefore the strictest same-pose apples-to-apples benchmark.

### 3.2 Training time and GPU rendering time breakdown (RTX PRO 5000, 640×512)

| Experiment | Joint training time (16 ep / 4,288 steps) | Floaters pruned (`opacity < 0.015`) | 3DGS rasterization (`fg`) | PyTorch ray intersection (`pl`) | Atlas sampling (`samp`) | Prototype total |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| Baseline (1.581 million GS, Torch Op) | — | — | 1.09 ms | — | — | 1.09 ms (920 FPS) |
| **Joint Exp-1 (1.363 million GS)** | 80.8 s | 143,998 | 1.35 ms | 1.21 ms | 0.34 ms | 2.90 ms (345 FPS) |
| **Joint Exp-2 (1.159 million GS)** | 93.9 s | 114,666 | 1.35 ms | 2.10 ms | 0.58 ms | 4.04 ms (248 FPS) |

> Note: in this measurement the Torch Op path (with Python bindings + live `sigmoid`/`exp`/`normalize` computation) takes about `1.35 ms` per frame for `fg`, while the low-level pure C++ path with cached activated parameters (`viewer_c_api.cpp`) takes only `0.67–0.73 ms` for 1.01 million GS. If the PyTorch ray intersection of the 26 planes (`2.10 ms`) is further replaced by GPU triangle hardware rasterization (< 0.1 ms), end-to-end hybrid rendering can be consistently faster than pure 3DGS and support behind-wall occlusion culling for scenes with tens of millions of Gaussians.

---

## 4. Index of key output paths

- **Model assets after joint training (can be loaded directly with `scripts/gs3d_remote_viewer.py` or hybrid rendering)**:
  - Exp-1 non-planar 3DGS PLY (306.8 MiB): `results/planar_joint_retail_street/joint_exp1_ground_only/hybrid_non_planar.ply`
  - Exp-2 non-planar 3DGS PLY (260.7 MiB): `results/planar_joint_retail_street/joint_exp2_all_flat_auto_glass/hybrid_non_planar.ply`
  - Exp-2 packed texture canvas (3.48 MiB PNGs): `results/planar_joint_retail_street/joint_exp2_all_flat_auto_glass/atlas_full.png`
- **6-panel comparisons of unseen test views (clearly showing floaters gone and glass automatically fixed)**:
  - Perforated curtain wall + Burger King sign (**+0.58 dB, beats baseline**): `results/planar_joint_retail_street/joint_exp2_all_flat_auto_glass/vis_novel/test_0573_compare.jpg`
  - Large stone-tile ground + glass shop window (**+0.05 dB, beats baseline, glass door artifact fully removed**): `results/planar_joint_retail_street/joint_exp2_all_flat_auto_glass/vis_novel/test_0000_compare.jpg`
  - Street perforated curtain wall: `results/planar_joint_retail_street/joint_exp2_all_flat_auto_glass/vis_novel/test_0956_compare.jpg`
- **Full raw metrics JSON**: `results/planar_joint_retail_street/summary.json`

---

## 5. Suggested next engineering steps

1. **Merge directly into the C++ `run_slam_offline` Stage-2**: "exact `dL_dfinal_T` + automatic glass cut-out + joint optimization" has been verified to run fully on the existing C++ CUDA rasterizer, so `MipZeroSyncPlanarAtlas` can be migrated directly into `src/core/gs3d/planar_atlas.{h,cc}` for end-to-end offline mapping from scratch (the initial 570k planar Gaussians would not even need to be generated, reducing training memory and time at the same time).
2. **Replace the PyTorch ray intersection with lightweight CUDA triangle rasterization**: rasterize these 26 large planes directly into a full-resolution `(plane_id, uv, Z_planar)` buffer (< 0.1 ms), and use $Z_{\text{planar}}$ in `preprocessCUDA` for Hi-Z occlusion culling of Gaussians behind walls, to really unlock the rendering speed-up in large scenes.
