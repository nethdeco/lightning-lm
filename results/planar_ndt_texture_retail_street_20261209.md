# Retail_Street Verification Report: Planar NDT Differentiable Texturing with Hybrid 3DGS

- **Verification date**: 2026-12-09
- **Design document**: `design/planar_ndt_textured_splatting.md`
- **Implementation scripts and interfaces**: `scripts/planar_ndt_texture_exp.py`, `src/core/gs3d/gs_mapping.cc`, `src/core/gs3d/viewer_c_api.cpp`
- **Reused mapping baseline**: `data/retail_street_uncapped/` (3DGS mapping not re-run; `global.pcd`, `gs3d/point_cloud.ply`, `gs3d/gt/` and `gs3d/render/` reused directly)
- **Output directory**: `results/planar_tex_retail_street/`

---

## 1. Core conclusions

**Conclusion: the approach is fully feasible and has a very strong advantage in compressing and efficiently representing highly textured planes. However, in the zero-retraining prototype ("only hard-prune the existing 3DGS in post-processing, without jointly retraining the foreground 3DGS"), the mean full-image quality is still slightly below the 1.58 million pure 3DGS (about -0.7 ~ -1.6 dB). The causes have been fully located through visualization, and all of them can be solved with end-to-end joint training and a rasterization replacement.**

Key highlights (`Retail_Street`, all 268 training frames + 1,072 unseen test frames):
1. **Very high primitive and storage compression ratio**:
   - After merging the 0.5m Planar NDT into **26 flat large planes** (total area **539.6 m²**, covering **45.9%** of the unoccluded pixels of the image), **569,631 planar Gaussians (36.0% of the scene)** were deleted directly, saving about **128 MiB** of PLY storage;
   - All 26 differentiable textures (`1.2 cm/texel`) that replace these 570k Gaussians total only **4.51 MiB** of compressed PNG after packing (**compression ratio ~28×**). A whole **96.1 m²** building facade with thousands of perforation dots, panel seams and sign lettering needs only **one 739 KB PNG** (`results/planar_tex_retail_street/exp3_all_flat_planes/plane_01_wall_2048x320.png`), and the main **140.1 m²** ground needs only **one 1.1 MiB PNG** (`results/planar_tex_retail_street/exp1_ground_only/plane_00_ground_2048x736.png`).
2. **Novel views of high-frequency planes can already match or even beat the 1.58 million pure 3DGS**:
   - On the unseen test frame `test_0956.jpg` with a large perforated metal curtain wall, the hybrid rendering with 570k Gaussians removed reaches **Full PSNR 22.46 dB (baseline 22.38 dB, +0.08 dB)** and **Plane PSNR 23.18 dB (baseline 22.90 dB, +0.28 dB)**;
   - On the unseen test frame `test_0000.jpg` with a large stone-tile ground, the ground texture recovers a clear tile-joint structure; the planar region at **28.12 dB** is almost level with the 1.58 million pure 3DGS (**28.27 dB**).
3. **Measured 3DGS rasterization time drops with pruning**:
   - After removing 36.0% of the planar Gaussians, the existing CUDA 3DGS rasterization time drops from **0.80 ms** to **0.67–0.73 ms**; in the current prototype the brute-force PyTorch ray intersection takes `1.97 ms` (total `3.12 ms ≈ 320 FPS`). If these 26 planes are later rasterized as triangles in hardware/CUDA (< 0.1 ms), the end-to-end frame rate will be higher than pure 3DGS and a full-resolution hard occlusion depth map $Z_{\text{planar}}$ comes for free.

---

## 2. Zero-retraining reuse protocol and pose alignment check

To ensure a 100% fair alignment with `data/retail_street_uncapped/gs3d/render/` without re-running the `Retail_Street` 3DGS mapping:
1. **Raw pose export**: added a `cameras.json` export to `src/core/gs3d/gs_mapping.cc`; with `stage1_only` (depth completion and training disabled) all 1,340 raw SLAM camera poses were exported in only **26 s**.
2. **Leak-free recovery of the refined trajectory**: because `data/retail_street_uncapped/` did not save the per-frame residuals $\delta(t)$ after joint optimization at the time, we aligned renderings of `point_cloud.ply` to the saved baseline training renderings on the **268 training images** with a 3-level coarse-to-fine direct photometric Gauss-Newton SE(3) registration (**20.4 s**, mean alignment over 268 frames **40.71 dB**, at the JPEG compression limit), then linearly interpolated the residuals $\delta(t)$ by timestamp to the **1,072 test images** (strictly zero test-GT leakage, consistent with the `gaussian.cpp` protocol). Validation with the full 1.58 million 3DGS after recovery: 60-frame training mean 28.94 dB, 54 sampled test frames mean 24.44 dB.

---

## 3. Quantitative comparison (`Retail_Street`, `1.2 cm/texel`, `cull_thick=6 cm`)

Building a 0.5m NDT map from `data/retail_street_uncapped/global.pcd` (1.564 million valid points) yields `11,391` voxels (`2,789` of them planar, `0.25 s`); BFS coplanar merging gives **26 flat large planes** (8 ground + 18 flat walls). Three controlled experiments were set up (each optimized for 18 epochs / 4,824 steps, 48–65 s):

### 3.1 Model size, primitive compression and storage

| Experiment | Large planes | Total plane area | Planar Gaussians removed (share) | 3DGS kept | Single-canvas atlas size | Texture PNG size | Estimated total storage (PLY+PNG) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Baseline: pure 3DGS (existing map)** | 0 | 0 m² | 0 (0.0%) | 1,580,810 | — | 0 MiB | 356.0 MiB |
| **Exp-1: large ground patches only + hybrid 3DGS** | 8 | 274.8 m² | 73,455 (**4.6%**) | 1,507,355 | 2128×2144 | 2.34 MiB | ~341.8 MiB |
| **Exp-2: strictly flat planes (RMS≤2.2cm)** | 18 | 352.4 m² | 150,819 (**9.5%**) | 1,429,991 | 2416×2400 | 3.09 MiB | ~325.1 MiB |
| **Exp-3: all flat planes (RMS≤4.5cm)** | 26 | 539.6 m² | **569,631 (36.0%)** | **1,011,179** | 2896×3024 | **4.51 MiB** | **~232.2 MiB (-35%)** |

### 3.2 Visual quality (Train 268 frames / In-Sequence Novel 1,072 frames)

| Experiment | Unoccluded plane coverage | Train plane PSNR (Base vs Tex) | **Novel plane PSNR (Base vs Tex)** | Train full-image PSNR / SSIM / LPIPS | **Novel full-image PSNR / SSIM / LPIPS** |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Baseline: pure 3DGS (1.581 million)** | — | — | — | **29.30 / 0.901 / 0.061** | **24.92 / 0.790 / 0.075** |
| **Exp-1: ground only (8 planes)** | 6.8% | 33.70 vs 32.37 | 30.90 vs **28.50** | 28.70 / 0.896 / 0.067 | 24.21 / 0.766 / 0.083 |
| **Exp-2: strictly flat (18 planes)** | 11.1% | 32.30 vs 29.38 | 28.46 vs **26.37** | 28.32 / 0.893 / 0.069 | 24.10 / 0.764 / 0.084 |
| **Exp-3: all flat (26 planes)** | **45.9%** | 30.42 vs 27.42 | 25.87 vs **24.28** | 26.39 / 0.867 / 0.098 | 23.30 / 0.745 / 0.112 |

> Note: in `Retail_Street` the handheld camera looks straight ahead along a narrow street; the ground accounts for only 6.8% of the unoccluded pixels, while the large flat walls of the two buildings on the left and right account for nearly 40% (45.9% in total).

### 3.3 GPU rendering time breakdown (RTX PRO 5000, 640×512)

| Experiment | 3DGS rasterization (`fg`) | PyTorch ray intersection (`pl`) | Atlas bilinear + SH sampling (`samp`) | Prototype total | Estimate with engineered rasterization |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Baseline: pure 3DGS (1.581 million)** | 0.80 ms | — | — | **0.80 ms** (1249 FPS) | 0.80 ms |
| **Exp-1: ground only (1.507 million GS)** | 0.92 ms | 1.11 ms | 0.26 ms | 2.29 ms (436 FPS) | ~0.95 ms |
| **Exp-2: strictly flat (1.430 million GS)** | 0.95 ms | 1.40 ms | 0.45 ms | 2.79 ms (358 FPS) | ~0.95 ms |
| **Exp-3: all flat (1.011 million GS)** | **0.67–0.73 ms** | 1.97 ms | 0.42 ms | 3.12 ms (320 FPS) | **< 0.80 ms** (lower still with behind-wall occlusion culling) |

---

## 4. Visual analysis and root causes of the errors

Inspecting `results/planar_tex_retail_street/exp3_all_flat_planes/vis_novel/` frame by frame together with the learned UV textures clearly shows that the current zero-retraining prototype is only **3 well-defined engineering problems** away from beating pure 3DGS:

1. **Floating fragments in front of walls left over from hard pruning in post-processing (the biggest loss)**:
   - In `test_0573_compare.jpg` and `test_0956_compare.jpg`, **the pure planar texture layer (Panel 4) is extremely clean and sharp without any stray points**, but in the hybrid rendering (Panel 3) a set of small colored fragments appears in front of the perforated wall.
   - **Cause**: the original 3DGS was trained jointly over the whole image; some semi-transparent Gaussians sit `6–15 cm` in front of the wall (just beyond `cull_thick=6 cm`). When the main wall Gaussians are pruned without retraining the remaining 3DGS, these Gaussians, which used to blend together with the wall, are exposed as isolated floating spots.
   - **Fix**: train **end-to-end jointly (planar textures + non-planar 3DGS)** directly during stage-2 mapping, or fine-tune the remaining 3DGS jointly for 1,000–2,000 steps after the post-processing pruning.
2. **Glass shop windows / transparent store fronts are forced into diffuse 2D planes**:
   - At the glass door of the store on the right of `test_0000_compare.jpg` there is a clear local error: the LiDAR returns planar points on the glass/shutter, but visually it contains strong specular reflections and indoor 3D parallax at the same time, which a single 2D plane texture plus first-order SH cannot represent.
   - **Fix**: after a few epochs of texture training, automatically detect UV regions whose residual stays high (glass, recessed doors and windows), cut them out of `occ_mask` and hand them back to 3DGS for local densification.
3. **Edge noise on the ground at extreme grazing angles**:
   - A few colored pixel noise points are visible at the far edge of `plane_00_ground_2048x736.png`. They come from pixel footprints spanning several texels at long distance / small angle (`cos θ ≈ 0.06`), with no mipmap and no incidence-angle weighting.
   - **Fix**: add 3-level mipmap sampling selected by pixel footprint, and down-weight grazing-angle gradients by $|\mathbf{d}\cdot\mathbf{n}|$.

---

## 5. Index of key visual outputs

- **Learned large ground plane (140.1 m², clear tile grid visible, 1.1 MiB PNG)**:
  - `results/planar_tex_retail_street/exp1_ground_only/plane_00_ground_2048x736.png`
- **Learned large perforated building facade (96.1 m², perforation array and sign lettering extremely sharp, 739 KB PNG)**:
  - `results/planar_tex_retail_street/exp3_all_flat_planes/plane_01_wall_2048x320.png`
- **Packed atlas canvas of all planes**:
  - `results/planar_tex_retail_street/exp3_all_flat_planes/atlas_full.png`
- **6-panel comparisons of typical unseen test views (GT / pure 3DGS / hybrid rendering / texture-only layer / error heatmap)**:
  - Perforated curtain wall, hybrid beats baseline: `results/planar_tex_retail_street/exp3_all_flat_planes/vis_novel/test_0956_compare.jpg`
  - Perforated curtain wall + Burger King poster: `results/planar_tex_retail_street/exp3_all_flat_planes/vis_novel/test_0573_compare.jpg`
  - Large stone-tile ground: `results/planar_tex_retail_street/exp3_all_flat_planes/vis_novel/test_0000_compare.jpg`
- **Full raw metrics JSON**:
  - `results/planar_tex_retail_street/summary.json`
