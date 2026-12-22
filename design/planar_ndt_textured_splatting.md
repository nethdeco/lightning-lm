# Design Document: Planar NDT Differentiable Texturing with Hybrid 3DGS Rendering

- **Date**: 2026-12-09
- **Goal**: on the existing `Retail_Street` mapping results (`data/retail_street_uncapped/`), verify the feasibility, image quality, primitive compression ratio and rendering speed-up of "**coplanar Planar NDT merging + differentiable 2D texture maps (+ low-order SH) + hybrid rendering with non-planar 3DGS**".

---

## 1. Motivation and problem definition

Although the current offline NDT-Anchored 3DGS approach outperforms the original Gaussian-LIC on `Retail_Street` (Novel PSNR 24.85 vs 24.15), it exposes two clear bottlenecks:
1. **One color per Gaussian causes an explosion of high-frequency planar primitives**: large planar areas such as road surfaces, brick sidewalks and flat building walls are forced to split into hundreds of thousands of small Gaussians to represent texture, bringing the total Gaussian count of `Retail_Street` to **1.58 million** (PLY size **356 MiB**).
2. **No front-end occlusion culling in large scenes**: all Gaussians inside the frustum (including Gaussians occluded behind walls) take part in preprocessing and the global radix sort, so rendering and optimization slow down significantly as the scene grows.

Using the `global.pcd` and the `0.5m` NDT anchor voxel map produced by LiDAR SLAM, we can directly obtain accurate plane parameters $(\boldsymbol{\mu}_k, \mathbf{t}_1, \mathbf{t}_2, \mathbf{n}_k)$, upgrade flat large surfaces into **differentiable textured patches (Textured Super-Planes)**, and leave only non-planar / fine geometry to 3DGS.

---

## 2. Core technical approach

### 2.1 0.5m NDT classification and coplanar region merging (Super-Plane Merging)
1. **Voxel construction and EVD classification**: reuse the 0.5m voxel grid and covariance eigenvalue decomposition of `src/core/gs3d/ndt_anchor.cc` to select highly flat `PLANAR` voxels ($\lambda_1 \ge \lambda_2 \ge \lambda_3$, normal thickness $\sigma_3 = \sqrt{\lambda_3} < \sigma_{\text{max}}$).
2. **BFS coplanar merging**: run region growing over the 26-neighborhood of the 3D voxel grid, merging adjacent planar voxels that satisfy:
   - normal angle $\arccos(|\mathbf{n}_i \cdot \mathbf{n}_j|) < \theta_{\text{merge}}$;
   - normal distance from a centroid to the other plane $< d_{\text{merge}}$.
3. **Global plane refit and strict flatness filtering**: for each merged large plane, redo PCA with all member points to obtain the global center $\boldsymbol{\mu}_P$, an orthonormal tangent basis $(\mathbf{t}_1, \mathbf{t}_2)$ and the normal $\mathbf{n}_P$; keep only large planes whose point normal residual $\text{RMS} < \tau_{\text{flat}}$ and whose area is large enough (e.g. main road surface, sidewalks, flat building facades), to avoid forcibly flattening uneven facades and producing parallax ghosting.
4. **Tangent-plane UV space and valid occupancy mask**:
   - Project the in-plane points to $(u, v) = ((\mathbf{p}-\boldsymbol{\mu}_P)\cdot\mathbf{t}_1, (\mathbf{p}-\boldsymbol{\mu}_P)\cdot\mathbf{t}_2)$ and build a texture grid $(H_P, W_P)$ at a fixed physical resolution $r$ (e.g. `1.5 cm/texel` or `1.0 cm/texel`).
   - From the projection of the member points onto the UV grid plus a morphological closing, generate a boolean valid mask `occ_mask[H_P, W_P]`, so rays only hit surfaces that really exist and do not spill into empty areas.

### 2.2 Analytic ray-plane intersection on the GPU and differentiable texture sampling
For a pixel ray $(\mathbf{o}, \mathbf{d})$ (in world coordinates, camera center $\mathbf{o} = \mathbf{t}_{wc}$, ray direction $\mathbf{d} = \mathbf{R}_{wc} \mathbf{K}^{-1} [x, y, 1]^\top$):
1. **Analytic intersection**:
   $$t_P = \frac{(\boldsymbol{\mu}_P - \mathbf{o}) \cdot \mathbf{n}_P}{\mathbf{d} \cdot \mathbf{n}_P}, \quad \mathbf{p} = \mathbf{o} + t_P \mathbf{d}$$
   Keep only hits with $t_P \in (d_{\min}, d_{\max})$ and $(u, v)$ inside `occ_mask`; across multiple large planes take the minimum depth $Z_{\text{planar}} = \min_P t_P$ (hard Z-buffer occlusion).
2. **Differentiable bilinear sampling + low-order view-dependent residual**:
   - Each large plane keeps learnable parameters: an albedo texture $A_P \in \mathbb{R}^{3 \times H_P \times W_P}$, and patch-level (or coarse-grid-level) low-order spherical harmonics coefficients $\text{SH}_P$ to absorb ground reflections / view-dependent lighting changes.
   - The forward pass samples the base color with `torch.nn.functional.grid_sample(..., mode='bilinear')` and adds the direction-dependent low-order SH residual:
     $$\hat{\mathbf{C}}_{\text{planar}}(x, y) = \text{clamp}\big(\text{Bilinear}(A_P, u, v) + \Delta \mathbf{C}_{\text{SH}}(P, u, v, \mathbf{d}),\, 0,\, 1\big)$$
   - Joint fine-tuning of camera extrinsics / time offset is supported (consistent with `gaussian.cpp`, zero test-GT leakage).

### 2.3 Hybrid rendering (planar texture + pruned non-planar 3DGS)
To make a strictly controlled end-to-end comparison on top of the existing 1.58 million 3DGS of `Retail_Street`, the following hybrid compositing pipeline is used:
1. **Planar Gaussian pruning**: remove from `data/retail_street_uncapped/gs3d/point_cloud.ply` all Gaussians that fall inside the valid mask of a textured large plane with normal distance $|(\mathbf{x} - \boldsymbol{\mu}_P)\cdot\mathbf{n}_P| < \delta_{\text{cull}}$ (e.g. `6 cm`), keeping only non-planar foreground / structure Gaussians (trees, lamp posts, vehicles, 3D shop fronts, distant sky background).
2. **Depth-aware occlusion and alpha compositing**:
   - Render the pruned non-planar 3DGS with the existing CUDA rasterizer as the foreground layer $(\mathbf{C}_{\text{fg}}, T_{\text{fg}}, Z_{\text{fg}})$ (with an early culling test for Gaussians completely behind an occluding plane).
   - For pixels that hit a plane, if $Z_{\text{fg}} < Z_{\text{planar}} + \epsilon$, composite the foreground 3DGS over the differentiable texture:
     $$\mathbf{C}_{\text{hybrid}} = \mathbf{C}_{\text{fg}} + T_{\text{fg}} \cdot \mathbf{C}_{\text{planar}}$$
   - For pixels that hit no large plane, keep the non-planar 3DGS rendering directly.
3. **Occlusion filtering while training the textures**: when training the differentiable textures, exclude pixels clearly occluded by foreground 3DGS ($T_{\text{fg}} < 0.7$ and $Z_{\text{fg}} < Z_{\text{planar}} - 0.15\text{m}$), or compute the L1 + SSIM + texture TV regularization loss directly on the full composite $\mathbf{C}_{\text{hybrid}}$ with gradients updating only the plane textures (and low-order SH), so that shadows of pedestrians, cars and tree trunks are not baked into the ground texture!

---

## 3. Experiment matrix (`Retail_Street`)

Reuse the `global.pcd`, `gs3d/point_cloud.ply`, `gs3d/gt/` (268 Train / 1072 Novel) and the baseline renderings `gs3d/render/` from `data/retail_street_uncapped/`, with only one lightweight camera pose export (no re-run of the 3DGS mapping), and verify in order:

1. **Exp-1: differentiable texture for the large ground patches only** (directly tests "decompose the ground into large patches and estimate a texture"):
   - Compare **pure 3DGS vs ground texture** PSNR/SSIM sharpness on ground-region pixels;
   - Count the removed ground Gaussians and the change in rendering time.
2. **Exp-2: differentiable textures for all flat large patches (ground + flat building walls) + hybrid rendering with non-planar 3DGS**:
   - Compare full-image (268 Train / 1072 Novel) **PSNR / SSIM / LPIPS**;
   - Compare **total Gaussian count, storage (PLY + textures) and per-frame rendering time (ms / FPS)**.
3. **Visual comparison**: export the learned high-resolution top-down ground texture (UV atlas), and `GT / pure 3DGS / differentiable texture / hybrid rendering / error heatmap` mosaics to `results/planar_tex_retail_street/`.
