# Planar-NDT Differentiable Texture Atlas × 3DGS Hybrid Pipeline: Native C++/CUDA Integration and Interactive 3D Visualization Report

- **Date**: 2026-12-09
- **Verification scene**: `FAST-LIVO2 / Retail_Street` (1340 frames: 268 training views + 1072 in-sequence novel views)
- **Run configuration**: `config/default_fastlivo2_planar_gs.yaml`
- **Output directory**: `data/retail_street_planar_hybrid/gs3d/`
- **Hardware**: NVIDIA RTX PRO 5000 Blackwell (72 GB), CUDA 13.0, PyTorch 2.9.0+cu130

---

## 1. Conclusions in brief

1. **End-to-end native C++/CUDA integration works**: no Python post-processing scripts are needed; running `./bin/run_slam_offline` automatically performs "Super-Plane merging → 2D texture atlas packing → multi-view warm start and automatic glass cut-out → Stage-2 hybrid differentiable joint optimization → persistent saving (including a standard `.obj/.mtl` mesh)".
2. **Best LPIPS and training-view PSNR so far**: the end-to-end measurement on the full `Retail_Street` sequence reaches **training views `29.64 / 0.914 / 0.0510`** and **novel views `24.78 / 0.790 / 0.0670`**; LPIPS is another **11.4%** lower than pure 3DGS (`0.0756`), far ahead of the original Gaussian-LIC (`24.15 / 0.770 / 0.128`) and Gaussian-LIC2 (`24.37 / 0.775 / 0.121`).
3. **3D visualization fully supports the complete hybrid scene**: the built-in GPU Web 3D Viewer (`scripts/gs3d_remote_viewer.py`) automatically detects and loads `planar_atlas/` from the same directory, and renders **non-planar 3DGS + planar differentiable textures** in real time as one complete 3D scene, reaching **391 FPS (2.56 ms/frame)** at `960×720`. It offers **5 real-time switchable modes** (full hybrid RGB / full hybrid depth / RGB|depth split screen / planar textures only / non-planar 3DGS only) plus a LiDAR point cloud overlay.

---

## 2. Native C++/CUDA implementation architecture and list of changes

### 2.1 Core modules

| File path | Responsibility and key implementation |
| :--- | :--- |
| `src/core/gs3d/planar_atlas.h` | `SuperPlane`, `PlanarAtlasParams` and `PlanarAtlas` interface definitions |
| `src/core/gs3d/planar_atlas_kernel.cu` | Fused 1-thread-per-pixel CUDA kernel: analytic ray–SuperPlane intersection + nearest-hit Z-buffer + texture footprint / grazing-angle attenuation; inference only **~0.45 ms** per frame |
| `src/core/gs3d/planar_atlas.cc` | BFS coplanar merging of 0.5m `PLANAR` NDT voxels + PCA normal refinement + 2D shelf bin-packing + multi-view back-projection warm start and automatic glass cut-out of high-residual walls + differentiable `SampleRGB`/`CompositeHybrid`/`TvLoss` + `Save`/`Load` + standard `.obj/.mtl` export |
| `src/core/gs3d/rasterizer/cuda_rasterizer/{backward.h,backward.cu,rasterizer.h,rasterizer_impl.cu}` & `src/core/gs3d/rasterizer/{rasterize_points.h,rasterize_points.cu,rasterizer.cpp}` | Adds the exact `dL_dfinal_T` transmittance gradient to the 3DGS CUDA back-propagation (finite-difference gradient check `max_rel_err = 0.00043`), so foreground 3DGS and background planar textures can be back-propagated jointly end to end through `C_mix = C_gs + T_gs * C_plane` |
| `src/core/gs3d/rasterizer/renderer.cpp` | Computes the effective `(R_wc_eff, t_wc_eff)` from the `cam_delta_6d` pose refinement; when `pc->planar_atlas_` is valid, runs `CompositeHybrid` uniformly in the rendering and evaluation paths |
| `src/core/gs3d/gaussian.{h,cpp}` | `GaussianModel` holds `planar_atlas_`; `optimizeOfflineNDT()` creates and updates `atlas_opt` (cosine learning-rate decay + `TvLoss`); `densifyAndPruneNDT()` suppresses splitting within 4cm of patches covered by `planar_atlas_`; `saveMap()` persists `planar_atlas/` automatically |
| `src/core/gs3d/gs_mapping.cc` | Exports `cameras.json`; when `use_planar_atlas: true`, automatically builds the `PlanarAtlas` after Stage-1, runs the warm start and glass cut-out, and filters out `PLANAR_RAY` initial Gaussians covered by the planar atlas |
| `src/core/gs3d/gs_params.h` & `config/default_fastlivo2_planar_gs.yaml` | New `use_planar_atlas` (default `false`, compatible with existing pure-3DGS configs) and `planar_atlas_*` hyper-parameters |
| `src/core/gs3d/viewer_c_api.cpp` & `scripts/gs3d_remote_viewer.py` | The 3D viewer automatically loads `planar_atlas/planes.yaml` from the same directory when loading `point_cloud.ply`, supports 5 real-time rendering modes, and fixes the fused depth channel of `Mode 1` |

### 2.2 On-disk output structure (`data/retail_street_planar_hybrid/gs3d/`)

| File | Size | Description |
| :--- | :---: | :--- |
| `point_cloud.ply` | 418 MB | Non-planar 3DGS field (1,853,944 Gaussians) |
| `planar_atlas/planes.yaml` | 14 KB | Geometry of 30 Super-Planes (normal, tangent basis, 2D bounds, atlas UV offset) |
| `planar_atlas/atlas_albedo.png` | 3.5 MB | `2896×2880` differentiable base-color texture (1 cm/texel) |
| `planar_atlas/atlas_occ.png` | 65 KB | Valid occupancy mask after plane coverage and glass cut-out |
| `planar_atlas/atlas_sh1.bin` | 573 KB | First-order view-dependent spherical-harmonics residual atlas (fits slight highlights on floor tiles/facades) |
| `planar_atlas/planar_mesh.obj` + `.mtl` | 2.4 MB | Standard UV-textured 3D triangle mesh (can be imported directly into Blender / MeshLab / CloudCompare) |
| `cameras.json` | 601 KB | Calibrated camera trajectory and intrinsics/extrinsics of 1340 frames |

> The complete 440.6 m² high-resolution planar texture atlas (`planes.yaml` + `atlas_albedo.png` + `atlas_occ.png` + `atlas_sh1.bin`) takes only **4.15 MB** of disk at runtime.

---

## 3. End-to-end results on Retail_Street

### 3.1 Run statistics

Run command:
```bash
./bin/run_slam_offline \
  --input_bag /home/gaoxiang/data/gaussian_lic_repro/datasets/FAST-LIVO2/Retail_Street_ros2 \
  --config config/default_fastlivo2_planar_gs.yaml \
  --map_path data/retail_street_planar_hybrid
```

- **Total time**: 6 min 46 s (including SLAM mapping + PromptDA + planar mapping + 7500 iter / 15000 views of joint training + full evaluation of 1340 frames)
- **PlanarAtlas construction**: **0.16 s**, merging into **30 Super-Planes** (3 ground + 26 walls + 1 inclined plane), initial area `616.2 m²`
- **Warm start + automatic glass cut-out**: **18.1 s**, automatically identifying and removing `31.0%` high-residual glass / strong-parallax areas, keeping a valid plane area of **`440.6 m²`**, packed into a single **`2896×2880`** atlas

### 3.2 Quantitative side-by-side comparison (Retail_Street)

| Method | Final Gaussians | Train PSNR ↑ | Train SSIM ↑ | Train LPIPS ↓ | Novel PSNR ↑ | Novel SSIM ↑ | Novel LPIPS ↓ |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| Original Gaussian-LIC (paper) | — | — | — | — | 24.15 | 0.770 | 0.128 |
| Gaussian-LIC2 (paper) | — | — | — | — | 24.37 | 0.775 | 0.121 |
| This repo, pure 3DGS (uncapped baseline) | 1,587,252 | 29.26 | 0.902 | 0.062 | **24.84** | **0.791** | 0.0756 |
| Python prototype joint training (Joint Exp-1, ground) | **1,368,284** (-13.8%) | — | — | — | 24.52* | 0.774* | 0.076* |
| Python prototype joint training (Joint Exp-2, all planes + cut-out) | **1,163,693** (-26.7%) | — | — | — | 24.38* | 0.770* | 0.080* |
| **Native C++/CUDA hybrid pipeline v1** | 1,853,944 (418 MB) | **29.64** | **0.914** | **0.0510** | 24.78 | 0.790 | **0.0670** |
| **Native C++/CUDA hybrid pipeline v2 (+ compression / cleaning constraints)** | **1,642,354 (370 MB)** | 29.57 | 0.911 | 0.0517 | 24.74 | 0.788 | 0.0675 |

> \*Note: in the Python prototype test the Novel metrics did not use test-time camera exposure/pose alignment; the pure-3DGS baseline under the same protocol is `24.43 / 0.773 / 0.078` (so Joint Exp-1 beats pure 3DGS across the board under the same protocol). The native C++ pipeline and the pure-3DGS baseline use exactly the same protocol.

### 3.3 Measured effect of the v2 compression and texture cleaning constraints (`data/retail_street_planar_hybrid_v2`)

On top of v1, 3 constraints were added and the pipeline was re-run end to end from scratch (6 min 51 s, 28 Super-Planes, valid area `456.5 m²`, atlas `2880×2992`, runtime atlas only **4.35 MB**):
1. **Redundant in-plane `FreeCompletion` (PromptDA completion) Gaussians are removed at initialization**, and the ADC in-plane split suppression band is widened to `0.08m`;
2. **A pixel-level `floater_reg` (weight `0.006`) based on the exact CUDA `dL_dfinal_T` is added in `renderer.cpp` + `optimizeOfflineNDT()`**, with an automatic final-round cleanup of transparent floaters at the end of training: the final round removed **202,441** planar floater Gaussians whose opacity had been pushed down in one pass, reducing the total Gaussian count from v1's 1.854 million to **1.642 million (-11.4%, PLY 48 MB smaller)**;
3. **`PlanarAtlas::ClampParams()` (`tex_coarse ∈ [0,1]`, `tex_fine ∈ [-0.45,0.45]`, `sh1_atlas ∈ [-0.20,0.20]`) and a stronger SH-1 L2 regularization are added**: viewing v2 in `Mode 3: Planar Atlas Only`, the large colored artifact patches of v1 are essentially gone and the perforated metal walls and floor-tile textures look clean and natural, while the full hybrid image of `Mode 0` and the fused depth of `Mode 1` both stay sharp and seamless.

- v2 four-panel screenshot comparison: `results/planar_cpp_retail_street/viewer_test_v2/viewer_4mode_showcase_v2.jpg`

---

## 4. 3D visualization guide: how to view the complete hybrid scene

### 4.1 Option A (recommended): built-in interactive GPU Web 3D viewer (complete scene in real time at 390+ FPS)

Start the built-in Web 3D Viewer directly from the repository root to fly freely through the **complete fused PlanarAtlas + 3DGS 3D scene** in the browser, without downloading the PLY:

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
export LD_LIBRARY_PATH="/home/gaoxiang/data/gaussian_lic_repro/mamba_root/envs/gaussian_lic/lib/python3.12/site-packages/torch/lib:/home/gaoxiang/data/gaussian_lic_repro/Software/TensorRT-10.13.3.9/lib:${LD_LIBRARY_PATH}"
/home/gaoxiang/data/gaussian_lic_repro/mamba_root/envs/gaussian_lic/bin/python \
  scripts/gs3d_remote_viewer.py --port 8088
```

Then open `http://localhost:8088` in a local browser (for a remote development machine, use IDE port forwarding or `ssh -L 8088:localhost:8088 <host>`) and select **`retail_street_planar_hybrid`** in the scene drop-down at the top left:
- The back end `gs3d_viewer_load_ply()` automatically finds `planar_atlas/planes.yaml` in the same directory and loads the 30 Super-Plane texture atlases together with the 1.85 million non-planar Gaussians;
- The rendering-mode drop-down switches between **5 modes in real time with one click**; measured frame rates at `960×720` on the RTX PRO 5000:

| Rendering mode | UI name | Frame time (`960×720`) | Frame rate | Description |
| :---: | :--- | :---: | :---: | :--- |
| **Mode 0** | `Hybrid RGB (Full Scene)` | **2.56 ms** | **390.7 FPS** | Default: non-planar 3DGS and planar differentiable textures fused seamlessly by true depth |
| **Mode 1** | `Hybrid Depth (Fused 3DGS+Atlas)` | **3.84 ms** | **260.4 FPS** | Fused metric depth map (contains both foreground 3DGS and true background plane depth, no black holes) |
| **Mode 2** | `Split RGB \| Depth` | **5.02 ms** | **199.0 FPS** | Left half full hybrid RGB, right half full fused depth, for checking the geometric fit |
| **Mode 3** | `Planar Atlas Only` | **1.67 ms** | **599.7 FPS** | Shows only the 30 Super-Plane texture planes (for diagnosing plane coverage and cut-out areas) |
| **Mode 4** | `Non-Planar 3DGS Only` | **2.11 ms** | **473.0 FPS** | Shows only the non-planar 3DGS field (for comparing the effect of the plane completion) |

> Adding the full `PlanarAtlas` rendering costs only **0.45 ms** more than pure 3DGS (`2.11 ms`), and the whole scene stays interactive at **~390 FPS**.

#### Screenshots of the 5 modes

- Four-panel comparison (Mode 0 / Mode 1 / Mode 3 / Mode 4): `results/planar_cpp_retail_street/viewer_test/viewer_4mode_showcase.jpg`
- Split-screen mode (Mode 2 Split RGB | Depth): `results/planar_cpp_retail_street/viewer_test/mode_2.jpg`

### 4.2 Option B: external 3D software (Blender / MeshLab / CloudCompare)

Generic third-party `.ply` viewers (e.g. SuperSplat, PlayCanvas) only read standard 3DGS point clouds and cannot recognize the custom planar texture format. For this reason `PlanarAtlas::Save()` automatically exports a standard UV-textured triangle mesh when saving:
- Planar mesh: `data/retail_street_planar_hybrid/gs3d/planar_atlas/planar_mesh.obj` (automatically linked to `planar_mesh.mtl` and `atlas_albedo.png`)
- Non-planar Gaussians: `data/retail_street_planar_hybrid/gs3d/point_cloud.ply`

Import both `planar_mesh.obj` and `point_cloud.ply` into **Blender** (with a 3DGS add-on such as 3DGS Render / KIRI Engine) or **CloudCompare / MeshLab** to view the complete hybrid 3D scene in the same coordinate frame in third-party tools.
