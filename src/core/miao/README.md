# src/core/miao: graph optimization library

`miao` is Lightning-LM's own **graph optimization library**: a slimmed-down rewrite of [g2o](https://github.com/RainerKuemmerle/g2o) (~8,600 lines). Upstream describes it as "derived from g2o, but lighter and faster, supports incremental optimization, no need to rebuild the optimization model". It does the math that corrects the trajectory after a loop closure and that smooths the localization pose.

## What it does

It solves **pose graphs** (non-linear least squares):

- **vertices (nodes)** = robot poses, e.g. keyframes;
- **edges** = measured relations between them: odometry between neighbouring keyframes, loop closures ("this keyframe matches that old one"), priors such as a height prior;
- the optimizer moves all poses together so that all constraints fit as well as possible; robust kernels make wrong constraints (bad loop matches) count less.

## Where Lightning-LM uses it

| User | What for |
| :--- | :--- |
| `src/core/loop_closing/loop_closing.cc` | **Loop closure during mapping.** Keyframes are `VertexSE3`; odometry and loop edges are `EdgeSE3`; `EdgeHeightPrior` when `loop_closing.with_height: true`; `RobustKernelCauchy` against bad loops. Levenberg-Marquardt with the sparse Eigen linear solver (`miao::SetupOptimizer<6, 3>`, ~line 30-33). The result is `traj_opt.txt`, and therefore the poses used for `global.pcd` |
| `src/core/localization/pose_graph/pgo_impl.{h,cc}` | **Localization:** fuses LIO odometry and lidar-map matches into a smooth pose (config section `pgo:`) |

Example: in the yako Mid-360 run the loop-closure correction computed by miao was at most 3.2 cm ([results/yako_livox_12_8_20261222/result.md](../../../results/yako_livox_12_8_20261222/result.md)).

## Folder layout

| Folder | Contents |
| :--- | :--- |
| `core/graph/` | graph, vertex and edge base classes (`base_vertex.h`, `base_unary_edge.h`, `base_binary_edge.h`, ...), `graph.{h,cc}`, `optimizer.{h,cc}` |
| `core/types/` | ready-made vertices / edges: `vertex_se3.h` + `edge_se3.h` (3D poses), `vertex_se2.h` + `edge_se2.h` (2D poses), `edge_se3_prior.h`, `edge_se2_prior.h`, `edge_se3_height_prior.h`, `vertex_pointxyz.h` |
| `core/opti_algo/` | solving methods: Gauss-Newton, Levenberg-Marquardt, Dogleg (`algo_select.h` picks one) |
| `core/solver/` | block solver and linear solvers: dense, sparse Eigen, CCS, PCG |
| `core/sparse/` | sparse block matrices (CCS, hash map, diagonal) |
| `core/robust_kernel/` | outlier handling: Huber, pseudo-Huber, Cauchy, Tukey, Fair, Welsch, McClure, DCS, saturated |
| `core/math/` | marginal covariances (Cholesky), matrix helpers |
| `core/common/` | settings, macros, string tools |
| `utils/` | sampling helpers, tuple tools |
| `examples/` | demos: `pose_graph`, `incremental`, `sba` (bundle adjustment), `bal`, `icp`, `data_fitting`, `sphere`. **Not built**: `add_subdirectory(examples)` is commented out in `CMakeLists.txt` |

Built as part of the `lightning` package (`add_subdirectory(core/miao)` in `src/CMakeLists.txt`).

## Why not g2o

- no external dependency;
- smaller and faster;
- **incremental**: new vertices / edges can be added to an existing problem and re-solved without rebuilding the whole optimization; this fits loop closure and localization, where the graph grows a little all the time.

## Tuning

Normally nothing in this folder needs to change. The behaviour is tuned in the config:

- loop closure: `loop_closing.loop_kf_gap`, `min_id_interval`, `closest_id_th`, `max_range`, `ndt_score_th`, `with_height`;
- localization smoothing: the `pgo:` section (noise of odometry / lidar-localization constraints, outlier thresholds, `smooth_factor`).
