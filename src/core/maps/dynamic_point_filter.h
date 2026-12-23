//
// Standalone offline multi-keyframe dynamic point cloud removal (DUFOMap-inspired 3D DDA visibility filter).
// Independent of 3DGS / Torch / CUDA; works for both spinning (Velodyne/Ouster/Hesai) and solid-state (Livox) LiDARs.
//

#ifndef LIGHTNING_CORE_MAPS_DYNAMIC_POINT_FILTER_H
#define LIGHTNING_CORE_MAPS_DYNAMIC_POINT_FILTER_H

#include <cstddef>
#include <vector>

#include "common/eigen_types.h"
#include "common/keyframe.h"
#include "common/point_def.h"

namespace lightning {

class DynamicPointFilter {
   public:
    struct Options {
        bool enable = true;

        /// Edge length of the fine voxels for the visibility voting (m), 0.15-0.20 m recommended
        float voxel_size = 0.15f;

        /// Edge length of the parent voxels for the local surface normal estimation (m); protects gently
        /// sloped roads, walls and parked car roofs (suited to sparse 16-line LiDARs)
        float planar_voxel_size = 1.0f;

        /// Resolution of the 2D grid for the local ground height estimation (m)
        float ground_grid_size = 1.0f;

        /// Low points within ground_protect_height of the local ground (road surface / curbs) are protected
        /// from false removal by low grazing rays
        float ground_protect_height = 0.30f;

        /// Dynamic removal only for points within max_dynamic_height above the local ground (protects high
        /// tree crowns / overhead lines / upper building facades). <= 0: no height limit
        float max_dynamic_height = 2.8f;

        /// Valid range interval of the measurements whose rays take part in the voting (m)
        float min_range = 0.6f;
        float max_range = 40.0f;

        /// Safety margin by which a ray is shortened before its end point:
        /// margin = max(hit_margin_base, hit_margin_ratio * range)
        float hit_margin_base = 0.30f;
        float hit_margin_ratio = 0.03f;

        /// Maximum perpendicular distance from the ray to the voxel's point centroid (m): the ray must really
        /// pass through the points, not just clip a corner of the voxel
        float max_ray_perp_dist = 0.075f;

        /// Minimum sine of the incidence angle sin(theta) on planar / curved voxels: rays nearly parallel to
        /// (grazing) the surface do not cast free votes (protects ground, walls and car roofs)
        float min_incidence_sin = 0.26f;  // ~sin(15 deg)

        /// Thresholds for dynamic core voxels
        int min_free_votes = 3;          // minimum number of different keyframes whose rays pass cleanly through
        float free_to_occ_ratio = 2.0f;  // minimum ratio free frames / hit frames (protects thin poles / parked
                                         // vehicles / static sculptures)
        int max_static_occ_votes = 4;    // frequently seen static objects with more hit frames than this need a
                                         // 4.0x free majority to be judged dynamic

        /// Whether to grow one step into weakly supported non-ground voxels in the 26-neighbourhood of confirmed
        /// dynamic core voxels (removes leftovers at feet / trails)
        bool enable_cluster_grow = true;

        /// Whether to also export the removed dynamic points as global_dynamic_removed.pcd (for visual checks)
        bool save_removed_pcd = false;

        /// Upper limit of parallel threads (avoids thread-local stamp arrays using too much cache on 100+ core
        /// machines)
        int max_threads = 16;
    };

    struct Stats {
        size_t input_points = 0;
        size_t output_points = 0;
        size_t removed_points = 0;
        size_t total_voxels = 0;
        size_t planar_voxels = 0;
        size_t ground_protected_voxels = 0;
        size_t height_protected_voxels = 0;
        size_t dynamic_core_voxels = 0;
        size_t dynamic_grown_voxels = 0;
        size_t processed_keyframes = 0;
        double elapsed_ms = 0.0;
    };

    DynamicPointFilter() = default;
    explicit DynamicPointFilter(const Options& opt) : opt_(opt) {}

    const Options& GetOptions() const { return opt_; }
    void SetOptions(const Options& opt) { opt_ = opt; }

    /**
     * Offline multi-keyframe visibility-based dynamic point removal on the merged global cloud.
     *
     * @param global_cloud      global cloud already transformed to the world frame (e.g. a 5 cm or 10 cm merge)
     * @param keyframes         all keyframes (kf->GetCloud() is in the IMU frame, the pose is T_w_imu)
     * @param T_imu_lidar       LiDAR-to-IMU extrinsic (to compute the exact LiDAR origin in the world frame)
     * @param use_lio_pose      true: use GetLIOPose(); false: use the loop-closure optimized GetOptPose()
     * @param removed_cloud_out optional output: the removed dynamic points (filled if not null)
     * @param stats_out         optional output: statistics
     * @return                  static global cloud with the dynamic objects removed
     */
    CloudPtr Filter(const CloudPtr& global_cloud,
                    const std::vector<Keyframe::Ptr>& keyframes,
                    const SE3& T_imu_lidar,
                    bool use_lio_pose,
                    CloudPtr* removed_cloud_out = nullptr,
                    Stats* stats_out = nullptr) const;

   private:
    Options opt_;
};

}  // namespace lightning

#endif  // LIGHTNING_CORE_MAPS_DYNAMIC_POINT_FILTER_H
