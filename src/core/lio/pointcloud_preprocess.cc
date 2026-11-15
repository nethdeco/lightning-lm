#include "pointcloud_preprocess.h"
#include <algorithm>
#include <cmath>
#include <execution>
#include <numeric>

#include <glog/logging.h>

namespace lightning {

void PointCloudPreprocess::Set(LidarType lid_type, double bld, int pfilt_num) {
    lidar_type_ = lid_type;
    blind_ = bld;
    point_filter_num_ = pfilt_num;
}

/**
 * Convert a standard ROS PointCloud2 scan into the internal point cloud.
 *
 * Dispatches on `fasterlio.lidar_type` from the config (Ouster, Velodyne, RoboSense or Livox MID-360).
 * The handler filters and downsamples the scan into cloud_out_, which is then copied to
 * pcl_out. Each output point carries its time offset within the scan in ms, used later
 * for motion undistortion.
 *
 * Livox CustomMsg scans (lidar_type 1, AVIA) use the overload below. For a lidar_type with
 * no PointCloud2 handler an error is logged and pcl_out receives whatever cloud_out_ held before.
 */
void PointCloudPreprocess::Process(const sensor_msgs::msg::PointCloud2 ::SharedPtr &msg, PointCloudType::Ptr &pcl_out) {
    switch (lidar_type_) {
        case LidarType::OUST64:
            Oust64Handler(msg);
            break;

        case LidarType::VELO32:
            VelodyneHandler(msg);
            break;

        case LidarType::ROBOSENSE:
            RoboSenseHandler(msg);
            break;

        case LidarType::LIVOX360:
            // Livox MID-360 driver in PointCloud2 mode instead of CustomMsg.
            LivoxPointCloud2Handler(msg);
            break;

        default:
            LOG(ERROR) << "Error LiDAR Type";
            break;
    }
    *pcl_out = cloud_out_;
}

/**
 * Convert a Livox CustomMsg scan (livox_ros_driver2) into the internal point cloud.
 *
 * Keeps every point_filter_num_-th point that is inside the height ROI (roi.height_min/max)
 * and outside the blind zone (fasterlio.blind), and drops consecutive duplicate points.
 * Each output point carries its time offset within the scan in ms.
 *
 * An empty scan gives an empty pcl_out.
 */
void PointCloudPreprocess::Process(const livox_ros_driver2::msg::CustomMsg::SharedPtr &msg,
                                   PointCloudType::Ptr &pcl_out) {
    cloud_out_.clear();
    cloud_full_.clear();

    const int plsize = msg->point_num;

    // Nothing to do for an empty scan.
    if (plsize == 0) {
        *pcl_out = cloud_out_;
        return;
    }

    cloud_out_.reserve(plsize);
    cloud_full_.resize(plsize);

    // is_valid_pt[i] is set to 1 for points that pass the filters in pass 1.
    // char instead of bool: std::vector<bool> packs bits, so parallel writes would race.
    std::vector<char> is_valid_pt(plsize, 0);

    // Point indices 0 .. plsize-1, iterated in parallel below.
    std::vector<uint> index(plsize);
    std::iota(index.begin(), index.end(), 0);

    // Pass 1 (parallel): convert each sampled point and mark it valid if it is inside the
    // height ROI and outside the blind zone. Each iteration only touches its own index.
    std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const uint &i) {
        // Downsample: only every point_filter_num_-th point is used.
        if (i % point_filter_num_ != 0) {
            return;
        }

        // Copy the Livox point into our point type.
        PointType &pt = cloud_full_[i];
        pt.x = msg->points[i].x;
        pt.y = msg->points[i].y;
        pt.z = msg->points[i].z;
        pt.intensity = msg->points[i].reflectivity;

        // Per-point time offset, stored in ms (offset_time is in ns).
        pt.time = msg->points[i].offset_time / double(1000000);

        // roi.height_min/max: drop ground and ceiling points.
        const bool inside_height_roi = pt.z >= height_min_ && pt.z <= height_max_;
        // fasterlio.blind: drop points too close to the sensor (e.g. the robot's own body).
        // Squared distances are compared to avoid a sqrt.
        const bool outside_blind_zone = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z > blind_ * blind_;

        if (inside_height_roi && outside_blind_zone) {
            is_valid_pt[i] = 1;
        }
    });

    // True if two points are at the same position (within kEps on every axis).
    auto same_position = [](const PointType &a, const PointType &b) {
        constexpr float kEps = 1e-7;
        return std::abs(a.x - b.x) <= kEps && std::abs(a.y - b.y) <= kEps && std::abs(a.z - b.z) <= kEps;
    };

    // Pass 2 (serial): keep valid points, skipping any that repeat the previous kept point.
    // Livox drivers can emit the same point twice in a row. This runs serially because each
    // decision depends on the point kept just before it.
    for (int i = 0; i < plsize; ++i) {
        // Filtered out in pass 1 (skipped by downsampling, outside ROI, or in the blind zone).
        if (!is_valid_pt[i]) {
            continue;
        }

        // Duplicate of the last point we kept.
        if (!cloud_out_.empty() && same_position(cloud_full_[i], cloud_out_.points.back())) {
            continue;
        }

        cloud_out_.points.push_back(cloud_full_[i]);
    }

    // Unorganized cloud: one row of N points.
    cloud_out_.width = cloud_out_.size();
    cloud_out_.height = 1;
    cloud_out_.is_dense = false;
    *pcl_out = cloud_out_;
}

/**
 * Livox MID-360 scan published as PointCloud2 (lidar_type 5, LIVOX360).
 * Expected fields: x y z intensity tag line timestamp.
 *
 * Same filters as the CustomMsg path: downsampling, blind zone and height ROI.
 * Each point's absolute timestamp (ns) is turned into an offset from the scan's header
 * stamp, in ms, which is what the undistortion step expects.
 */
void PointCloudPreprocess::LivoxPointCloud2Handler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    cloud_out_.clear();
    cloud_full_.clear();

    pcl::PointCloud<livox_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    cloud_out_.reserve(pl_orig.size());

    // Scan start time in ns; point offsets are measured from here.
    const double scan_begin_ns = msg->header.stamp.sec * 1e9 + msg->header.stamp.nanosec;

    for (size_t i = 0; i < pl_orig.size(); ++i) {
        if (i % point_filter_num_ != 0) {
            continue;
        }

        const auto &src = pl_orig.points[i];

        // Blind zone (squared distance, avoids a sqrt). Also drops the (0,0,0) no-return points.
        if (src.x * src.x + src.y * src.y + src.z * src.z < blind_ * blind_) {
            continue;
        }

        // Height ROI
        if (src.z < height_min_ || src.z > height_max_) {
            continue;
        }

        PointType pt;
        pt.x = src.x;
        pt.y = src.y;
        pt.z = src.z;
        pt.intensity = src.intensity;
        // ns -> ms; clamp in case a point is stamped slightly before the header.
        pt.time = std::max(0.0, (src.timestamp - scan_begin_ns) / 1e6);
        cloud_out_.points.push_back(pt);
    }

    cloud_out_.width = cloud_out_.size();
    cloud_out_.height = 1;
    cloud_out_.is_dense = false;
}

void PointCloudPreprocess::Oust64Handler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    cloud_out_.clear();
    cloud_full_.clear();

    pcl::PointCloud<ouster_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.size();
    cloud_out_.reserve(plsize);

    for (int i = 0; i < pl_orig.points.size(); i++) {
        if (i % point_filter_num_ != 0) {
            continue;
        }

        double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
                       pl_orig.points[i].z * pl_orig.points[i].z;

        if (range < (blind_ * blind_)) {
            continue;
        }

        if (pl_orig.points[i].z < height_min_ || pl_orig.points[i].z > height_max_) {
            continue;
        }

        PointType added_pt;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;

        added_pt.time = pl_orig.points[i].t / 1e6;
        cloud_out_.points.push_back(added_pt);
    }

    cloud_out_.width = cloud_out_.size();
    cloud_out_.height = 1;
    cloud_out_.is_dense = false;
}

void PointCloudPreprocess::RoboSenseHandler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    cloud_out_.clear();
    cloud_full_.clear();

    pcl::PointCloud<PointRobotSense> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);

    int plsize = pl_orig.size();
    cloud_out_.reserve(plsize);

    double head_time = msg->header.stamp.sec + msg->header.stamp.nanosec / 1e9;

    /// RoboSense的时间戳是double, 均为linux时间且单位为秒，这里减去header time并乘以1000得到毫秒为单位的时间戳

    for (int i = 0; i < pl_orig.points.size(); i++) {
        if (i % point_filter_num_ != 0) {
            continue;
        }

        double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
                       pl_orig.points[i].z * pl_orig.points[i].z;

        if (range < (blind_ * blind_)) {
            continue;
        }

        if (pl_orig.points[i].z < height_min_ || pl_orig.points[i].z > height_max_) {
            continue;
        }

        PointType added_pt;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;

        added_pt.time = (pl_orig.points[i].timestamp - head_time) * 1e3;  //  / 1e6;  // curvature unit: ms

        cloud_out_.points.push_back(added_pt);
    }

    cloud_out_.width = cloud_out_.size();
    cloud_out_.height = 1;
    cloud_out_.is_dense = false;
}

void PointCloudPreprocess::VelodyneHandler(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    cloud_out_.clear();
    cloud_full_.clear();

    pcl::PointCloud<velodyne_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.points.size();

    // Nothing to do for an empty scan (the code below reads the first and last point).
    if (plsize == 0) {
        return;
    }

    cloud_out_.reserve(plsize);

    /*** These variables only works when no point timestamps given ***/
    double omega_l = 3.61;  // scan angular velocity
    std::vector<bool> is_first(num_scans_, true);
    std::vector<double> yaw_fp(num_scans_, 0.0);    // yaw of first scan point
    std::vector<float> yaw_last(num_scans_, 0.0);   // yaw of last scan point
    std::vector<float> time_last(num_scans_, 0.0);  // last offset time
    /*****************************************************************/

    if (pl_orig.points[plsize - 1].time > 0) {
        given_offset_time_ = true;
    } else {
        given_offset_time_ = false;
        double yaw_first = atan2(pl_orig.points[0].y, pl_orig.points[0].x) * 57.29578;
        double yaw_end = yaw_first;
        int layer_first = pl_orig.points[0].ring;
        for (uint i = plsize - 1; i > 0; i--) {
            if (pl_orig.points[i].ring == layer_first) {
                yaw_end = atan2(pl_orig.points[i].y, pl_orig.points[i].x) * 57.29578;
                break;
            }
        }
    }

    for (int i = 0; i < plsize; i++) {
        PointType added_pt;

        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        added_pt.time = pl_orig.points[i].time * time_scale_;  // curvature unit: ms

        if (!given_offset_time_) {
            int layer = pl_orig.points[i].ring;

            // Ring index must fit the per-ring arrays sized by `scan_line` in the config.
            if (layer < 0 || layer >= num_scans_) {
                continue;
            }

            double yaw_angle = atan2(added_pt.y, added_pt.x) * 57.2957;

            if (is_first[layer]) {
                yaw_fp[layer] = yaw_angle;
                is_first[layer] = false;
                added_pt.time = 0.0;
                yaw_last[layer] = yaw_angle;
                time_last[layer] = added_pt.time;
                continue;
            }

            // compute offset time
            if (yaw_angle <= yaw_fp[layer]) {
                added_pt.time = (yaw_fp[layer] - yaw_angle) / omega_l;
            } else {
                added_pt.time = (yaw_fp[layer] - yaw_angle + 360.0) / omega_l;
            }

            if (added_pt.time < time_last[layer]) {
                added_pt.time += 360.0 / omega_l;
            }

            yaw_last[layer] = yaw_angle;
            time_last[layer] = added_pt.time;
        }

        // Downsample, then drop points inside the blind zone.
        // NOTE: unlike the other LiDAR types, the roi height filter is not applied here;
        // the Velodyne configs (e.g. default_utbm.yaml) are tuned without it.
        if (i % point_filter_num_ != 0) {
            continue;
        }

        const double range_sq = added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z;
        if (range_sq > blind_ * blind_) {
            cloud_out_.points.push_back(added_pt);
        }
    }

    cloud_out_.width = cloud_out_.size();
    cloud_out_.height = 1;
    cloud_out_.is_dense = false;
}

}  // namespace lightning
