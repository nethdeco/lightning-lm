#!/bin/bash
#
#   @file  scripts/loc_rviz_demo.sh
#   @brief Online localization on a saved map, shown in RViz 2 (and the
#          built-in UI if system.with_ui is true), driven by a ROS 2 bag.
#
#   Run INSIDE the container from the package folder, after building:
#     cd /ros2_map_ws/src/lightning-lm
#     scripts/loc_rviz_demo.sh [config] [bag] [rate]
#   defaults: ./config/default_yako_livox.yaml,
#             /datalogs/kawasaki/levox/12_8/ros2_bag, 1.0
#
#   Starts (all stopped together with Ctrl+C):
#     1. run_loc_online (map from system.map_path of the config, start pose =
#        map origin)                       -> TF map -> base_link
#     2. pcl_ros pcd_to_pointcloud         -> /cloud_pcd (global.pcd, frame map)
#     3. static TF base_link -> LIDAR_FRAME (fasterlio.extrinsic_T, to show the
#        live scan; base_link = IMU body frame of lightning-lm)
#     4. rviz2 -d config/rviz/lightning_loc.rviz (use_sim_time)
#     5. ros2 bag play --clock, only the lidar / IMU topics of the config
#        (the bag's own /tf is not played: it would fight with map -> base_link)
#
#   LIDAR_FRAME = header.frame_id of the scans (default: read from the bag's
#   first lidar message is not possible offline, so set it if it is not
#   "velodyne", e.g. LIDAR_FRAME=livox_frame scripts/loc_rviz_demo.sh).
#   The start pose must be near the map origin (bag starting where mapping
#   started); otherwise relocalize with the /lightning/loc_cmd service.
#
#   @author Deneth K
#

set -e

CONFIG="${1:-./config/default_yako_livox.yaml}"
BAG="${2:-/datalogs/kawasaki/levox/12_8/ros2_bag}"
RATE="${3:-1.0}"
LIDAR_FRAME="${LIDAR_FRAME:-velodyne}"
RVIZ_CONFIG="${RVIZ_CONFIG:-./config/rviz/lightning_loc.rviz}"

[ -f "${CONFIG}" ] || { echo "ERROR: config ${CONFIG} not found (run from the package folder)" >&2; exit 1; }
[ -d "${BAG}" ] || { echo "ERROR: bag ${BAG} not found" >&2; exit 1; }

# Values from the config: map folder, topics, lidar extrinsic
read -r MAP_PATH LIDAR_TOPIC IMU_TOPIC EX EY EZ < <(python3 - "${CONFIG}" << 'EOF'
import sys, yaml
c = yaml.safe_load(open(sys.argv[1]))
t = c["fasterlio"]["extrinsic_T"]
print(c["system"]["map_path"], c["common"]["lidar_topic"], c["common"]["imu_topic"], *t)
EOF
)

[ -f "${MAP_PATH}/global.pcd" ] || { echo "ERROR: no map in ${MAP_PATH} (build one with run_slam_offline first)" >&2; exit 1; }

echo "config ${CONFIG}: map ${MAP_PATH}, topics ${LIDAR_TOPIC} ${IMU_TOPIC}, lidar frame ${LIDAR_FRAME}"

PIDS=()
cleanup() {
    echo "stopping..."
    kill "${PIDS[@]}" 2> /dev/null || true
    wait 2> /dev/null || true
}
trap cleanup EXIT INT TERM

ros2 run lightning run_loc_online --config "${CONFIG}" &
PIDS+=($!)

ros2 run pcl_ros pcd_to_pointcloud --ros-args \
    -p file_name:="${MAP_PATH}/global.pcd" -p tf_frame:=map -p publishing_period_ms:=2000 \
    -p use_sim_time:=true > /dev/null 2>&1 &
PIDS+=($!)

ros2 run tf2_ros static_transform_publisher --x "${EX}" --y "${EY}" --z "${EZ}" \
    --frame-id base_link --child-frame-id "${LIDAR_FRAME}" > /dev/null 2>&1 &
PIDS+=($!)

rviz2 -d "${RVIZ_CONFIG}" --ros-args -p use_sim_time:=true > /dev/null 2>&1 &
PIDS+=($!)

sleep 5   # map loading, RViz start

ros2 bag play "${BAG}" --clock --rate "${RATE}" --topics "${LIDAR_TOPIC}" "${IMU_TOPIC}"
echo "bag finished; Ctrl+C to stop localization / RViz"
wait
