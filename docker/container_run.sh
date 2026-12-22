#!/bin/bash
#
#   @file  docker/container_run.sh
#   @brief Creates the persistent lightning-lm container
#          (ros2-humble-lightning-lm-cont) from ros2-humble-lightning-lm-env
#          and opens a shell in it.
#
#   Unlike docker/docker_run.sh (throw-away container, --rm), this container
#   is kept after exit; manage it with:
#     docker/login.sh                  another shell in the running container
#     docker/start_container.sh        start it again (e.g. after a reboot)
#     docker/stop_container.sh         stop it
#     docker/stop_delete_container.sh  stop and remove it
#
#   Usage (from anywhere):
#     docker/container_run.sh          create + start the container, open a shell
#     docker/container_run.sh -d       create + start it in the background only
#
#   In the container (cwd /ros2_map_ws):
#     colcon build --packages-select lightning --cmake-args \
#       -DCMAKE_BUILD_TYPE=Release -DENABLE_3DGS=OFF && source install/setup.bash
#
#   Mounts: same as docker/docker_run.sh
#     <package>                  -> /ros2_map_ws/src/lightning-lm
#     <package>/docker/tmp/ws/*  -> /ros2_map_ws/{build,install,log}
#     /home/$USER/datalogs       -> /datalogs   (LIGHTNING_DATALOGS for another folder)
#     /tmp/.X11-unix             -> RViz / Pangolin UI
#     /etc/localtime (read-only) -> host time zone
#
#   @author Deneth K
#

set -e

IMAGE="${LIGHTNING_IMAGE:-ros2-humble-lightning-lm-env}"
CONTAINER="${LIGHTNING_CONTAINER:-ros2-humble-lightning-lm-cont}"
DATALOGS_DIR="${LIGHTNING_DATALOGS:-/home/$USER/datalogs}"
PACKAGE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
WS_CACHE="${PACKAGE_DIR}/docker/tmp/ws"
PKG_IN_CONTAINER=/ros2_map_ws/src/lightning-lm

docker image inspect "${IMAGE}" > /dev/null 2>&1 || {

  echo "ERROR: image ${IMAGE} missing; build it with:" >&2
  echo "  ${PACKAGE_DIR}/docker/docker_build.sh" >&2
  exit 1
}

if docker container inspect "${CONTAINER}" > /dev/null 2>&1; then

  echo "ERROR: container ${CONTAINER} already exists; use docker/start_container.sh" >&2
  echo "  and docker/login.sh, or docker/stop_delete_container.sh to recreate it" >&2
  exit 1
fi

# Folders created by the current user (docker would create them as root).
mkdir -p "${WS_CACHE}/build" "${WS_CACHE}/install" "${WS_CACHE}/log" \
  "${PACKAGE_DIR}/docker/tmp/ros_log"
[ -d "${DATALOGS_DIR}" ] || mkdir -p "${DATALOGS_DIR}"

# GUI from the container.
if command -v xhost > /dev/null && [ -n "${DISPLAY:-}" ]; then

  xhost +local: > /dev/null || echo "warning: xhost failed, GUI may not open"
fi

echo "creating ${CONTAINER} from ${IMAGE}"
docker run -d -it \
  --name "${CONTAINER}" \
  --network host --ipc host \
  --shm-size 4g \
  -e DISPLAY="${DISPLAY:-:0}" -e QT_X11_NO_MITSHM=1 \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
  -e ROS_LOG_DIR="${PKG_IN_CONTAINER}/docker/tmp/ros_log" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v /etc/localtime:/etc/localtime:ro \
  -v "${PACKAGE_DIR}:${PKG_IN_CONTAINER}" \
  -v "${WS_CACHE}/build:/ros2_map_ws/build" \
  -v "${WS_CACHE}/install:/ros2_map_ws/install" \
  -v "${WS_CACHE}/log:/ros2_map_ws/log" \
  -v "${DATALOGS_DIR}:/datalogs" \
  "${IMAGE}" bash > /dev/null

if [ "${1:-}" = "-d" ]; then

  exit 0
fi

exec docker exec -it "${CONTAINER}" /entrypoint.sh bash
