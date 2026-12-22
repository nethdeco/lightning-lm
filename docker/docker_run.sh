#!/bin/bash
#
#   @file  docker/docker_run.sh
#   @brief Runs lightning-lm in a throw-away (--rm) container named
#          ros2-humble-lightning-lm-run, from ros2-humble-lightning-lm-env.
#
#   Only one such container runs at a time; another shell in it:
#     docker exec -it ros2-humble-lightning-lm-run /entrypoint.sh bash
#   (the persistent container of docker/container_run.sh has its own name,
#   ros2-humble-lightning-lm-cont, so both can run side by side).
#
#   The mounted package is built in the container (build kept in
#   docker/tmp/ws/{build,install,log}: first build takes minutes, then
#   seconds). The 3DGS module is disabled (no CUDA / LibTorch in the image).
#
#   The package is compiled only with --build. The container always stays open
#   with a shell afterwards (also when the build or the program fails); `exit`
#   leaves and removes it.
#
#   Usage (from anywhere):
#     docker/docker_run.sh                          shell (cwd /ros2_map_ws), no build
#     docker/docker_run.sh --build                  build, then shell
#     docker/docker_run.sh <exe> [args...]          `ros2 run lightning <exe> [args...]`
#                                                   from the package folder, then shell
#     docker/docker_run.sh --build <exe> [args...]  build first, then as above
#   e.g.
#     docker/docker_run.sh --build run_slam_offline --config ./config/default_nclt.yaml \
#       --input_bag /datalogs/<bag>.db3
#     docker/docker_run.sh run_loc_online --config ./config/default_nclt.yaml
#
#   Mounts:
#     <package>                  -> /ros2_map_ws/src/lightning-lm
#     <package>/docker/tmp/ws/*  -> /ros2_map_ws/{build,install,log}
#     /home/$USER/datalogs       -> /datalogs   (LIGHTNING_DATALOGS for another folder)
#     /tmp/.X11-unix             -> RViz / Pangolin UI
#     /etc/localtime (read-only) -> host time zone
#
#   Container name: LIGHTNING_RUN_CONTAINER (default ros2-humble-lightning-lm-run).
#   ROS 2 domain: ROS_DOMAIN_ID of the host shell (default 0).
#   ROS logs: ROS_LOG_DIR = <package>/docker/tmp/ros_log (kept after --rm).
#
#   @author Deneth K
#

set -e

IMAGE="${LIGHTNING_IMAGE:-ros2-humble-lightning-lm-env}"
CONTAINER="${LIGHTNING_RUN_CONTAINER:-ros2-humble-lightning-lm-run}"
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

  echo "ERROR: container ${CONTAINER} already exists (running?); open a shell in it with:" >&2
  echo "  docker exec -it ${CONTAINER} /entrypoint.sh bash" >&2
  echo "or remove it first: docker rm -f ${CONTAINER}" >&2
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

BUILD="colcon build --packages-select lightning --cmake-args -DCMAKE_BUILD_TYPE=Release -DENABLE_3DGS=OFF -DBUILD_TESTING=OFF"

# Build step: report the result, never stop the container on failure.
BUILD_STEP="${BUILD} && echo '=== build OK' || echo '=== BUILD FAILED (fix, then: ${BUILD})'"
# Keep the container open: interactive shell in the workspace
# (~/.bashrc sources ROS and install/setup.bash).
KEEP_OPEN="cd /ros2_map_ws; exec bash"
# Ctrl+C stops the build / program but not this wrapper (a trap, unlike an
# ignored signal, is not inherited: children still get the default SIGINT).
KEEP_ON_INT="trap : INT"

DO_BUILD=false

if [ "${1:-}" = "--build" ]; then

  DO_BUILD=true
  shift
elif [ "${1:-}" = "--shell" ]; then

  shift   # same as no option (kept for compatibility)
fi

if [ $# -gt 0 ]; then

  RUN="[ -f install/setup.bash ] || { echo '=== not built yet: run with --build' >&2; false; }"
  RUN="${RUN} && source install/setup.bash && cd ${PKG_IN_CONTAINER} && ros2 run lightning $(printf '%q ' "$@")"
fi

if ${DO_BUILD} && [ -n "${RUN:-}" ]; then

  COMMAND=(bash -c "${KEEP_ON_INT}; ${BUILD} && { ${RUN}; } || echo '=== build or run failed'; ${KEEP_OPEN}")
elif ${DO_BUILD}; then

  COMMAND=(bash -c "${KEEP_ON_INT}; ${BUILD_STEP}; ${KEEP_OPEN}")
elif [ -n "${RUN:-}" ]; then

  COMMAND=(bash -c "${KEEP_ON_INT}; { ${RUN}; } || echo '=== run failed'; ${KEEP_OPEN}")
else

  COMMAND=(bash)
  echo "shell in ${CONTAINER} (no build); build with: ${BUILD}"
fi

exec docker run --rm -it --name "${CONTAINER}" --network host --ipc host \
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
  "${IMAGE}" "${COMMAND[@]}"
