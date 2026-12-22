#!/bin/bash
#
#   @file  docker/docker_build.sh
#   @brief Builds the lightning-lm image (docker/Dockerfile) as
#          ros2-humble-lightning-lm-env.
#
#   The image holds ROS 2, all lightning-lm dependencies and Pangolin; the
#   lightning-lm package itself is mounted at run time (docker/docker_run.sh).
#   The container user gets the host user's name, uid and gid, so files
#   written to mounts belong to you.
#
#   Usage (from anywhere):
#     docker/docker_build.sh             build ros2-humble-lightning-lm-env
#     docker/docker_build.sh --no-cache  full rebuild without the docker cache
#     LIGHTNING_IMAGE=other:tag docker/docker_build.sh   other image name
#     APT_MIRROR=https://mirrors.ustc.edu.cn/ubuntu/ docker/docker_build.sh
#
#   @author Deneth K
#

set -e

IMAGE="${LIGHTNING_IMAGE:-ros2-humble-lightning-lm-env}"
ROS_DISTRO="${LIGHTNING_ROS_DISTRO:-humble}"
PACKAGE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

echo "building ${IMAGE} (ROS ${ROS_DISTRO}) from ${PACKAGE_DIR}/docker/Dockerfile (user $(whoami), uid $(id -u), gid $(id -g))"

# Build context = package root (the Dockerfile copies package.xml and
# thirdparty/Pangolin-0.9.3.zip; .dockerignore keeps the rest out).
# Extra arguments (e.g. --no-cache) are passed on.
docker build -f "${PACKAGE_DIR}/docker/Dockerfile" -t "${IMAGE}" \
  --build-arg ROS_DISTRO="${ROS_DISTRO}" \
  --build-arg USERNAME="$(whoami)" \
  --build-arg USER_UID="$(id -u)" \
  --build-arg USER_GID="$(id -g)" \
  --build-arg APT_MIRROR="${APT_MIRROR:-}" \
  "$@" "${PACKAGE_DIR}"

echo "done: ${IMAGE}"
docker image ls "${IMAGE}"
