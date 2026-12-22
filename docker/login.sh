#!/bin/bash
#
#   @file  docker/login.sh
#   @brief Opens a shell (or runs a command) in the persistent lightning-lm
#          container ros2-humble-lightning-lm-cont; starts it first if stopped.
#
#   Usage:
#     docker/login.sh          shell (ROS + workspace sourced, cwd /ros2_map_ws)
#     docker/login.sh <cmd>    run <cmd> in the container
#
#   @author Deneth K
#

set -e

CONTAINER="${LIGHTNING_CONTAINER:-ros2-humble-lightning-lm-cont}"

docker container inspect "${CONTAINER}" > /dev/null 2>&1 || {

  echo "ERROR: container ${CONTAINER} missing; create it with docker/container_run.sh" >&2
  exit 1
}

if [ -z "$(docker ps -q -f name="^${CONTAINER}$")" ]; then

  echo "starting ${CONTAINER}"
  docker start "${CONTAINER}" > /dev/null
fi

if command -v xhost > /dev/null && [ -n "${DISPLAY:-}" ]; then

  xhost +local: > /dev/null || true
fi

if [ $# -eq 0 ]; then

  exec docker exec -it "${CONTAINER}" /entrypoint.sh bash
else

  exec docker exec -it "${CONTAINER}" /entrypoint.sh "$@"
fi
