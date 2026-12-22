#!/bin/bash
#
#   @file  docker/start_container.sh
#   @brief Starts the stopped lightning-lm container ros2-humble-lightning-lm-cont
#          (created by docker/container_run.sh). Shell: docker/login.sh.
#
#   @author Deneth K
#

set -e

CONTAINER="${LIGHTNING_CONTAINER:-ros2-humble-lightning-lm-cont}"

if command -v xhost > /dev/null && [ -n "${DISPLAY:-}" ]; then

  xhost +local: > /dev/null || true
fi

docker start "${CONTAINER}"
