#!/bin/bash
#
#   @file  docker/stop_container.sh
#   @brief Stops the lightning-lm container ros2-humble-lightning-lm-cont
#          (kept; start again with docker/start_container.sh).
#
#   @author Deneth K
#

set -e

CONTAINER="${LIGHTNING_CONTAINER:-ros2-humble-lightning-lm-cont}"

docker stop "${CONTAINER}"
