#!/bin/bash
#
#   @file  docker/stop_delete_container.sh
#   @brief Stops and removes the lightning-lm container
#          ros2-humble-lightning-lm-cont. The image and the build cache
#          (docker/tmp/ws) are kept; recreate with docker/container_run.sh.
#
#   @author Deneth K
#

CONTAINER="${LIGHTNING_CONTAINER:-ros2-humble-lightning-lm-cont}"

docker stop "${CONTAINER}"
docker rm "${CONTAINER}"
