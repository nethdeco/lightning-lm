#!/bin/bash
#
# Start the lightning-lm image with this repository mounted as the workspace
# source, then open a shell (or run the given command). Build it yourself in
# the container with colcon.
#
# Usage (from anywhere):
#   docker/container_run.sh <container_name> <image_name:tag> [command...]
#
# Examples:
#   docker/container_run.sh lightning_lm lighting_lm_image
#   DATA=$HOME/data/nclt.db3 docker/container_run.sh lightning_lm lighting_lm_image
#
# Build the image with your host user first, so files written to the mounted
# source stay yours:
#   cd docker
#   docker build -t lighting_lm_image \
#     --build-arg USERNAME=$(whoami) --build-arg USER_UID=$(id -u) --build-arg USER_GID=$(id -g) .
#
# Environment options:
#   DATA=/path/to/file_or_dir   mount data read-only at /data/<name>
#

set -euo pipefail


# -----------------------------------------------------------------------------
# Arguments
# -----------------------------------------------------------------------------

if [ "$#" -lt 2 ]; then
  echo "Usage: $0 <container_name> <image_name:tag> [command...]"
  exit 1
fi

CONTAINER_NAME="$1"
IMAGE_NAME="$2"
shift 2

# Default command: an interactive shell.
if [ "$#" -eq 0 ]; then
  set -- bash
fi


# -----------------------------------------------------------------------------
# Paths
# -----------------------------------------------------------------------------

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

# Repo root (parent of docker/)
PROJECT_DIR="$(dirname -- "$SCRIPT_DIR")"

# Read an ENV value baked into the image.
image_env() {
  docker image inspect -f '{{range .Config.Env}}{{println .}}{{end}}' "$IMAGE_NAME" \
    | sed -n "s/^$1=//p"
}

# Workspace path and user depend on the USERNAME build arg.
ROS_WS="$(image_env ROS_WS)"
IMAGE_USER="$(image_env USERNAME)"

if [ -z "$ROS_WS" ]; then
  echo "Image '$IMAGE_NAME' not found or has no ROS_WS; build it first (see docker/README.md)."
  exit 1
fi

SRC_IN_CONTAINER="$ROS_WS/src/lightning-lm"

echo "Host source:     $PROJECT_DIR"
echo "Container mount: $SRC_IN_CONTAINER"


# -----------------------------------------------------------------------------
# Optional mounts and devices
# -----------------------------------------------------------------------------

EXTRA_ARGS=()

# Dataset, read-only.
if [ -n "${DATA:-}" ]; then
  DATA_ABS="$(realpath -- "$DATA")"
  DATA_IN_CONTAINER="/data/$(basename -- "$DATA_ABS")"

  EXTRA_ARGS+=(-v "$DATA_ABS:$DATA_IN_CONTAINER:ro")
  echo "Data mount:      $DATA_ABS -> $DATA_IN_CONTAINER"
fi

# Host GPU, when the NVIDIA runtime is available.
if docker info 2>/dev/null | grep -qi nvidia; then
  EXTRA_ARGS+=(--gpus all)
fi

# X authority, for GUI windows.
if [ -f "$HOME/.Xauthority" ]; then
  EXTRA_ARGS+=(-v "$HOME/.Xauthority:/home/$IMAGE_USER/.Xauthority:ro")
fi

# Allow GUI windows to use the host display.
xhost +local:docker >/dev/null 2>&1 || true


# -----------------------------------------------------------------------------
# Run
# -----------------------------------------------------------------------------

docker run -it --rm \
  --name="$CONTAINER_NAME" \
  --network host \
  --ipc host \
  \
  -e DISPLAY="${DISPLAY:-:0}" \
  -e QT_X11_NO_MITSHM=1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  \
  -v "$PROJECT_DIR:$SRC_IN_CONTAINER:rw" \
  \
  ${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"} \
  "$IMAGE_NAME" \
  "$@"
