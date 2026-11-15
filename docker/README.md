# lightning-lm Docker

A Docker guide for the lightning-lm project, covering building and running the image.

## Build

You can build the image locally, or pull a prebuilt one (see below). To build locally, install Docker and run:

```bash
cd docker
docker build -t lighting_lm_image .
```

The container runs as the non-root user `ros` (UID 1000, passwordless `sudo`), with the workspace at `/home/ros/ros2_ws`. Pass your host user at build time so files written to mounted folders are owned by you:

```bash
docker build -t lighting_lm_image \
    --build-arg USERNAME=$(whoami) --build-arg USER_UID=$(id -u) --build-arg USER_GID=$(id -g) .
```

The workspace is then at `/home/<your username>/ros2_ws`.

The build can take more than half an hour, and may fail along the way. You can choose any name for the image with `-t`.

The image holds the dependencies only. Mount your local checkout and build lightning-lm in the container (see [Run from local source](#run-from-local-source)).

## Pull the prebuilt image

A prebuilt image is hosted on Tencent Cloud. The registry is in China, so it pulls fast from there; it can be pulled and running in about two minutes:

```bash
docker pull docker.cnb.cool/gpf2025/slam:demo
```

Versions are listed on the [Tencent Cloud package page](https://cnb.cool/gpf2025/slam/-/packages/docker/slam).

## Run from local source

`docker/container_run.sh` mounts this repository at `~/ros2_ws/src/lightning-lm` inside the container and opens a shell in the workspace:

```bash
docker/container_run.sh lightning_lm lighting_lm_image
# mount a dataset read-only at /data/nclt.db3:
DATA=$HOME/data/nclt.db3 docker/container_run.sh lightning_lm lighting_lm_image
# run a command instead of a shell:
docker/container_run.sh lightning_lm lighting_lm_image ros2 pkg list
```

Then build in the container:

```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Edits on the host are seen in the container straight away. The container is removed on exit, so `build/` and `install/` do not persist between runs. The script uses the host GPU when the NVIDIA container runtime is installed.

## Run the prebuilt image

Mount your downloaded dataset into the container so it can be played back without copying it in:

```bash
docker run -it --rm \
    -e "DISPLAY=$DISPLAY" \
    -e "QT_X11_NO_MITSHM=1" \
    -v "/tmp/.X11-unix:/tmp/.X11-unix:rw" \
    -v "$HOME/.Xauthority:/root/.Xauthority:rw" \
    -v "$(pwd)/nclt.db3:/tmp/nclt.db3" \
    --gpus all \
    --network=host \
    docker.cnb.cool/gpf2025/slam:demo
```

- `DISPLAY`, `QT_X11_NO_MITSHM`, the `/tmp/.X11-unix` mount and the `.Xauthority` mount: show GUI windows on the host. The prebuilt image was built from an earlier Dockerfile and runs as root, with lightning-lm already built in.
- `$(pwd)/nclt.db3:/tmp/nclt.db3`: mounts a local bag file into the container; change it to your own data.
- `--gpus all`: use the host GPU.
- `--network=host`: share the host network.
- The last line is the image to run.
