# lightning-lm Docker

Docker environment for lightning-lm: ROS 2 Humble with all dependencies of
lightning-lm (PCL, OpenCV, glog/gflags, yaml-cpp, TBB, Pangolin 0.9.3, RViz 2).
The image does **not** contain the lightning-lm source: the package is mounted
into the container at `/ros2_map_ws/src/lightning-lm` and built there.

- Image: `ros2-humble-lightning-lm-env`
- Throw-away container (`docker_run.sh`, `--rm`): `ros2-humble-lightning-lm-run`
- Persistent container (`container_run.sh`): `ros2-humble-lightning-lm-cont`

The container runs as your host user (same name, uid and gid) with
passwordless sudo, so files written to the mounted folders belong to you.

## Build the image

```bash
docker/docker_build.sh               # build ros2-humble-lightning-lm-env
docker/docker_build.sh --no-cache    # full rebuild without the docker cache
APT_MIRROR=https://mirrors.ustc.edu.cn/ubuntu/ docker/docker_build.sh   # optional apt mirror
```

The build context is the package root; `.dockerignore` sends only
`package.xml` and `thirdparty/Pangolin-0.9.3.zip`.

## Run

### Throw-away container (`--rm`)

The package is compiled only with `--build`. The container always stays open
with a shell afterwards (also if the build or the program fails); `exit`
leaves and removes it.

```bash
docker/docker_run.sh                          # shell (cwd /ros2_map_ws), no build
docker/docker_run.sh --build                  # build, then shell
docker/docker_run.sh <exe> [args...]          # `ros2 run lightning <exe> [args...]`, then shell
docker/docker_run.sh --build <exe> [args...]  # build first, then as above

# another shell in the running throw-away container
docker exec -it ros2-humble-lightning-lm-run /entrypoint.sh bash
```

Examples (run from the package folder in the container, so `./config/...` works):

```bash
docker/docker_run.sh --build run_slam_offline --config ./config/default_nclt.yaml --input_bag /datalogs/<bag>.db3
docker/docker_run.sh run_slam_online --config ./config/default_nclt.yaml
docker/docker_run.sh run_loc_online --config ./config/default_nclt.yaml
```

### Persistent container

```bash
docker/container_run.sh            # create + start the container, open a shell (-d: background only)
docker/login.sh                    # another shell (starts the container if stopped); login.sh <cmd> runs a command
docker/start_container.sh          # start it again (e.g. after a reboot)
docker/stop_container.sh           # stop it (kept)
docker/stop_delete_container.sh    # stop and remove it (image and build cache are kept)
```

## Build lightning-lm in the container

The 3DGS module needs CUDA + LibTorch + TensorRT, which are not in the image,
so build with `ENABLE_3DGS=OFF`:

```bash
cd /ros2_map_ws
colcon build --packages-select lightning --cmake-args \
  -DCMAKE_BUILD_TYPE=Release -DENABLE_3DGS=OFF
source install/setup.bash
```

## Mounts

| Host                                  | Container                          |
|---------------------------------------|------------------------------------|
| `<package>`                           | `/ros2_map_ws/src/lightning-lm`    |
| `<package>/docker/tmp/ws/{build,install,log}` | `/ros2_map_ws/{build,install,log}` |
| `/home/$USER/datalogs` (`LIGHTNING_DATALOGS`) | `/datalogs`                |
| `/tmp/.X11-unix`                      | `/tmp/.X11-unix` (RViz / Pangolin UI) |
| `/etc/localtime` (read-only)          | `/etc/localtime`                   |

ROS logs go to `<package>/docker/tmp/ros_log`. `ROS_DOMAIN_ID` is taken from
the host shell (default 0).

## Environment variables

| Variable               | Default                          | Used by |
|------------------------|----------------------------------|---------|
| `LIGHTNING_IMAGE`      | `ros2-humble-lightning-lm-env`   | all scripts |
| `LIGHTNING_CONTAINER`  | `ros2-humble-lightning-lm-cont`  | persistent container scripts |
| `LIGHTNING_RUN_CONTAINER` | `ros2-humble-lightning-lm-run` | `docker_run.sh` |
| `LIGHTNING_DATALOGS`   | `/home/$USER/datalogs`           | `docker_run.sh`, `container_run.sh` |
| `LIGHTNING_ROS_DISTRO` | `humble`                         | `docker_build.sh` |
| `APT_MIRROR`           | (Ubuntu archive)                 | `docker_build.sh` |
