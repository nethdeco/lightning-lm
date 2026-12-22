# ROS 2 Humble image with all dependencies of lightning-lm. Pangolin 0.9.3
# (thirdparty/Pangolin-0.9.3.zip) is built into /usr/local. The lightning-lm
# package itself is NOT cloned or copied in: it is mounted at runtime into
# /ros2_map_ws/src/lightning-lm and built by hand in the container.
#
# The container runs as a non-root user with passwordless sudo. Build with the
# host user's name, uid and gid so files written to mounts belong to you.
# Build context = package root (.dockerignore: only package.xml and
# thirdparty/Pangolin-0.9.3.zip are sent).
#
#   docker/docker_build.sh            build ros2-humble-lightning-lm-env
#   docker/docker_run.sh              shell in the container
#   docker/docker_run.sh <exe> args   build + ros2 run lightning <exe> args
#
# Equivalent manual commands:
#   docker build -f docker/Dockerfile -t ros2-humble-lightning-lm-env \
#     --build-arg USERNAME=$(whoami) --build-arg USER_UID=$(id -u) \
#     --build-arg USER_GID=$(id -g) .
#
#   docker run --rm -it --network host --ipc host \
#     -e DISPLAY=$DISPLAY -e QT_X11_NO_MITSHM=1 \
#     -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
#     -v /etc/localtime:/etc/localtime:ro \
#     -v $(pwd):/ros2_map_ws/src/lightning-lm \
#     -v /home/$USER/datalogs:/datalogs \
#     ros2-humble-lightning-lm-env
#
#   then (cwd /ros2_map_ws). The 3DGS module needs CUDA + LibTorch + TensorRT,
#   which are not in this image, so build with ENABLE_3DGS=OFF:
#     colcon build --packages-select lightning --cmake-args \
#       -DCMAKE_BUILD_TYPE=Release -DENABLE_3DGS=OFF && source install/setup.bash
#
# Optional APT_MIRROR (e.g. https://mirrors.ustc.edu.cn/ubuntu/) replaces the
# Ubuntu archive for faster downloads in China.
ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO}-perception

ARG ROS_DISTRO
ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=1000
ARG APT_MIRROR=
SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

LABEL description="ROS 2 image with the dependencies of lightning-lm (source mounted at runtime)"

RUN if [ -n "${APT_MIRROR}" ]; then \
      sed -i -E "s#https?://(archive|security)\.ubuntu\.com/ubuntu/?#${APT_MIRROR}#g" /etc/apt/sources.list; \
    fi

# Tools and libraries used by lightning-lm (cmake/packages.cmake).
RUN apt-get update && apt-get install -y --no-install-recommends \
      git \
      cmake \
      build-essential \
      unzip \
      tmux \
      vim-tiny \
      net-tools \
      htop \
      sudo \
      libssl-dev \
      libboost-all-dev \
      libeigen3-dev \
      libpcl-dev \
      libgoogle-glog-dev \
      libgflags-dev \
      libopencv-dev \
      libyaml-cpp-dev \
      libtbb-dev \
      libepoxy-dev \
      libglew-dev \
      libgl1-mesa-dev \
      pcl-tools \
      python3-colcon-common-extensions \
      python3-rosdep \
      ros-${ROS_DISTRO}-pcl-conversions \
      ros-${ROS_DISTRO}-pcl-ros \
      ros-${ROS_DISTRO}-rviz2 \
      ros-${ROS_DISTRO}-ros2bag \
      ros-${ROS_DISTRO}-rosbag2-storage-default-plugins \
    && rm -rf /var/lib/apt/lists/*

# Non-root user with passwordless sudo.
RUN if id -u ubuntu >/dev/null 2>&1; then userdel -r ubuntu; fi \
    && if ! getent group ${USER_GID} >/dev/null; then \
         groupadd --gid ${USER_GID} ${USERNAME}; \
       fi \
    && useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash ${USERNAME} \
    && echo "${USERNAME} ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME} \
    && mkdir -p /ros2_map_ws/src \
    && chown -R ${USER_UID}:${USER_GID} /ros2_map_ws

# Pangolin 0.9.3 from the copy shipped with lightning-lm.
COPY thirdparty/Pangolin-0.9.3.zip /tmp/Pangolin-0.9.3.zip
RUN cd /tmp && unzip -q Pangolin-0.9.3.zip \
    && cmake -S /tmp/Pangolin-0.9.3 -B /tmp/Pangolin-0.9.3/build \
         -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
         -DBUILD_EXAMPLES=OFF -DBUILD_TESTS=OFF -DBUILD_TOOLS=OFF \
         -DBUILD_PANGOLIN_PYTHON=OFF \
    && cmake --build /tmp/Pangolin-0.9.3/build -j"$(nproc)" \
    && cmake --install /tmp/Pangolin-0.9.3/build \
    && ldconfig \
    && rm -rf /tmp/Pangolin-0.9.3 /tmp/Pangolin-0.9.3.zip

# Remaining ROS dependencies from package.xml alone (source is mounted later).
COPY package.xml /tmp/deps/lightning/package.xml
RUN apt-get update \
    && (rosdep init 2>/dev/null || true) \
    && rosdep update --rosdistro ${ROS_DISTRO} \
    && rosdep install -y --rosdistro ${ROS_DISTRO} --from-paths /tmp/deps --ignore-src \
    && rm -rf /var/lib/apt/lists/* /tmp/deps

# Entrypoint: source ROS 2 and (if built) the workspace, then run the command.
RUN printf '%s\n' \
      '#!/bin/bash' \
      'set -e' \
      'source "/opt/ros/${ROS_DISTRO}/setup.bash"' \
      '[ -f /ros2_map_ws/install/setup.bash ] && source /ros2_map_ws/install/setup.bash' \
      'exec "$@"' > /entrypoint.sh \
    && chmod 0755 /entrypoint.sh

USER ${USERNAME}

# rosdep's cache is per user; refresh it for the runtime user.
RUN rosdep update --rosdistro ${ROS_DISTRO}

# Coloured prompt; source ROS + the workspace (once built) in every shell.
RUN echo 'export PS1="\[\e[01;32m\]\u\[\e[0m\]\[\e[00;37m\]@\[\e[0m\]\[\e[01;36m\]\h\[\e[0m\]\[\e[00;37m\] \[\e[0m\]\[\e[01;35m\]\w\[\e[0m\]\[\e[01;37m\] $ \[\e[0m\]"' >> ~/.bashrc \
    && echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc \
    && echo '[ -f /ros2_map_ws/install/setup.bash ] && source /ros2_map_ws/install/setup.bash' >> ~/.bashrc

WORKDIR /ros2_map_ws

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
