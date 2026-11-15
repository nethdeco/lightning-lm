FROM ros:humble-perception

LABEL maintainer="pengfei.guo2001@gmail.com"
LABEL description="A docker for lightning-lm"

# Non-root user; pass the host user at build time:
#   docker build -t lighting_lm_image \
#     --build-arg USERNAME=$(whoami) --build-arg USER_UID=$(id -u) --build-arg USER_GID=$(id -g) .
ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=1000

# Environment variables
ENV USERNAME=${USERNAME} \
    ROS_WS=/home/${USERNAME}/ros2_ws

RUN printf "deb https://mirrors.ustc.edu.cn/ubuntu/ jammy main restricted universe multiverse\n\
deb-src https://mirrors.ustc.edu.cn/ubuntu/ jammy main restricted universe multiverse\n\
deb https://mirrors.ustc.edu.cn/ubuntu/ jammy-updates main restricted universe multiverse\n\
deb-src https://mirrors.ustc.edu.cn/ubuntu/ jammy-updates main restricted universe multiverse\n\
deb https://mirrors.ustc.edu.cn/ubuntu/ jammy-backports main restricted universe multiverse\n\
deb-src https://mirrors.ustc.edu.cn/ubuntu/ jammy-backports main restricted universe multiverse\n\
deb https://mirrors.ustc.edu.cn/ubuntu/ jammy-security main restricted universe multiverse\n\
deb-src https://mirrors.ustc.edu.cn/ubuntu/ jammy-security main restricted universe multiverse\n\
deb http://archive.canonical.com/ubuntu/ jammy partner\n\
deb-src http://archive.canonical.com/ubuntu/ jammy partner\n" > /etc/apt/sources.list && \
    \
    # Update from the new mirror
    apt-get update && \
    rm -rf /var/lib/apt/lists/*

RUN apt update && apt install -y \
    cmake \
    make \
    g++ \
    gcc \
    libssl-dev \
    libboost-all-dev \
    libboost-dev \
    libeigen3-dev \
    libpcl-dev \
    libgoogle-glog-dev \
    libopencv-dev \
    libyaml-cpp-dev \
    libgflags-dev \
    pcl-tools \
    liboctomap-dev \
    libassimp-dev \
    liburdfdom-dev \
    libepoxy-dev \
    doxygen \
    python3-pip \
    python3-wheel \
    python3-setuptools \
    ros-${ROS_DISTRO}-pcl-conversions \
    ros-${ROS_DISTRO}-pcl-ros \
    ros-${ROS_DISTRO}-octomap \
    ros-${ROS_DISTRO}-pinocchio \
    zip \
    sudo \
    tmux \
    net-tools \
    && rm -rf /var/lib/apt/lists/*

# Install hpp-fcl
WORKDIR /tmp
RUN git clone --recurse-submodules https://github.com/leggedrobotics/hpp-fcl.git && \
    cd hpp-fcl && \
    mkdir build && cd build && \
    cmake .. \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DBUILD_WITH_COLLISION_SUPPORT=ON \
        -DBUILD_PYTHON_INTERFACE=OFF && \
    make && \
    make install && \
    cd / && \
    rm -rf /tmp/hpp-fcl

# Install Pangolin
WORKDIR /tmp

RUN git clone --recurse-submodules https://github.com/stevenlovegrove/Pangolin.git && \
    cd Pangolin && \
    mkdir build && cd build && \
    cmake .. \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DBUILD_WITH_COLLISION_SUPPORT=ON \
        -DBUILD_PYTHON_INTERFACE=OFF && \
    make && \
    make install && \
    cd / && \
    rm -rf /tmp/Pangolin

# Create the non-root user with passwordless sudo.
# If USER_UID is already taken by another user, remove that user; reuse an existing USER_GID group.
RUN if existing="$(getent passwd "${USER_UID}" | cut -d: -f1)" && [ -n "${existing}" ]; then \
      userdel -r "${existing}" 2>/dev/null || userdel "${existing}"; \
    fi && \
    if ! getent group "${USER_GID}" >/dev/null; then \
      groupadd --gid "${USER_GID}" "${USERNAME}"; \
    fi && \
    useradd --uid "${USER_UID}" --gid "${USER_GID}" -m -s /bin/bash "${USERNAME}" && \
    echo "${USERNAME} ALL=(root) NOPASSWD:ALL" > "/etc/sudoers.d/${USERNAME}" && \
    chmod 0440 "/etc/sudoers.d/${USERNAME}" && \
    mkdir -p "${ROS_WS}/src" && \
    chown -R "${USER_UID}:${USER_GID}" "${ROS_WS}"

# Dependencies only: lightning-lm is not built into the image. docker/container_run.sh
# mounts the local source at ${ROS_WS}/src/lightning-lm; build it in the container.
USER ${USERNAME}
WORKDIR ${ROS_WS}

# Source ROS and, once built, the workspace in every shell
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc && \
    echo "[ -f ${ROS_WS}/install/setup.bash ] && source ${ROS_WS}/install/setup.bash" >> ~/.bashrc
