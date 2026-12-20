ARG DOCKER_ROS_DISTRO=jazzy

FROM ros:${DOCKER_ROS_DISTRO}-ros-base AS final

# Build arguments
ARG DOCKER_ROS_DISTRO=jazzy
ARG ROBOT_BASE=4wd
ARG LASER_SENSOR=c1
ARG DEPTH_SENSOR=astra
ARG USERNAME=ros
ARG WORKSPACE=/home/ros/tthrobot_ws
ARG HOST_UID=1000
ARG HOST_GID=1000

# Set environment variables
ENV DEBIAN_FRONTEND=noninteractive \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    WORKSPACE=${WORKSPACE}

# Use bash as the default shell
SHELL ["/bin/bash", "-c"]

# Install base build tools, serial support, Foxglove Bridge, and Astra Pro dependencies
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    git \
    sudo \
    udev \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-pip \
    python3-serial \
    lsb-release \
    curl \
    wget \
    libgflags-dev \
    libgoogle-glog-dev \
    libusb-1.0-0-dev \
    libeigen3-dev \
    libuvc-dev \
    libmagic-dev \
    libopenni2-dev \
    ros-${DOCKER_ROS_DISTRO}-foxglove-bridge \
    && rm -rf /var/lib/apt/lists/* \
    && (rosdep init || true)

# Try installing STVL binary package for Jazzy (falls back to source clone below if unavailable)
RUN apt-get update && \
    (apt-get install -y --no-install-recommends ros-${DOCKER_ROS_DISTRO}-spatio-temporal-voxel-layer || true) && \
    rm -rf /var/lib/apt/lists/*

# Copy and configure entrypoint before leaving root user
COPY --chmod=755 docker/entrypoint.sh /entrypoint.sh

# Remap existing user to match host UID/GID and grant sudo privileges
RUN (id -u ubuntu >/dev/null 2>&1 && userdel -r ubuntu || true) \
    && (getent group ubuntu >/dev/null 2>&1 && groupdel ubuntu || true) \
    && (if ! id -u ${USERNAME} >/dev/null 2>&1; then \
            groupadd --gid ${HOST_GID} ${USERNAME} 2>/dev/null || true; \
            useradd -m -u ${HOST_UID} -g ${HOST_GID} -s /bin/bash ${USERNAME}; \
        else \
            groupmod --gid ${HOST_GID} ${USERNAME} 2>/dev/null || true; \
            usermod --uid ${HOST_UID} --gid ${HOST_GID} ${USERNAME} 2>/dev/null || true; \
        fi) \
    && echo ${USERNAME} ALL=\(root\) NOPASSWD:ALL > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME} \
    && chown -R ${HOST_UID}:${HOST_GID} /home/${USERNAME}

# Switch to ros user and create the workspace
USER ${USERNAME}
RUN mkdir -p ${WORKSPACE}/src
WORKDIR ${WORKSPACE}

# Copy source code into workspace
COPY --chown=${USERNAME}:${USERNAME} . ${WORKSPACE}/src/tthrobot

# Fallback: clone STVL from source if apt binary was unavailable
RUN if [ ! -d "/opt/ros/${DOCKER_ROS_DISTRO}/share/spatio_temporal_voxel_layer" ]; then \
        git clone --depth 1 -b jazzy-devel https://github.com/SteveMacenski/spatio_temporal_voxel_layer.git ${WORKSPACE}/src/spatio_temporal_voxel_layer; \
    fi

# Install hardware sensor drivers (4WD + Slamtec SLLidar C1)
RUN source /opt/ros/${DOCKER_ROS_DISTRO}/setup.bash && \
    sudo apt-get update && \
    bash ${WORKSPACE}/src/tthrobot/install.bash \
        ${ROBOT_BASE:+--base ${ROBOT_BASE}} \
        ${LASER_SENSOR:+--laser ${LASER_SENSOR}} \
        --exclude-udev \
        --workspace ${WORKSPACE} && \
    sudo rm -rf /var/lib/apt/lists/*

# Update rosdep and install dependencies
RUN sudo apt-get update && \
    rosdep update --rosdistro=${DOCKER_ROS_DISTRO} && \
    rosdep install \
        --rosdistro=${DOCKER_ROS_DISTRO} \
        --from-paths src \
        -iry \
        --os=ubuntu:$(lsb_release --codename | cut -f2) && \
    sudo rm -rf /var/lib/apt/lists/*

# Build the workspace
RUN source /opt/ros/${DOCKER_ROS_DISTRO}/setup.bash && colcon build

ENTRYPOINT ["/entrypoint.sh"]
CMD ["/bin/bash"]
