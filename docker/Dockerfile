# Copyright 2026 Harshavardhan Sekar. Apache-2.0
#
# Build environment for the Industrial Robust SLAM & Coverage Autonomy Platform.
#
# This image installs DEPENDENCIES ONLY and deliberately does not pre-build the
# workspace. The intended workflow is: exec into the container, run
# `colcon build` yourself, source the overlay, launch manually. That keeps the
# edit-build-run loop fast and keeps build errors visible instead of baked into
# an image layer.
#
#   docker build -t industrial-robust-autonomy:latest -f docker/Dockerfile .
#   docker run --rm -it --network host --ipc host -v "$PWD":/ws -w /ws \
#       industrial-robust-autonomy:latest bash

FROM ros:humble-ros-base

LABEL org.opencontainers.image.title="industrial-robust-autonomy"
LABEL org.opencontainers.image.description="ROS 2 robust SLAM, localization health supervision and coverage autonomy for cleaning and agricultural robots"
LABEL org.opencontainers.image.source="https://github.com/HARSHAVARDHAN-SEKAR/industrial-robust-autonomy"
LABEL org.opencontainers.image.licenses="Apache-2.0"

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble

# ---------------------------------------------------------------------------
# Build tooling, the ROS packages the stack actually depends on, and the
# Python bits the benchmark uses.
# ---------------------------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      cmake \
      git \
      nano \
      less \
      wget \
      gnupg2 \
      lsb-release \
      software-properties-common \
      python3-pip \
      python3-colcon-common-extensions \
      python3-rosdep \
      python3-numpy \
      python3-matplotlib \
      libeigen3-dev \
      libboost-all-dev \
      libtbb-dev \
      ros-${ROS_DISTRO}-xacro \
      ros-${ROS_DISTRO}-robot-state-publisher \
      ros-${ROS_DISTRO}-joint-state-publisher \
      ros-${ROS_DISTRO}-tf2 \
      ros-${ROS_DISTRO}-tf2-ros \
      ros-${ROS_DISTRO}-tf2-geometry-msgs \
      ros-${ROS_DISTRO}-rviz2 \
      ros-${ROS_DISTRO}-rqt-graph \
      ros-${ROS_DISTRO}-rqt-plot \
      ros-${ROS_DISTRO}-rosbag2 \
      ros-${ROS_DISTRO}-rosbag2-storage-default-plugins \
      ros-${ROS_DISTRO}-ament-cmake-gtest \
    && rm -rf /var/lib/apt/lists/*

# ---------------------------------------------------------------------------
# GTSAM, for the iSAM2 pose-graph back end.
#
# Built from source and pinned, because the Ubuntu 22.04 package is older than
# the ISAM2 API used here. ira_slam detects GTSAM with find_package(... QUIET)
# and falls back to its own Gauss-Newton optimiser when it is absent, so this
# stage can be removed and the workspace will still build and run.
#
# GTSAM_USE_SYSTEM_EIGEN is ON so GTSAM and the rest of the stack share one
# Eigen; mixing two copies is a classic source of ABI crashes.
# ---------------------------------------------------------------------------
ARG GTSAM_VERSION=4.2.2
ARG BUILD_GTSAM=true
RUN if [ "$BUILD_GTSAM" = "true" ]; then \
      git clone --depth 1 --branch ${GTSAM_VERSION} \
        https://github.com/borglab/gtsam.git /tmp/gtsam && \
      cmake -S /tmp/gtsam -B /tmp/gtsam/build \
        -DCMAKE_BUILD_TYPE=Release \
        -DGTSAM_USE_SYSTEM_EIGEN=ON \
        -DGTSAM_BUILD_TESTS=OFF \
        -DGTSAM_BUILD_UNSTABLE=OFF \
        -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
        -DGTSAM_BUILD_PYTHON=OFF \
        -DGTSAM_WITH_TBB=OFF \
        -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF \
        -DCMAKE_INSTALL_PREFIX=/usr/local && \
      cmake --build /tmp/gtsam/build --target install -j"$(nproc)" && \
      ldconfig && \
      rm -rf /tmp/gtsam ; \
    else \
      echo "skipping GTSAM; ira_slam will use its built-in optimiser" ; \
    fi

# ---------------------------------------------------------------------------
# Gazebo (gz-sim Fortress) and the ros_gz bridge, for Profile A and B worlds.
# Optional in the same sense: nothing outside ira_gazebo needs it.
# ---------------------------------------------------------------------------
ARG INSTALL_GAZEBO=true
RUN if [ "$INSTALL_GAZEBO" = "true" ]; then \
      apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-ros-gz-sim \
        ros-${ROS_DISTRO}-ros-gz-bridge \
        ros-${ROS_DISTRO}-ros-gz-interfaces \
      && rm -rf /var/lib/apt/lists/* ; \
    else \
      echo "skipping Gazebo" ; \
    fi

# ---------------------------------------------------------------------------
# Isaac Sim.
#
# The Isaac Sim application is NOT installed here: it is a multi-gigabyte RTX
# application that runs on the host under its own Python interpreter. Only the
# USD runtime is installed, which is all sdf_to_usd.py needs to regenerate the
# USD stages and all isaac_sim_app.py --self-check needs to validate them.
#
# Isaac itself talks to this container over the ROS 2 DDS network, so set the
# same ROS_DOMAIN_ID in both. See docs/simulators.md.
# ---------------------------------------------------------------------------
ARG INSTALL_USD=true
RUN if [ "$INSTALL_USD" = "true" ]; then \
      pip3 install --no-cache-dir "usd-core>=23.11" || \
      echo "usd-core unavailable; the SDF->USD converter will not run here" ; \
    else \
      echo "skipping the USD runtime" ; \
    fi

# ---------------------------------------------------------------------------
# CARLA.
#
# The CARLA *server* is a multi-gigabyte GPU application and is NOT installed
# here: it runs on the host (or another machine) and this container talks to it
# over the network. Only the Python client API is installed, which is all
# ira_carla needs to drive weather. See docs/simulators.md.
# ---------------------------------------------------------------------------
ARG INSTALL_CARLA_CLIENT=true
RUN if [ "$INSTALL_CARLA_CLIENT" = "true" ]; then \
      pip3 install --no-cache-dir "carla==0.9.15" || \
      echo "CARLA client wheel unavailable for this Python; ira_carla will run in announce-only mode" ; \
    else \
      echo "skipping the CARLA client" ; \
    fi

WORKDIR /ws

# Copy the sources so the image is self-contained. Mounting the repo with
# -v simply shadows this copy.
COPY . /ws

# Every interactive shell gets ROS, and the overlay once it has been built.
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc && \
    echo "if [ -f /ws/install/setup.bash ]; then source /ws/install/setup.bash; fi" \
      >> /root/.bashrc && \
    echo "cd /ws" >> /root/.bashrc

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
