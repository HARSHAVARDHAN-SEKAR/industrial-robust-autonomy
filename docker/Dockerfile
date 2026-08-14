# Copyright 2026 Harshavardhan Sekar. Apache-2.0
#
# Build environment for the Industrial Robust SLAM & Coverage Autonomy Platform.
#
# This image deliberately installs DEPENDENCIES ONLY and does not pre-build the
# workspace: the intended workflow is to exec into the container, run
# `colcon build` yourself, source the overlay, and launch manually. That keeps
# the edit-build-run loop fast and makes build errors visible instead of baked
# into an image layer.

FROM ros:humble-ros-base

LABEL org.opencontainers.image.title="industrial-robust-autonomy"
LABEL org.opencontainers.image.description="ROS 2 robust SLAM, localization health supervision and coverage autonomy for cleaning and agricultural robots"
LABEL org.opencontainers.image.source="https://github.com/HARSHAVARDHAN-SEKAR/industrial-robust-autonomy"
LABEL org.opencontainers.image.licenses="Apache-2.0"

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble

# Build tooling, the handful of ROS packages the stack actually depends on,
# and the Python bits the benchmark uses.
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      cmake \
      git \
      nano \
      less \
      python3-pip \
      python3-colcon-common-extensions \
      python3-rosdep \
      python3-numpy \
      python3-matplotlib \
      libeigen3-dev \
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
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws

# Copy the sources in so the image is self-contained. When you mount the repo
# with -v the mount simply shadows this copy.
COPY . /ws

# Convenience: every interactive shell already has ROS (and the overlay, if it
# has been built) sourced.
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc && \
    echo "if [ -f /ws/install/setup.bash ]; then source /ws/install/setup.bash; fi" \
      >> /root/.bashrc && \
    echo "cd /ws" >> /root/.bashrc

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
