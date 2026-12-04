# ROS 2 Humble algorithm image for Ubuntu 24.04 hosts (Player stays on the host).
# Override with e.g. dockerproxy.net/library/ros:humble when Docker Hub is unreachable.
ARG BASE_IMAGE=ros:humble
FROM ${BASE_IMAGE}

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    ROS_DISTRO=humble \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    git \
    python3-colcon-common-extensions \
    python3-pip \
    python3-numpy \
    python3-opencv \
    python3-pil \
    python3-pytest \
    python3-yaml \
    libopencv-dev \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-message-filters \
    ros-humble-tf2-ros \
    ros-humble-tf2-geometry-msgs \
    ros-humble-tf2-msgs \
    ros-humble-diagnostic-msgs \
    ros-humble-nav2-bringup \
    ros-humble-nav2-common \
    ros-humble-nav2-lifecycle-manager \
    ros-humble-nav2-map-server \
    ros-humble-nav2-rviz-plugins \
    ros-humble-nav2-msgs \
    ros-humble-rviz2 \
    ros-humble-pinocchio \
    ros-humble-pybind11-vendor \
    && rm -rf /var/lib/apt/lists/*

COPY entrypoint.sh /usr/local/bin/x02-humble-entrypoint
RUN chmod +x /usr/local/bin/x02-humble-entrypoint

ENTRYPOINT ["/usr/local/bin/x02-humble-entrypoint"]
CMD ["bash"]
