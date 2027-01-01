# Where motor_node runs on a Mac: Ubuntu with ROS, CTRE's Phoenix 6, and what it
# takes to build motor_node and to make a CAN interface out of a serial stream.
FROM docker.io/library/ubuntu:26.04

ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8
ARG CTRE_YEAR=2026

RUN apt-get update \
 && apt-get install -y --no-install-recommends ca-certificates curl \
 && . /etc/os-release \
 && ROS_APT=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F tag_name | awk -F'"' '{print $4}') \
 && curl -fsSL -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT}/ros2-apt-source_${ROS_APT}.${VERSION_CODENAME}_all.deb" \
 && apt-get install -y /tmp/ros2-apt-source.deb && rm /tmp/ros2-apt-source.deb \
 && curl -fsSL -o /usr/share/keyrings/ctr-pubkey.gpg https://deb.ctr-electronics.com/ctr-pubkey.gpg \
 && curl -fsSL -o /etc/apt/sources.list.d/ctr${CTRE_YEAR}.list "https://deb.ctr-electronics.com/ctr${CTRE_YEAR}.list" \
 && apt-get update \
 && apt-get install -y --no-install-recommends \
      ros-lyrical-ros-base ros-lyrical-rmw-cyclonedds-cpp \
      ros-lyrical-zenoh-cpp-vendor python3-colcon-common-extensions \
      build-essential cmake ninja-build pkg-config \
      libeigen3-dev libyaml-cpp-dev libzstd-dev \
      phoenix6 can-utils iproute2 \
 && rm -rf /var/lib/apt/lists/*
