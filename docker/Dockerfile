FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
ENV TZ=Etc/UTC

# Basic tools
RUN apt-get update && apt-get install -y \
    locales \
    curl \
    gnupg2 \
    lsb-release \
    software-properties-common \
    build-essential \
    git \
    vim \
    wget \
    sudo \
    bash-completion \
    python3-pip \
    python3-argcomplete \
    && rm -rf /var/lib/apt/lists/*

# Locale
RUN locale-gen en_US en_US.UTF-8
ENV LANG=en_US.UTF-8
ENV LC_ALL=en_US.UTF-8

# Enable universe
RUN add-apt-repository universe

# ROS 2 apt source
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg && \
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" \
    > /etc/apt/sources.list.d/ros2.list

# Gazebo apt source
RUN wget https://packages.osrfoundation.org/gazebo.gpg -O /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg && \
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable noble main" \
    > /etc/apt/sources.list.d/gazebo-stable.list

# Install ROS 2 Jazzy + Gazebo Harmonic + colcon + rosbridge
RUN apt-get update && apt-get install -y \
    ros-jazzy-desktop \
    ros-jazzy-ros-gz \
    gz-harmonic \
    python3-colcon-common-extensions \
    ros-jazzy-rosbridge-suite \
    ros-jazzy-tf2-web-republisher \
    && rm -rf /var/lib/apt/lists/*

# Python tooling
RUN python3 -m pip install --break-system-packages \
    vcstool \
    rosdep

# rosdep init
RUN rosdep init || true

# Runtime dirs
RUN mkdir -p /tmp/runtime-root && chmod 700 /tmp/runtime-root

# Shell setup
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc

WORKDIR /workspaces/robot-localisation

CMD ["/bin/bash"]
