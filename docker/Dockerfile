FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
ENV TZ=Etc/UTC

# Basic tools
RUN apt-get update && apt-get install -y \
    locales curl gnupg2 lsb-release \
    software-properties-common build-essential \
    git vim wget sudo bash-completion \
    python3-pip python3-argcomplete \
    && rm -rf /var/lib/apt/lists/*

# Locale
RUN locale-gen en_US en_US.UTF-8
ENV LANG=en_US.UTF-8
ENV LC_ALL=en_US.UTF-8

# Enable universe repo
RUN add-apt-repository universe

# ROS 2 Jazzy apt source
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg && \
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
    http://packages.ros.org/ros2/ubuntu noble main" \
    > /etc/apt/sources.list.d/ros2.list

# ROS 2 Jazzy + rosbag2 full + rosbridge
RUN apt-get update && apt-get install -y \
    ros-jazzy-desktop \
    ros-jazzy-rosbag2 \
    ros-jazzy-rosbag2-storage-mcap \
    ros-jazzy-rosbag2-storage-sqlite3 \
    ros-jazzy-rosbridge-suite \
    ros-jazzy-tf2-web-republisher \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

# LIO-SAM build dependencies
RUN apt-get update && apt-get install -y \
    libpcl-dev libopencv-dev libboost-all-dev \
    libeigen3-dev cmake libtbb-dev \
    && rm -rf /var/lib/apt/lists/*

# GTSAM 4.2 from source
RUN git clone --depth 1 --branch 4.2.0 \
    https://github.com/borglab/gtsam.git /tmp/gtsam && \
    cmake -S /tmp/gtsam -B /tmp/gtsam/build \
      -DGTSAM_BUILD_TESTS=OFF \
      -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
      -DCMAKE_BUILD_TYPE=Release \
      -DGTSAM_USE_SYSTEM_EIGEN=ON \
      -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF && \
    cmake --build /tmp/gtsam/build --parallel 2 && \
    cmake --install /tmp/gtsam/build && \
    rm -rf /tmp/gtsam

# Register GTSAM shared library
RUN echo "/usr/local/lib" > /etc/ld.so.conf.d/gtsam.conf && ldconfig

# Python tools
RUN python3 -m pip install --break-system-packages \
    vcstool rosdep evo mcap

RUN rosdep init || true

RUN mkdir -p /tmp/runtime-root && chmod 700 /tmp/runtime-root

RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc

WORKDIR /workspaces/robot-localisation

CMD ["/bin/bash"]
