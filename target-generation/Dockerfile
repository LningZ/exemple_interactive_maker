FROM osrf/ros:humble-desktop-full

ARG DEBIAN_FRONTEND=noninteractive
ARG USER=user
ARG UID=1000
ARG GID=1000

RUN apt-get update && apt-get install -y \
    git \
    sudo \
    curl \
    wget \
    nano \
    vim \
    build-essential \
    cmake \
    python3-pip \
    python3-vcstool \
    python3-rosdep \
    python3-colcon-common-extensions \
    python3-argcomplete \
    libeigen3-dev \
    libasound2-dev \
    expect \
    mpg123 \
    qtbase5-dev \
    dbus-x11 \
    mesa-utils \
    libgl1-mesa-glx \
    libgl1-mesa-dri \
    ros-humble-xacro \
    ros-humble-tinyxml2-vendor \
    ros-humble-rviz2 \
    ros-humble-tf2-ros \
    ros-humble-tf2-geometry-msgs \
    ros-humble-geometry-msgs \
    ros-humble-visualization-msgs \
    ros-humble-interactive-markers \
    ros-humble-joint-state-publisher \
    ros-humble-joint-state-publisher-gui \
    ros-humble-robot-state-publisher \
    ros-humble-ros2-control \
    ros-humble-realtime-tools \
    ros-humble-control-toolbox \
    ros-humble-ros2-controllers \
    ros-humble-test-msgs \
    ros-humble-moveit \
    ros-humble-moveit-servo \
    ros-humble-moveit-ros-control-interface \
    ros-humble-warehouse-ros-sqlite \
    ros-humble-ign-ros2-control \
    ros-humble-plotjuggler-ros \
    ros-humble-pinocchio \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir \
    flask \
    flask-ask-sdk \
    ask-sdk

RUN groupadd --gid ${GID} ${USER} \
    && useradd --uid ${UID} --gid ${GID} -m ${USER} \
    && echo "${USER} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USER}

RUN echo "@realtime soft rtprio 99" >> /etc/security/limits.conf && \
    echo "@realtime soft priority 99" >> /etc/security/limits.conf && \
    echo "@realtime soft memlock unlimited" >> /etc/security/limits.conf && \
    echo "@realtime hard rtprio 99" >> /etc/security/limits.conf && \
    echo "@realtime hard priority 99" >> /etc/security/limits.conf && \
    echo "@realtime hard memlock unlimited" >> /etc/security/limits.conf

RUN echo "source /opt/ros/humble/setup.bash" >> /home/${USER}/.bashrc && \
    echo "export RCUTILS_COLORIZED_OUTPUT=1" >> /home/${USER}/.bashrc && \
    echo "export ROS_DOMAIN_ID=0" >> /home/${USER}/.bashrc

WORKDIR /workspace/target-generation

USER ${USER}

CMD ["/bin/bash"]
