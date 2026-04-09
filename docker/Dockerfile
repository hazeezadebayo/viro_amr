FROM ros:humble

# Prevent interactive prompts
ENV DEBIAN_FRONTEND=noninteractive

# Layer 1: System Mirrors (Optional but helps in some networks)
# RUN sed -i 's/archive.ubuntu.com/mirrors.ustc.edu.cn/g' /etc/apt/sources.list && \
#     sed -i 's/security.ubuntu.com/mirrors.ustc.edu.cn/g' /etc/apt/sources.list

# Layer 2: Core System Dependencies (Rarely changes)
RUN apt-get update && apt-get install -y \
    build-essential \
    cmake \
    git \
    python3-pip \
    libceres-dev \
    liblua5.3-dev \
    libsuitesparse-dev \
    libfreeimage-dev \
    && rm -rf /var/lib/apt/lists/*

# Layer 3: ROS2 Navigation & Core Packages (Rarely changes)
RUN apt-get update && apt-get install -y \
    ros-humble-desktop \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-turtlebot3-msgs \
    ros-humble-turtlebot3-navigation2 \
    ros-humble-robot-localization \
    ros-humble-twist-mux \
    && rm -rf /var/lib/apt/lists/*

# Layer 4: Ignition Gazebo & Integration Packages
RUN apt-get update && apt-get install -y \
    ros-humble-ros-ign-gazebo \
    ros-humble-ros-ign-bridge \
    ros-humble-ros-ign-interfaces \
    ros-humble-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*

# Layer 5: Robot & Parameter Libraries
RUN apt-get update && apt-get install -y \
    ros-humble-generate-parameter-library \
    ros-humble-generate-parameter-library-py \
    ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher \
    ros-humble-xacro \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    && rm -rf /var/lib/apt/lists/*

# Layer 6: Application-Specific Tools (SLAM, Coverage Planner, Teleop)
RUN apt-get update && apt-get install -y \
    ruby-full \
    ros-humble-cartographer \
    ros-humble-cartographer-ros \
    ros-humble-teleop-twist-keyboard \
    ros-humble-behaviortree-cpp \
    && rm -rf /var/lib/apt/lists/*

# Layer 7: Python Dependencies (Cached separately)
COPY docker/requirements.txt /tmp/requirements.txt

# Layer 8: 
RUN --mount=type=cache,target=/root/.cache/pip \
    pip3 install --default-timeout=100 -r /tmp/requirements.txt

# Final Setup
WORKDIR /home/viro_ws
ENV TURTLEBOT3_MODEL=burger

# Automatically source ROS2 and Workspace for every shell entry
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc && \
    echo "if [ -f /home/viro_ws/install/setup.bash ]; then source /home/viro_ws/install/setup.bash; fi" >> /root/.bashrc

# Copy entrypoint
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
