FROM ros:jazzy

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# Install ROS 2 visualization, URDF publisher, pyserial, and test dependencies
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-rviz2 \
    python3-pytest \
    python3-pyqt5 \
    python3-serial \
    libxcb-xinerama0 \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/leverforce_ws
COPY src/ ./src/

# Build custom interfaces and leverforce_ros2 package
RUN source /opt/ros/jazzy/setup.bash \
    && colcon build --symlink-install

# Auto-source ROS 2 and workspace for interactive shells
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc \
    && echo "source /opt/leverforce_ws/install/setup.bash" >> /root/.bashrc

ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/jazzy/setup.bash && source /opt/leverforce_ws/install/setup.bash && exec \"$@\"", "--"]
CMD ["ros2", "launch", "leverforce_ros2", "leverforce_sim.launch.py", "use_rviz:=false", "use_gui:=false"]
