# ROS 2 Jazzy with Nav2, MoveIt 2 and ros2_control, the tools to build and debug, and a desktop for the browser.
# The base image exists for amd64 and arm64, so the container runs without emulation on both. It is Docker's official ros
# image, from a mirror that can be fetched from more often than Docker Hub.
FROM public.ecr.aws/docker/library/ros:jazzy-ros-base-noble

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      build-essential ccache clang-format clang-tidy cmake gdb git git-lfs ninja-build python3-colcon-common-extensions \
      python3-colcon-mixin python3-pip python3-rosdep python3-vcstool python3-venv \
      bash-completion curl htop iputils-ping less nano sudo tmux tree unzip vim wget \
      libgl1-mesa-dri mesa-utils novnc openbox websockify x11-utils x11vnc xvfb \
      python3-numpy python3-opencv python3-scipy python3-transforms3d \
 && rm -rf /var/lib/apt/lists/*

# What most mobile manipulators need. A package's own dependencies belong in its package.xml: post-create.sh installs them.
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      ros-jazzy-desktop ros-jazzy-rmw-cyclonedds-cpp \
      ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-robot-localization \
      ros-jazzy-moveit ros-jazzy-moveit-ros-perception ros-jazzy-moveit-servo ros-jazzy-moveit-setup-assistant \
      ros-jazzy-moveit-visual-tools ros-jazzy-warehouse-ros-sqlite ros-jazzy-trac-ik-kinematics-plugin \
      ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-joint-state-publisher-gui \
      ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
      ros-jazzy-teleop-twist-keyboard ros-jazzy-teleop-twist-joy ros-jazzy-joy ros-jazzy-twist-mux \
      ros-jazzy-pcl-ros ros-jazzy-pointcloud-to-laserscan ros-jazzy-octomap-server ros-jazzy-image-pipeline \
      ros-jazzy-vision-opencv ros-jazzy-imu-tools \
      ros-jazzy-tf2-tools ros-jazzy-tf-transformations ros-jazzy-diagnostic-aggregator ros-jazzy-plotjuggler-ros \
      ros-jazzy-rviz-visual-tools ros-jazzy-foxglove-bridge \
 && rm -rf /var/lib/apt/lists/*

# A user with the host user's ids (not root's), so that files in the mounted repository keep their owner.
ARG USER_UID=1000
ARG USER_GID=1000
RUN if id ubuntu > /dev/null 2>&1; then userdel --remove ubuntu 2> /dev/null; fi \
 && (getent group "$USER_GID" > /dev/null || groupadd --gid "$USER_GID" vscode) \
 && useradd --uid "$USER_UID" --gid "$USER_GID" --groups sudo,video,dialout,plugdev --shell /bin/bash --create-home vscode \
 && echo "vscode ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/vscode

COPY ros.sh /etc/profile.d/ros.sh
COPY novnc.sh /usr/local/bin/novnc
RUN chmod 0755 /usr/local/bin/novnc \
 && printf '\nsource /etc/profile.d/ros.sh\n' >> /etc/bash.bashrc

ENV ROS_WS=/workspace/ros2_ws \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    CCACHE_DIR=/home/vscode/.cache/ccache
USER vscode
WORKDIR /workspace
