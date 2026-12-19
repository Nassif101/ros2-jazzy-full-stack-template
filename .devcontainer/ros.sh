# Read by every shell in the container.
source /opt/ros/jazzy/setup.bash
[ -f "$ROS_WS/install/setup.bash" ] && source "$ROS_WS/install/setup.bash"

# cb [colcon's arguments]: builds the workspace and sources it. BUILD_TYPE=Debug cb builds for the debugger; with little
# memory, cb --parallel-workers 1. A --cmake-args of yours replaces the one here.
cb() {
  (cd "$ROS_WS" && CMAKE_CXX_COMPILER_LAUNCHER=ccache colcon build --symlink-install \
    --cmake-args "-DCMAKE_BUILD_TYPE=${BUILD_TYPE:-RelWithDebInfo}" "$@") &&
    source "$ROS_WS/install/setup.bash"
}
