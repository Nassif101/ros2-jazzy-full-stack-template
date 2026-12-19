#!/bin/bash
# After the container is made: fetches the sources that example.repos names, and what the packages depend on.
set -euo pipefail
cd "$(dirname "$0")/.."
sudo chown vscode: ros2_ws/build ros2_ws/install ros2_ws/log ~/.cache ~/.cache/ccache  # new volumes belong to root
vcs import --skip-existing ros2_ws/src < example.repos
sudo apt-get update
rosdep update
rosdep install --from-paths ros2_ws/src --ignore-src -y
