#!/usr/bin/env bash
# Docker entrypoint：建置 catkin workspace 並啟動 shell

set -eo pipefail

source /opt/ros/noetic/setup.bash

# 掛載 workspace（從 volume 或 COPY）
if [ -d "/catkin_ws/src/shellbot_pkg" ]; then
    echo "[entrypoint] Found shellbot_pkg, building catkin workspace..."
    cd /catkin_ws
    catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release 2>&1 | tail -20
    source /catkin_ws/devel/setup.bash
    echo "[entrypoint] Build complete."
else
    echo "[entrypoint] No shellbot_pkg found in /catkin_ws/src"
    echo "[entrypoint] Mount your project with:"
    echo "  docker run -v \$(pwd)/shellbot_pkg:/catkin_ws/src/shellbot_pkg \\"
    echo "             -v \$(pwd)/nav_pkg:/catkin_ws/src/nav_pkg ..."
fi

exec "$@"
