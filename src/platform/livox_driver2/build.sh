#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
set -u
JOBS="${BUILD_JOBS:-2}"
SDK="$HERE/install/sdk"
mkdir -p "$HERE/log" "$HERE/build" "$HERE/install"
exec > >(tee "$HERE/log/build-console.log") 2>&1

cmake -S "$HERE/vendor/Livox-SDK2" -B "$HERE/build/sdk" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$SDK"
cmake --build "$HERE/build/sdk" \
    --target livox_lidar_sdk_shared livox_lidar_sdk_static -j "$JOBS"
cmake --install "$HERE/build/sdk"

# Upstream build.sh deletes the workspace build/install directories. Select
# its ROS 2 manifest here instead, then use an incremental colcon build.
cp "$HERE/src/livox_ros_driver2/package_ROS2.xml" \
    "$HERE/src/livox_ros_driver2/package.xml"
export CMAKE_BUILD_PARALLEL_LEVEL="$JOBS"
cd "$HERE"
colcon --log-base "$HERE/log/colcon" build \
    --base-paths "$HERE/src" --packages-select livox_ros_driver2 \
    --build-base "$HERE/build/ros" --install-base "$HERE/install/ros" \
    --symlink-install --executor sequential \
    --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble \
    -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    -DLIVOX_LIDAR_SDK_LIBRARY="$SDK/lib/liblivox_lidar_sdk_shared.so" \
    -DLIVOX_LIDAR_SDK_INCLUDE_DIR="$SDK/include" \
    -DCMAKE_INSTALL_RPATH="$SDK/lib"
