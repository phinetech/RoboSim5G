#!/bin/bash
# Rebuild the Gazebo gNB / UE plugins (phine-plugins/) from source and install the
# resulting binaries into the simulation image sources (demo_containerized) and
# the host demo (demo), where they are committed as prebuilt .so files.
#
# The plugins are compiled inside the `simulation` image (ROS 2 Humble +
# Gazebo Fortress toolchain), so build that image first (./build_images.sh).
# Usage: ./build_plugins.sh [image]      (default image: simulation)
set -euo pipefail

IMAGE=${1:-simulation}
REPO_ROOT=$(cd "$(dirname "$0")/.." && pwd)

docker run --rm -v "$REPO_ROOT/phine-plugins:/ws" -w /ws -e HOST_UID="$(id -u)" -e HOST_GID="$(id -g)" "$IMAGE" \
    bash -c 'source /opt/ros/humble/setup.bash \
        && rm -rf build install log \
        && colcon build --event-handlers console_direct+ \
        && (cd build/phine_plugins && ctest --output-on-failure); \
        rc=$?; chown -R "$HOST_UID:$HOST_GID" /ws; exit $rc'

for dest in \
    "$REPO_ROOT/demo_containerized/images/simulation/gazebo_launch/src/ign_turtlebot/phine_plugins" \
    "$REPO_ROOT/demo/gazebo_launch/src/ign_turtlebot/phine_plugins"; do
    cp "$REPO_ROOT/phine-plugins/build/phine_plugins/libgNB_plugin.so" \
       "$REPO_ROOT/phine-plugins/build/phine_plugins/libUE_plugin.so" "$dest/"
done

echo "Plugins rebuilt and copied. Rebuild the simulation image to ship them: ./build_images.sh"
