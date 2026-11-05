#!/bin/bash
THISDIR=$(dirname "$(realpath "$0")")

IMAGE_NAME="armando_simulation_image"
IMAGE_ID=$(docker images -q "$IMAGE_NAME")
CNT_NAME="armando_simulation_cnt"

# 1. Correction of the DISPLAY variable for Wayland/X11 environments
if [[ "$DISPLAY" == *"wayland"* ]] || [[ -z "$DISPLAY" ]]; then
    export DISPLAY=":0"
fi

# 2. Conditional GPU management and graphics card permissions
GPU_FLAGS=""
if [ -d "/dev/dri" ]; then
    sudo chmod 666 /dev/dri/* 2>/dev/null
    GPU_FLAGS="--device=/dev/dri:/dev/dri --group-add video"
fi

# 3. Enabling X11 graphical permissions
xhost +local:root 2>/dev/null || xhost + 2>/dev/null

# Start the container with options required to run ROS2 and Gazebo with GUI
docker run --privileged --rm -it \
    --name="$CNT_NAME" \
    --net=host \
    --env="DISPLAY=$DISPLAY" \
    --env="QT_X11_NO_MITSHM=1" \
    --env="XDG_RUNTIME_DIR=/tmp/runtime-root" \
    $GPU_FLAGS \
    --device=/dev/video0:/dev/video0 \
    --volume="/tmp/.X11-unix:/tmp/.X11-unix:rw" \
    --volume="$THISDIR/../src:/root/ros2_ws/src:rw" \
    "${DOCKER_VOLUMES_ARGS[@]}" \
    --workdir "/root/ros2_ws" \
    "$IMAGE_NAME" \
    bash -lc "source /opt/ros/${ROS_DISTRO:-humble}/setup.bash && colcon build && source /root/ros2_ws/install/setup.bash && exec bash"

xhost -local:root 2>/dev/null
