#!/bin/bash
# ROS2 Packages
if [ -x "$(command -v ./ros2/src/livox_ros_driver2/build.sh)" ]; then
    ./ros2/src/livox_ros_driver2/build.sh humble
else
    echo "[livox_ros_driver2/build.sh] not found"
    exit 1
fi

cd ./ros2
source install/setup.bash
colcon build --symlink-install --parallel-workers 4 --packages-skip livox_gazebo_ros2_gpu_simulation
source install/setup.bash
