# moon_star_ws

ROS2 Foxy + Gazebo 11 workspace. A differential-drive robot drives on a ship deck and draws a crescent and a star.

## Build
    cd ~/ros2_ws
    colcon build --symlink-install
    source install/setup.bash

## Run
    ros2 launch moon_star moon_star.launch.py
