#!/bin/bash

killall -9 ruby gz gz-server gz-sim px4

rm -rf ~/.gz/sim/*
rm -rf /tmp/gazebo*

gnome-terminal --tab -- bash -c "micro-xrce-dds-agent udp4 --port 8888; exec bash"

sleep 2

gnome-terminal --tab -- bash -c "cd ./PX4-Autopilot && make px4_sitl gz_x500_depth; exec bash"

gnome-terminal --tab -- bash -c "cd ./QGC.AppImage; exec bash"

source /opt/ros/humble/setup.bash

cd ./px4_ws

sudo colcon build --packages-select drone_companion_controller

source install/setup.bash

ros2 run drone_companion_controller drone_companion