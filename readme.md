# Simulation of a Waypoint Following Drone

This program simulates a drone that can follow a given waypoint.
It uses ROS2 Humble running as a Offboard Controller to send the position information to PX4.

The program executes the waypoint in sequence and then calls the return-to-launch function of the PX4.

![Drone Companion](assets/drone_companion.png)

## Installation Guide

Ensure ROS2 Humble, QGroundControl is installed on your machine.

Clone this repository
```
git clone https://github.com/milusions/ros2-px4-drone-waypoint-follower
```

Install microDDS for ROS2 Communication
```
sudo snap install micro-xrce-dds-agent --edge # Installing micro dds for communication between PX4 and ROS
```

Clone PX4-Autopilot
```
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
```

Clone the PX4_msgs package for the px4 message type for ros topics
```
mkdir -p ./px4_ws/src

cd ./px4_ws/src
git clone https://github.com/PX4/px4_msgs.git
```

Build the px4_msgs package using colcon
```
cd ..
source /opt/ros/humble/setup.bash                 
colcon build --packages-select px4_msgs
```


## Running the simulation

Open 3 terminals.

Run the microDDS on terminal 1.
```
micro-xrce-dds-agent udp4 --port 8888 # Running micro dds
```

Run the px4_sitl on terminal 2.
```
cd ./PX4-Autopilot
make px4_sitl gz_x500_depth
```

Once gazebo is loaded, open the QGroundControl.
In the QGroundControl, go to Vehicle Setup -> Parameters.
Set the MPC_XY_VEL_MAX = 10 km/h.

Run the ROS2 node on terminal 3
```
colcon build --packages-select drone_companion_controller
source ./install/setup.bash
ros2 run drone_companion_controller drone_companion
```

