# Basic Mobile Robot

Tutorial on How to Create a Simulated Mobile Robot in ROS 2 Using URDF.

Compatible with Ubuntu 22.04, ROS2 Humble Hawksbill and Gazebo Fortress.

## Development Software Installation

    sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-turtlebot3* ros-humble-nav2-simple-commander ros-humble-slam-toolbox ros-humble-joint-state-publisher-gui ros-humble-xacro ros-foxy-tf2-tools

## Test

    ros2 launch nav2_bringup tb3_simulation_launch.py slam:=True

## Build

    colcon build --packages-select basic_mobile_robot

## Launch

### Terminal 1 - Robot

    ros2 launch basic_mobile_robot basic_mobile_robot_v1.launch.py 

### Terminal 1 - Viewer

    ros2 run tf2_tools view_frames.py
