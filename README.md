# An automatic patrol robot based on ROS 2, Gazebo and navigation 2
## 1. Project description
After studying the project from Chapter 7 of the book "Hands-On ROS 2 for Robotics --Programming From Introduction to Practice",  I aim to implement the project in C++ instead of Python, as projects in C++ are more robust and comprehensive in practice.
## 2. Functions and Targets
- According to the yaml file (.../share/autopatrol_robot_cpp/config/waypoints.yaml), the robot will patrol along the waypoints from it, leave trails behind, take photos at some points and announce the points' names.
## 3. Requirements and Installation
- operating system: Lubuntu 22.04 or Ubuntu 22.04.
- ROS 2 version: Humble.
You need to install Gazebo, slam_toolbox, Navigation 2 etc. just like the book says.
## 4. Running the project
- Clone the whole src folder to your local workspace, then compile them.
- run the Gazebo framework and load the robot model: 
```
ros2 launch fishbot_description gazebo_sim.launch.py
```
- run navigation 2 and start Rviz tool, load the configuration file (.../share/fishbot_navigation2/config/nav2_autopatrol_view.rviz, you can probably load it into Rviz manually): 
```
ros2 launch fishbot_navigation2 navigation2.launch.py
```
- start Patrol, Speaker and recording-path node in a launch file:  
```
ros2 launch autopatrol_robot_cpp autopatrol.launch.py
```
