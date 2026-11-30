# Fetch resolved-rate twist controller — ROS 1 Noetic

A simulation-oriented implementation for Ubuntu 20.04, Fetch Gazebo's `gazebo11`
branch, and the IRVL repo model.

#### Simulation Environment Setup ####

source /opt/ros/noetic/setup.bash
source ~/IRVL_ws_Official/devel/setup.bash
roslaunch fetch_test_arm_controller simulation.launch
roslaunch fetch_test_arm_controller control.launch
rosrun fetch_test_arm_controller activate.py

# Keyboard Control
rosrun fetch_test_arm_controller keyboard.py --frame base_link --linear #Number --angular #Number




#### Velocity Metrics ####

##How to adjust (you get the idea)::
roscd fetch_test_arm_controller
nano config/controller.yaml

##How to access velocity data::
# Linear Velocity Limit
rosparam get /twist_controller/linear_velocity_limit

# Angular Velocity Limit
rosparam get /twist_controller/angular_velocity_limit

# Requested velocity
rostopic echo /fetch_twist/command

# Limited target velocity
rostopic echo /twist_controller/target_twist

# Actual measured Cartesian velocity
rostopic echo /twist_controller/measured_twist

# RMS tracking errors
rostopic echo /fetch_velocity_metrics




#### Rate ####

# Operating frequency
rostopic hz --wall-time /fetch_twist/command

# Algorithm publication frequency
rostopic hz --wall-time /fetch_joint_velocity/command




#### Coordinate Frame Options ####

# Base frame
rosrun fetch_test_arm_controller keyboard.py --frame base_link
# End effector frame
rosrun fetch_test_arm_controller keyboard.py --frame gripper_link
# User defined frame
rosrun fetch_test_arm_controller keyboard.py --frame user_frame



## Source references

- https://github.com/fetchrobotics/robot_controllers/tree/ros1
- https://github.com/fetchrobotics/fetch_gazebo/tree/gazebo11
- https://github.com/IRVLUTD/fetch_ros_IRVL/tree/ros1

Created as a new implementation against the public Fetch interface. No upstream
controller source is copied. Change maintainer details in package.xml as needed.
