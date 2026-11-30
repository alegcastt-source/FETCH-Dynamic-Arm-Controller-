# Fetch Resolved-Rate Twist Controller — ROS 1 Noetic

A simulation-oriented implementation for Ubuntu 20.04, Fetch Gazebo's
`gazebo11` branch, and the IRVL repository model.

---

## 1. Simulation Environment Setup

### Terminal 1 — Launch Simulation

```bash
source /opt/ros/noetic/setup.bash
source ~/IRVL_ws_Official/devel/setup.bash
roslaunch fetch_test_arm_controller simulation.launch
```

### Terminal 2 — Launch Controller (if not already running)

```bash
source ~/IRVL_ws_Official/devel/setup.bash
roslaunch fetch_test_arm_controller control.launch
```

### Terminal 3 — Activate Controller

```bash
source ~/IRVL_ws_Official/devel/setup.bash
rosrun fetch_test_arm_controller activate.py
```

---

## 2. Keyboard Control

```bash
rosrun fetch_test_arm_controller keyboard.py --frame base_link --linear 0.02 --angular 0.10
```

---

## 3. Controller Configuration

### Adjust Controller Parameters

```bash
roscd fetch_test_arm_controller
nano config/controller.yaml
```

### Restart Controller After Configuration Changes

```bash
roslaunch fetch_test_arm_controller control.launch
```

---

## 4. Damping

### Damping Coefficient

```bash
rosparam get /twist_controller/damping
```

### Singularity Threshold

```bash
rosparam get /twist_controller/singularity_threshold
```

---

## 5. Velocity Limits

### Linear Velocity Limit

```bash
rosparam get /twist_controller/linear_velocity_limit
```

### Angular Velocity Limit

```bash
rosparam get /twist_controller/angular_velocity_limit
```

### Joint Velocity Limits

```bash
rosparam get /twist_controller/velocity_limits
```

---

## 6. Velocity Metrics

### Activate Live Error Metrics

```bash
rosrun fetch_test_arm_controller live_velocity_metrics.py
```

### Requested Cartesian Velocity

```bash
rostopic echo /fetch_twist/command
```

### Limited Target Velocity

```bash
rostopic echo /twist_controller/target_twist
```

### Actual Measured Cartesian Velocity

```bash
rostopic echo /twist_controller/measured_twist
```

### RMS Tracking Errors

```bash
rostopic echo /fetch_velocity_metrics
```

---

## 7. Control and Operating Rates

### Configured Operating Frequency

```bash
rosparam get /twist_controller/operating_rate
```

### Configured Algorithm Frequency

```bash
rosparam get /twist_controller/rate
```

### Monitor Operating Frequency

```bash
rostopic hz --wall-time /fetch_twist/command
```

### Monitor Algorithm Publication Frequency

```bash
rostopic hz --wall-time /fetch_joint_velocity/command
```

### Monitor Joint Feedback Frequency

```bash
rostopic hz --wall-time /joint_states
```

---

## 8. Coordinate Frame Options

### Base Frame

```bash
rosrun fetch_test_arm_controller keyboard.py --frame base_link
```

### End-Effector Frame

```bash
rosrun fetch_test_arm_controller keyboard.py --frame gripper_link
```

### User-Defined Frame

```bash
rosrun fetch_test_arm_controller keyboard.py --frame user_frame
```

### Adjust User-Defined Frame

```bash
roscd fetch_test_arm_controller
nano config/controller.yaml
```

---

## 9. Access Source Code

### Resolved-Rate Controller

```bash
roscd fetch_test_arm_controller
nano scripts/twist_controller.py
```

### Mathematical Algorithm Functions

```bash
roscd fetch_test_arm_controller
nano calculations/control_math.py
```

### Keyboard-to-Twist Component Mapping

```bash
roscd fetch_test_arm_controller
nano scripts/keyboard.py
```

### Velocity Error Metrics

```bash
roscd fetch_test_arm_controller
nano scripts/live_velocity_metrics.py
```

---

## 10. Deactivate Controller

```bash
rosrun fetch_test_arm_controller activate.py --stop
```

## Source references

- https://github.com/fetchrobotics/robot_controllers/tree/ros1
- https://github.com/fetchrobotics/fetch_gazebo/tree/gazebo11
- https://github.com/IRVLUTD/fetch_ros_IRVL/tree/ros1

Created as a new implementation against the public Fetch interface. No upstream
controller source is copied. Change maintainer details in package.xml as needed.
