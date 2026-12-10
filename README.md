
# Fetch Dynamic Arm Controller

ROS 1 Noetic package for resolved-rate end-effector velocity control of the Fetch arm in Gazebo Classic. Send a Cartesian twist, select its coordinate frame, and monitor the resulting motion and velocity error.

The ROS package name is **`fetch_test_arm_controller`**. This repository contains that package, not a complete catkin workspace. It uses the IRVL Fetch robot model and Fetch's `robot_controllers` framework.

## Features

- Seven-joint arm control from `geometry_msgs/TwistStamped` commands.
- KDL geometric Jacobian and SVD-based damped pseudoinverse.
- Cartesian speed limits, joint velocity limits, position-limit margins, and command/feedback timeouts.
- Base, gripper, and user-defined command frames.
- Keyboard control and YAML/CSV trajectory playback.
- Live rolling RMS error, recorded CSV data, and offline metrics/plots.
- Independent joint-velocity watchdog in a C++ Gazebo controller plugin.

The Python node computes joint commands; the C++ plugin applies them through Fetch's controller manager. The torso and mobile base are not commanded by this package. This is a simulation controller: it does not implement collision avoidance, self-collision checking, or validated physical-robot operation.

## Contents

| Path | Purpose |
| --- | --- |
| `scripts/twist_controller.py` | Joint feedback, Jacobian, frame conversion, damping, and velocity commands |
| `scripts/joint_velocity_plugin.cpp` | Compiled Fetch joint-velocity plugin |
| `scripts/activate.py` | Activate/deactivate the plugin through Fetch's action-based controller manager |
| `scripts/keyboard.py` | Interactive twist commands |
| `scripts/trajectory.py` | YAML/CSV twist playback |
| `scripts/live_velocity_metrics.py` | Live five-second rolling RMS |
| `scripts/evaluate.py`, `scripts/report.py` | Record paired velocities and generate JSON/PNG reports |
| `scripts/run_evaluation.sh` | Run the sample motion in two command frames |
| `scripts/check_feedback_timing.py` | Measure joint-state arrival gaps over 15 wall-clock seconds |
| `calculations/` | Python math helpers and numerical tests |
| `config/` | Controller settings, plugin settings, and sample motion |
| `launch/` | Simulation and controller launch files |

## Requirements

The intended environment is **Ubuntu 20.04, ROS 1 Noetic, and Gazebo Classic 11**, including an Ubuntu 20.04 WSL installation with working GUI support. These instructions assume ROS Noetic and Gazebo are already installed. This is not a ROS 2 or modern `gz sim` package.

Required source repositories for the documented simulation:

- [IRVL Fetch ROS packages](https://github.com/IRVLUTD/fetch_ros_IRVL), branch `ros1`.
- [Fetch Gazebo](https://github.com/fetchrobotics/fetch_gazebo), branch `gazebo11`.

The package manifest declares the main ROS, KDL, NumPy, YAML, and Matplotlib dependencies. The standalone live metrics script also imports `std_msgs` (normally available with ROS Noetic, but not explicitly declared in this snapshot's manifest).

## Installation

### New workspace

Use this section for a fresh workspace. If these packages already exist in your workspace, skip their clone commands; do not create a second copy of the same ROS package inside `src/`.

```bash
source /opt/ros/noetic/setup.bash
mkdir -p ~/IRVL_ws_Official/src
cd ~/IRVL_ws_Official/src

git clone --branch ros1 https://github.com/IRVLUTD/fetch_ros_IRVL.git

git clone --branch gazebo11 https://github.com/fetchrobotics/fetch_gazebo.git

git clone https://github.com/alegcastt-source/FETCH-Dynamic-Arm-Controller-.git fetch_test_arm_controller
```

Access to the controller repository may require GitHub authentication. If using a downloaded ZIP, extract its package contents into `~/IRVL_ws_Official/src/fetch_test_arm_controller/`; `package.xml` should be directly inside that directory.

### Dependencies and build

If rosdep has never been initialized on this machine, run `sudo rosdep init` once. If its default sources file already exists, do not delete it or initialize again.

```bash
source /opt/ros/noetic/setup.bash
cd ~/IRVL_ws_Official
rosdep update --include-eol-distros
rosdep install --from-paths src --ignore-src --rosdistro noetic -y
catkin_make -j2
source devel/setup.bash
rospack find fetch_test_arm_controller
```

The last command should print the path to this package. If dependency installation or compilation fails, resolve that error before launching.

## Quick start

Start each long-running program in a separate WSL/Linux terminal. **Run both source commands in every new terminal.** Being inside the workspace directory does not load its environment.

### Terminal 1: Fetch simulation

```bash
source /opt/ros/noetic/setup.bash
source ~/IRVL_ws_Official/devel/setup.bash
roslaunch fetch_test_arm_controller simulation.launch
```

Wait for Fetch to spawn and finish its initial arm movement. Make sure Gazebo is unpaused and **Sim Time** advances. This launch includes `fetch_gazebo/simulation.launch`; it does not start the twist controller.

### Terminal 2: Cartesian controller

```bash
source /opt/ros/noetic/setup.bash
source ~/IRVL_ws_Official/devel/setup.bash
roslaunch fetch_test_arm_controller control.launch
```

This loads the controller/plugin parameters and starts `/twist_controller`. It does not activate the velocity plugin or start live metrics.

### Terminal 3: Activate and use keyboard control

```bash
source /opt/ros/noetic/setup.bash
source ~/IRVL_ws_Official/devel/setup.bash
rosrun fetch_test_arm_controller activate.py
```

Continue after the script reports `Velocity plugin running`:

```bash
rosrun fetch_test_arm_controller keyboard.py --frame base_link --linear 0.02 --angular 0.10
```

Activation stops running arm and arm-with-torso trajectory controllers, then starts the velocity plugin. Do not run MoveIt arm execution or another competing arm controller during this test. Only one twist-command publisher should run at a time.

Click inside the keyboard terminal, briefly hold lowercase `r` to request upward motion in base axes, and press **Space** to stop.

### Terminal 4: Live velocity metrics

```bash
source /opt/ros/noetic/setup.bash
source ~/IRVL_ws_Official/devel/setup.bash
python3 "$(rospack find fetch_test_arm_controller)/scripts/live_velocity_metrics.py"
```

Use `python3` explicitly: this snapshot does not list the live metrics script in `catkin_install_python`. The node runs until Ctrl+C and is not automatically started by `control.launch`.

## Keyboard controls

| Keys | Command in the selected frame |
| --- | --- |
| `w` / `s` | Positive / negative x translation |
| `a` / `d` | Positive / negative y translation |
| `r` / `f` | Positive / negative z translation |
| `u` / `j` | Positive / negative angular velocity about x |
| `i` / `k` | Positive / negative angular velocity about y |
| `o` / `l` | Positive / negative angular velocity about z |
| `1` | Select `base_link` |
| `2` | Select `gripper_link` |
| `3` | Select `user_frame` |
| Space | Send zero twist |
| Ctrl+C | Exit the keyboard program |

`--linear` is in **m/s**; `--angular` is in **rad/s**. Restart the keyboard program to change these values:

```bash
rosrun fetch_test_arm_controller keyboard.py --frame base_link --linear 0.05 --angular 0.15
```

The most recently read movement key selects one twist component; this is not simultaneous multi-key control. Terminal input has no key-release events. Commands expire 0.2 wall-clock seconds after the last key/repeat event, so movement can pause before the operating system starts repeating a held key. Key-repeat buffering can also affect responsiveness. Press Space to request a stop.

## Coordinate frames

<img width="1448" height="1086" alt="Frames" src="https://github.com/user-attachments/assets/aedc195b-7b9b-4bd9-9614-5b4f698c0cf2" />


The incoming `header.frame_id` selects the command frame. If it is empty, the controller uses `~default_frame`. Keyboard and trajectory commands explicitly populate `frame_id`.

| Frame | Interpretation |
| --- | --- |
| `base_link` | Directions relative to Fetch's base |
| `gripper_link` | Directions relative to the gripper's current orientation |
| `user_frame` | Directions defined by a configured transform |
| Other TF frame | Supported if TF can resolve it to the controller root at the feedback timestamp |

The Jacobian uses the configured root (`base_link`) and tip (`gripper_link`). The helper applies the adjoint with reference-point shifts:

- `twist_reference_point: tip` (default): linear velocity refers to the gripper tip, expressed in the selected axes. Changing axes rotates the linear/angular components without introducing an artificial translation term.
- `twist_reference_point: origin`: linear velocity refers to the selected frame's origin, requiring the full transform and shift to the tip.

`base_link` is not necessarily a fixed world frame. A frame named `world` must actually exist in TF before it can be used. The controller does not compensate for mobile-base motion to produce absolute world tracking; keep the base stationary for arm evaluations.

### User-defined frame

Edit `config/controller.yaml`:

```yaml
user_frame:
  name: user_frame
  parent: base_link
  translation: [0.5, 0.0, 0.7]
  quaternion: [0.0, 0.0, 0.0, 1.0]
```

Translation is in meters and quaternion order is **x, y, z, w**. The default frame has the same orientation as the base, so default tip-referenced translation commands in those two frames point in the same directions. Restart `control.launch` after editing the transform.

Inspect transforms or the active command frame:

```bash
rosrun tf tf_echo base_link gripper_link
rosrun tf tf_echo base_link user_frame
rostopic echo /fetch_twist/command/header/frame_id
```

Run those monitors separately, or stop each with Ctrl+C before the next command.

## Configuration and velocity limits

```bash
roscd fetch_test_arm_controller
nano config/controller.yaml
```

| Parameter | Default | Meaning |
| --- | --- | --- |
| `rate` | 100.0 Hz | Target controller-loop frequency |
| `operating_rate` | 20.0 Hz | Keyboard publishing frequency, read when keyboard starts |
| `linear_velocity_limit` | 0.10 m/s | Maximum norm of the transformed linear target |
| `angular_velocity_limit` | 0.30 rad/s | Maximum norm of the transformed angular target |
| `velocity_limits` | Seven values of 0.3 rad/s | Arm-joint speed limits, also capped by URDF limits |
| `damping` | 0.08 | Maximum adaptive damping |
| `singularity_threshold` | 0.08 | Singular-value threshold used by the damping rule |
| `command_timeout` | 0.25 s | Maximum accepted command age |
| `state_timeout` | 0.20 s | Maximum accepted joint-feedback age |
| `position_margin` | 0.05 rad | Buffer from bounded arm-joint position limits |
| `root` / `tip` | `base_link` / `gripper_link` | Kinematic chain endpoints |

`config/plugin.yaml` also has joint velocity limits, a position margin, and an independent 0.2-second timeout. The stricter effective limit wins. A keyboard request of 0.70 m/s does not override the 0.10 m/s Cartesian limit or the joint limits.

The loop and keyboard rates are targets, not hard-real-time guarantees. `operating_rate` does not change the controller's loop rate or trajectory playback rate.

The launch file overrides `rate` and `default_frame` with launch arguments. To set those at startup:

```bash
roslaunch fetch_test_arm_controller control.launch rate:=100.0 frame:=base_link
```

Stop the existing controller before relaunching. Restart the keyboard after changing its operating rate. For plugin configuration changes, restart Gazebo from a sourced terminal, relaunch control, then reactivate the plugin so the settings are reloaded. Changing a parameter on the server does not generally update values already cached by a running node.

## Models, formulas, and libraries

### Robot and controller model

This is a **kinematic resolved-rate controller**. Despite the repository title, the custom algorithm does not calculate joint torque using mass, inertia, Coriolis, or gravity equations. It maps instantaneous gripper velocity into joint velocities. Gazebo and the existing Fetch joint-control implementation provide the simulated physical response; the existing gravity-compensation controller may remain active.

Robot geometry and joint limits come from the URDF loaded in **`/robot_description`** by the simulation. This package does not bundle a separate URDF. The exact model depends on the installed `fetch_description` and simulation configuration. Inspect it after launching:

```bash
rosparam get /robot_description
```

`load_robot_model()` selects the chain from `root` to `tip`. The default commanded joints, in order, are `shoulder_pan_joint`, `shoulder_lift_joint`, `upperarm_roll_joint`, `elbow_flex_joint`, `forearm_roll_joint`, `wrist_flex_joint`, and `wrist_roll_joint`.

The full chain can include the torso. Its measured motion contributes to the full-chain velocity estimate, but only the seven arm columns are used for commands. The algorithm does not explicitly cancel independently commanded torso movement.

### Library identification

| Library / package | API used | Purpose |
| --- | --- | --- |
| Orocos KDL Python bindings (`PyKDL`, dependency `python3-pykdl`) | `ChainJntToJacSolver.JntToJac()` | Geometric Jacobian at measured joint positions |
| `PyKDL` | `ChainFkSolverPos_recursive.JntToCart()` | Forward kinematics: current gripper pose |
| `kdl_parser_py` | `treeFromParam('/robot_description')` | Converts URDF into a KDL tree |
| `urdfdom_py` (import `urdf_parser_py`) | `URDF.from_parameter_server()` | Reads joint types, position bounds, and velocity maxima |
| NumPy | `linalg.svd`, `linalg.norm`, matrix multiplication, `cross` | SVD, damped inverse, limiting, transforms, and RMS |
| `tf2_ros` | `Buffer`, `TransformListener`, `lookup_transform`, `StaticTransformBroadcaster` | Frame lookup and custom-frame publication |
| `tf` | `transformations.quaternion_matrix()` | Quaternion-to-rotation-matrix conversion |
| `rospy`, `roscpp` | ROS client interfaces | Python-node and C++-plugin communication |
| `robot_controllers_interface`, `robot_controllers` | `Controller`, `ControllerManager`, `JointHandle::setVelocity()` | Fetch controller lifecycle and joint actuation interface |
| `pluginlib` | `PLUGINLIB_EXPORT_CLASS` | Exports the compiled velocity controller for loading |
| `actionlib`, `robot_controllers_msgs` | `SimpleActionClient`, `QueryControllerStatesAction` | Controller switching through a ROS action, not a service |
| `geometry_msgs`, `sensor_msgs`, `std_msgs` | `TwistStamped`, `JointState`, `String` | Commands, feedback, and JSON metrics messages |
| PyYAML | `safe_load()` | Motion-sequence configuration |
| Matplotlib | `pyplot` | Offline tracking plots |
| Python standard library | `time`, `threading`, `deque`, `csv`, `json` | Scheduling, locks, history buffers, and recording |

**PyKDL computes the Jacobian; NumPy performs the SVD; custom code constructs the damped inverse.** This controller does not use MoveIt, Pinocchio, or IKFast for that calculation, even if those packages exist elsewhere in the workspace. There are no learned models or trained weights. Exact dependency versions are not pinned by this repository.

### Jacobian and inverse velocity calculation

<img width="1448" height="1086" alt="Joint Speed Jacobian" src="https://github.com/user-attachments/assets/0771f4b9-70cd-4e70-bc03-4c901b047baa" />

A twist is ordered `[vx, vy, vz, wx, wy, wz]`. Let `q` be joint positions and `qdot` joint velocities:

$$
\xi = J(q)\dot q.
$$

`J_full` covers all movable joints in the selected chain. `J` selects the seven commanded arm columns, giving a 6-by-7 matrix for the default setup. Its first three rows describe tip linear velocity, and its final three describe angular velocity, in root axes.

The controller computes a singular value decomposition and a damped pseudoinverse:

$$
J=U\Sigma V^T,\qquad
J_\lambda^+=V\operatorname{diag}\left(\frac{\sigma_i}{\sigma_i^2+\lambda^2}\right)U^T,
\qquad \dot q_{raw}=J_\lambda^+\xi_{limited}.
$$

Adaptive damping is:

$$
\lambda=d\sqrt{\max\left(0,1-\left(\frac{\sigma_{min}}{s}\right)^2\right)}.
$$

Here `d` is `damping`, `s` is `singularity_threshold`, and `sigma_min` is the smallest singular value. Damping is zero above the threshold and increases toward `d` near singularities. Numerically tiny denominators are masked to zero. Damping can reduce tracking accuracy while limiting excessive joint commands. The raw Jacobian mixes linear/angular units, so the threshold is a tuning value, not a unit-independent distance from singularity.

### Adjoint and reference-point convention

For a transform from command axes to root axes, let `R` be rotation and `p` the command-frame origin expressed in root coordinates. The skew matrix satisfies `[p]x a = p × a`. For this code's linear-first twist ordering:

$$
\operatorname{Ad}_{T}=\begin{bmatrix}R &[p]_\times R\\0&R\end{bmatrix}.
$$

The geometric Jacobian refers to the gripper tip. With `twist_reference_point: origin`, the helper applies the adjoint and shifts to that tip:

$$
\omega_b=R\omega_s,\qquad
v_{tip,b}=Rv_s+p\times\omega_b+\omega_b\times p_{tip}.
$$

With the default `tip` reference, the input already describes the gripper point. The helper's before/after point shifts simplify to:

$$
v_{tip,b}=Rv_{tip,s},\qquad \omega_b=R\omega_s.
$$

`calculations/control_math.py::transform_twist()` implements this convention. A frame's translation must not create artificial velocity when merely re-expressing the same tip velocity in different axes.

### Velocity-limit rules

Limits are deterministic rules, not a separate dynamics model. Their application order is:

Limits are deterministic rules, not a separate dynamics model. They are applied in this order:

### 1. Cartesian speed limits

After frame conversion, scale the linear and angular velocity vectors independently:

```math
\mathbf{v}_{\mathrm{limited}}
=
\mathbf{v}\min\left(1,\frac{v_{\max}}{\|\mathbf{v}\|}\right)
```

```math
\boldsymbol{\omega}_{\mathrm{limited}}
=
\boldsymbol{\omega}\min\left(1,\frac{\omega_{\max}}{\|\boldsymbol{\omega}\|}\right)
```

Zero vectors remain zero; the code does not divide by their magnitude.

These limits apply to each vector’s total magnitude, rather than clipping its x, y, and z components individually.

### 2. Joint-speed scaling

After the damped inverse calculation, calculate one scale factor for all joints:

```math
a =
\max\left(
1,\max_i\frac{|\dot{q}_{\mathrm{raw},i}|}{\dot{q}_{\max,i}}
\right)
```

Then divide every joint velocity by that factor:

```math
\dot{\mathbf{q}}_{\mathrm{scaled}}
=
\frac{\dot{\mathbf{q}}_{\mathrm{raw}}}{a}
```

The Python controller uses the smaller of the configured and available URDF joint-speed limits. The plugin separately checks its configured limits and joint-handle maxima.

### 3. Joint-position margins

Predict the joint positions after one nominal control cycle:

```math
\mathbf{q}_{\mathrm{next}}
=
\mathbf{q}
+
\dot{\mathbf{q}}_{\mathrm{scaled}}\Delta t
```

```math
\Delta t = \frac{1}{\mathrm{rate}}
```

  Reduce any joint velocity that would move the predicted position beyond its allowed boundary, including the configured position margin.

  This prediction is a position-limit check. The controller still sends joint velocities, and it reads fresh measured joint positions during the next cycle.

   Reduce outward velocities that would cross `lower + margin` or `upper - margin`; skip continuous joints. The plugin repeats a bound check using its update duration. This can change the velocity direction after scaling. It is not a collision or braking-distance model.

4. **Timeouts:** request zero when feedback/commands are absent, stale, or invalid. The node checks monotonic receipt age and ROS timestamp age; the plugin checks wall receipt age and ROS timestamp age. Both reject timestamps more than 0.05 seconds in the future.

### RMS error formula

The estimated measured twist uses all chain feedback:

$$
\xi_{measured}=J_{full}(q)\dot q_{measured}.
$$

For `N` matched samples:

$$
\mathrm{RMS}_v=\sqrt{\frac{1}{N}\sum_{k=1}^N\|v_{target,k}-v_{measured,k}\|^2},
\qquad
\mathrm{RMS}_\omega=\sqrt{\frac{1}{N}\sum_{k=1}^N\|\omega_{target,k}-\omega_{measured,k}\|^2}.
$$

The target is the controller's Cartesian-limited target, not always the original keyboard request. Linear/angular errors stay separate because their units differ. Direction errors count: this is not just the difference between speed magnitudes. Per-axis RMS uses one component. A window with no valid matched samples has no valid RMS, not zero error. No confidence interval is computed.

## Function guide

These are custom functions unless a library is identified above.

| Function / method | What it does |
| --- | --- |
| `TwistController.load_parameters()` | Reads and validates settings |
| `load_robot_model()` | Parses URDF, creates KDL solvers, selects columns, reads limits |
| `setup_frames()` / `setup_topics()` | Creates TF interfaces and ROS publishers/subscribers |
| `on_state()` / `on_command()` | Stores incoming messages and receipt times |
| `read_fresh_state()` / `is_fresh()` | Checks data availability, age, and timestamps |
| `read_joint_values()` | Reorders and validates feedback for the KDL chain |
| `compute_kinematics()` | Gets Jacobian and tip pose from KDL |
| `damped_pseudoinverse()` | Constructs the adaptive damped SVD inverse |
| `command_in_root()` | Resolves command axes and transforms the twist |
| `limit_cartesian_velocity()` | Enforces linear/angular magnitude limits |
| `limit_joint_speeds()` | Uniformly scales joint velocities |
| `limit_next_position()` | Restricts outward motion near position bounds |
| `publish_joint_velocities()` / `twist_message()` | Builds outgoing messages |
| `stop_motion()` | Publishes zero joint velocity and zero target |
| `step()` / `run()` | Performs one update / schedules repeated updates |
| Math `skew()` / `transform_twist()` | Cross-product matrix / adjoint with point shifts |
| Math `solve_velocity()` | Standalone damped-inverse/scaling helper tested by `test_math.py`; the live node uses its own methods instead |
| Plugin `init()` / `start()` | Reads settings, obtains joint handles, initializes commands |
| Plugin `command()` / `update()` | Validates received commands / applies watchdogs, limits, and joint velocities |
| Plugin `stop()` / `reset()` | Zeros commands and resets controller state |
| Plugin `getType()`, `getCommandedNames()`, `getClaimedNames()` | Identifies plugin type and controlled/claimed joints |
| Metrics `unpack()`, `on_target()`, `on_measured()` | Extracts and buffers stamped velocity messages |
| Metrics `calculate()` / `run()` | Matches samples, calculates RMS, publishes JSON/status |
| Activation `request()` / `entry()` | Sends state-change actions / constructs state entries |
| Keyboard/trajectory `send()` | Publishes stamped Cartesian commands |
| Recorder `target()` / `measured()` | Buffers targets / writes matched samples |
| Report `rms()` | Computes aggregate error metrics from CSV |
| Timing `received()` | Measures message-arrival gaps, not arm-response latency |

## Which configurations can change?

| Change | Location | Apply by |
| --- | --- | --- |
| Requested speeds | Keyboard `--linear`, `--angular` | Restart keyboard |
| Command axes | Keyboard `1`/`2`/`3` or message `frame_id` | Next message; no restart |
| Fallback frame | `/twist_controller/default_frame` | Read on valid commands with empty `frame_id` |
| Cartesian limits, damping, joint limits, timeouts, root/tip, point convention | `config/controller.yaml` | Restart controller |
| Custom frame pose | `config/controller.yaml` | Restart controller to republish transform |
| Controller rate/startup fallback frame | `control.launch` arguments `rate:=`, `frame:=` | Restart controller; arguments override YAML |
| Keyboard rate | `operating_rate` in controller YAML | Reload settings and restart keyboard |
| Plugin limits, timeout, joint order | `config/plugin.yaml` | Restart Gazebo, reload control parameters, reactivate |
| RMS window/matching tolerances | Metrics private startup parameters | Restart metrics node |
| Trajectory/frequency | YAML/CSV and playback `--rate` | Next playback |
| Python algorithm | Relevant script | Restart node; rebuild for registration/path changes |
| C++ plugin | `scripts/joint_velocity_plugin.cpp` | Rebuild, source, restart Gazebo, reactivate |

Keep controller and plugin joint lists in the same order. Root, tip, and joint changes must agree with the loaded URDF. Adding a torso or changing robots requires reviewing the assumptions, not just renaming a joint.

The robot's URDF and low-level Fetch/Gazebo joint-servo gains are external to this package. Changing damping is not the same as tuning those servos. Code-fixed details include topic names, keyboard frame shortcuts and 0.2-second input expiry, the 0.05-second future-stamp allowance, and live metrics' buffering/publishing intervals; these do not have YAML parameters in this version.

## Topics and diagnostics

| Topic | Message | Purpose |
| --- | --- | --- |
| `/fetch_twist/command` | `geometry_msgs/TwistStamped` | Original requested twist in the selected frame |
| `/joint_states` | `sensor_msgs/JointState` | Robot joint feedback |
| `/fetch_joint_velocity/command` | `sensor_msgs/JointState` | Ordered joint names and commanded joint velocities |
| `/twist_controller/target_twist` | `geometry_msgs/TwistStamped` | Transformed, Cartesian-limited target at the tip in root axes |
| `/twist_controller/measured_twist` | `geometry_msgs/TwistStamped` | Estimated achieved tip twist, `J(q) * measured qdot`, in root axes |
| `/fetch_velocity_metrics` | `std_msgs/String` | JSON containing live RMS values and status |

The published target is **not** the predicted result after damping, joint-speed scaling, or position-limit restrictions. Those effects can contribute to target-versus-measured error. Timeout/error handling can publish a zero target. Metrics therefore do not always compare against the original keyboard request.

Useful commands (one continuous monitor per terminal):

```bash
rostopic echo /fetch_twist/command
rostopic echo /twist_controller/target_twist
rostopic echo /twist_controller/measured_twist
rostopic echo /fetch_velocity_metrics
rostopic hz --wall-time /fetch_twist/command
rostopic hz --wall-time /fetch_joint_velocity/command
rostopic hz --wall-time /joint_states
```

Inspect active settings:

```bash
rosparam get /twist_controller/linear_velocity_limit
rosparam get /twist_controller/angular_velocity_limit
rosparam get /twist_controller/velocity_limits
rosparam get /twist_controller/damping
rosparam get /twist_controller/singularity_threshold
rosparam get /twist_controller/rate
rosparam get /twist_controller/operating_rate
```

For message gaps measured with a monotonic clock:

```bash
rosrun fetch_test_arm_controller check_feedback_timing.py
```

## Velocity error and evaluation

<img width="1448" height="1086" alt="Twist Error Metrics Workflow" src="https://github.com/user-attachments/assets/84adafab-e30f-410b-9963-f90c15d3beee" />


### Live RMS

The live metrics node computes separate linear and angular vector-error RMS over the most recent **five simulation seconds**. Startup may have fewer samples. Each accepted measurement is paired with the latest preceding same-frame target no more than 0.1 seconds old. The node briefly buffers measurements for topic callback ordering.

- `linear_rms_m_s`: square root of the mean squared linear error-vector magnitude.
- `angular_rms_rad_s`: corresponding angular error in rad/s.
- `per_axis_rms`: component RMS for vx, vy, vz, wx, wy, wz.
- `samples`, `sample_span_seconds`: accepted sample count and coverage.
- `status`: `ok`, `waiting_for_feedback`, `waiting_for_matching_samples`, or `stale_feedback`.

Invalid/stale states publish null RMS fields rather than zero. The loop attempts updates about every 0.1 wall-clock seconds and logs about once per second. Optional startup settings:

```bash
python3 "$(rospack find fetch_test_arm_controller)/scripts/live_velocity_metrics.py" \
  _window_seconds:=5.0 _feedback_timeout:=0.5 _max_target_age:=0.1
```

RMS includes stationary samples, is sample-weighted, and has no confidence interval. It is a model-based estimate, not an independent ground-truth measurement. All comparisons use root axes, so switching the incoming command frame does not automatically create separate live frame-specific reports. Use separate recordings for comparisons. Gaps, command changes, model error, and actuator lag can influence the result.

### Record CSV and generate plots

With simulation and control running, start recording in a separate terminal:

```bash
rosrun fetch_test_arm_controller evaluate.py \
  --output "$HOME/IRVL_ws_Official/results/base_link.csv"
```

Perform the motion, then press Ctrl+C in the recorder terminal. Generate the report:

```bash
rosrun fetch_test_arm_controller report.py \
  "$HOME/IRVL_ws_Official/results/base_link.csv"
```

Outputs are `base_link.csv`, `base_link.json`, and `base_link.png`. Use a different filename for each experiment to avoid overwriting results. JSON includes all-sample and nonzero-target RMS, per-axis RMS, duration, and effective sample rate. The PNG plots commanded and measured components. At least two paired samples are required. This offline report summarizes the recorded CSV, not the live rolling window; the recorder and live node also differ in buffering.

### Repeatable motion in two frames

Stop the keyboard first. Keep Gazebo unpaused, control running, and the plugin active:

```bash
bash "$(rospack find fetch_test_arm_controller)/scripts/run_evaluation.sh"
```

This runs the sample trajectory in `base_link`, then `gripper_link`, and generates CSV/JSON/PNG files in a timestamped directory under `~/IRVL_ws_Official/results/`. An optional first argument overrides that output directory. Sequential runs may start from different poses; reset to the same initial pose for a controlled comparison. No measured evaluation results are bundled or implied by these instructions.

## Trajectory playback

Stop other twist publishers before starting playback:

```bash
rosrun fetch_test_arm_controller trajectory.py \
  "$(rospack find fetch_test_arm_controller)/config/test_motion.yaml" \
  --frame base_link --rate 100
```

Use `--frame gripper_link` for gripper axes. An explicit `--frame` overrides per-segment frames. Without it, the segment's frame is used, falling back to `base_link`.

YAML example:

```yaml
steps:
  - duration: 2.0
    frame: base_link
    twist: [0.02, 0, 0, 0, 0, 0]
  - duration: 1.0
    frame: base_link
    twist: [0, 0, 0, 0, 0, 0]
```

CSV uses this header:

```csv
duration,frame,vx,vy,vz,wx,wy,wz
2,base_link,0.02,0,0,0,0,0
1,base_link,0,0,0,0,0,0
```

Duration is in simulation seconds; linear components are m/s and angular components rad/s. Playback sends stop commands on exit and checks for backward/stalled simulation time. Inspect the arm's clearance before playback; the trajectory is not collision-aware.

## Stopping

1. Press Space in the keyboard terminal, then Ctrl+C to exit it (or stop the trajectory publisher).
2. Deactivate the plugin from another sourced terminal:

```bash
rosrun fetch_test_arm_controller activate.py --stop
```

3. Stop metrics, controller, and simulation with Ctrl+C in their respective terminals.

Deactivation does not restore the original arm trajectory controllers. Restart Fetch simulation to restore its initial controller configuration. Timeouts request zero joint velocity when commands expire; they do not guarantee instantaneous physical stopping.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| `package ... not found` | Source `/opt/ros/noetic/setup.bash` and the workspace's `devel/setup.bash` in that exact terminal; run `rospack find fetch_test_arm_controller`. Rebuild after renaming a package. |
| `control.launch` not found | Confirm package discovery and that `launch/control.launch` exists inside the package. |
| `Fetch controller manager not found` | Confirm Gazebo is running and unpaused; inspect `rostopic echo -n 1 /query_controller_states/status`. Listed topics alone do not establish an active connection. |
| No arm motion | Check advancing Sim Time, running `/twist_controller`, successful activation, keyboard focus, and nonzero `/fetch_twist/command` values. |
| `Zero output: ... stale ...` | Inspect feedback arrival timing and timestamps. Do not assume increasing a timeout fixes the cause. |
| Missing user-frame transform | Check `rosrun tf tf_echo base_link user_frame`; restart control after editing the transform. |
| Live metrics cannot be started with `rosrun` | Use the explicit `python3` command above; this script is not registered in `catkin_install_python` in this version. |
| Large RMS while commanding high speed | Compare requested, Cartesian-limited, and measured velocities; inspect joint limits, arm pose, and feedback gaps. |
| Python import error after moving files | Keep `calculations/__init__.py`, `setup.py`, and imports consistent; rebuild and re-source the workspace. |

A registered publisher/subscriber is not proof that messages are currently flowing. Use `rostopic echo` to inspect actual values.

## Numerical tests

```bash
source /opt/ros/noetic/setup.bash
source ~/IRVL_ws_Official/devel/setup.bash
python3 "$(rospack find fetch_test_arm_controller)/calculations/test_math.py"
```

The five tests exercise math helpers: well-conditioned inversion, singularity damping, joint-limit scaling, and two frame-transform cases. They do not validate the full controller loop, live RMS message matching, or Gazebo tracking accuracy. Validate those separately using repeatable experiments and independent measurements where needed.

## References and license

- [IRVL Fetch ROS model and packages](https://github.com/IRVLUTD/fetch_ros_IRVL)
- [Fetch Gazebo simulation](https://github.com/fetchrobotics/fetch_gazebo/tree/gazebo11)
- [Fetch robot_controllers](https://github.com/fetchrobotics/robot_controllers/tree/ros1)

This package includes an [MIT license](LICENSE). Dependencies retain their respective licenses.
