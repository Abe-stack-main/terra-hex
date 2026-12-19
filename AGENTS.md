# AGENTS.md — TERRA-HEX Workspace Governance & Engineering Rules

This repository is the modular ROS 2 Jazzy workspace for **TERRA-HEX**, an autonomous 6-legged explorer and transport robot with a 4-DoF crane arm, 3-finger adaptive underactuated gripper, and rear modular cargo bay.

---

## 1. Dual-Scale & Scale-Invariance Invariants

1. **Phase A (Small-Scale Prototype):** Must fit within a `0.50 × 0.50 × 0.50 m` (500 mm cube) nominal operating and stowed envelope. Target dry mass: ~3.5 kg; payload capacity: 1.5 kg (max gross mass: 5.0 kg).
2. **Phase B (Light-Truck Utility Scale):** Scalable to a ~2.5–4.0 m utility hexapod for light mining, sample retrieval, and selective logging.
3. **Never Hardcode Scale Constants:** All chassis dimensions, leg link lengths (`L1`, `L2`, `L3`), joint limits, crane dimensions, cargo-bay coordinates, masses, and inertias MUST live in YAML/Xacro parameter files (e.g., `src/terra_description/config/dimensions_05m.yaml`). Never embed magic physical numbers inside Python or C++ control logic.
4. **Hardware Decoupling:** Scaling from 12 V Feetech STS3215 serial bus servos to 48–400 V CANopen BLDC or proportional electro-hydraulic actuators MUST require replacing **only** `terra_hw_bridge` and updating YAML/Xacro physical parameters.

---

## 2. Modular ROS 2 Package Architecture

Every subsystem resides in its own decoupled package under `src/`:

| Package | Responsibility |
| --- | --- |
| `terra_interfaces` | Custom `.msg`, `.srv`, and `.action` definitions (`GaitCmd`, `PayloadState`, `SetGait`, `PickAndStow`). |
| `terra_description` | Parameterized Xacro/URDF robot model, YAML dimension configs, inertial definitions, RViz 2 configs, and envelope visualization. |
| `terra_locomotion` | Analytical 3-DoF leg IK/FK, Tripod/Ripple/Wave phase scheduler, holonomic foot trajectory generator, leg odometry, IMU pitch/roll stabilizer + CoM shift. |
| `terra_manipulation` | 4-DoF crane arm analytical IK + MoveIt 2 config skeleton, 3-finger gripper controller, `PickAndStow` action server. |
| `terra_perception` | Modular RGB-D object detection (YOLO/ONNX + lightweight CPU fallback) and depth-to-3D `tf2` localization. |
| `terra_navigation` | `robot_localization` EKF, `slam_toolbox` SLAM, holonomic Nav2 configuration, Explore-Identify-Collect mission executive. |
| `terra_sim_webots` | Webots outdoor proving ground world, physics robot model, and `webots_ros2_driver` bridge. |
| `terra_hw_bridge` | Abstract `ActuatorInterface`, `MockActuatorBridge`, `SerialESP32Bridge` (CRC-16 protocol), and ESP32 firmware skeleton. |

### Strict Cross-Package Boundary Rule
- **No package may import internal Python modules from another package.**
- All cross-package communication MUST occur strictly over ROS 2 topics, services, actions, TF2 frames, or generated types from `terra_interfaces`.

---

## 3. Mandatory Interface Contracts

| Interface | Name | Type | Notes |
| --- | --- | --- | --- |
| Locomotion cmd | `/cmd_vel` | `geometry_msgs/msg/Twist` | Holonomic `vx`, `vy`, `wz` |
| Gait switch | `/locomotion/gait_mode` | `terra_interfaces/srv/SetGait` | `TRIPOD`, `RIPPLE`, `WAVE` |
| Joint state | `/joint_states` | `sensor_msgs/msg/JointState` | All 18 leg + 4 crane + gripper joints |
| Leg odometry | `/odom/legs` | `nav_msgs/msg/Odometry` | Fused into EKF with IMU |
| Leg commands | `/terra/leg_joint_commands` | `std_msgs/msg/Float64MultiArray` | Or `ros2_control` `JointGroupPositionController` |
| Perception 3D | `/perception/detections_3d` | `vision_msgs/msg/Detection3DArray` | Expressed in `base_link` frame |
| Manipulation | `/manipulation/pick_and_stow` | `terra_interfaces/action/PickAndStow` | Target 3D pose + object class |

---

## 4. Pure-Python Testability & Negative Constraints

1. **Pure-Python Core Logic:** Keep core kinematics, gait math, stability-margin geometry, 3D projection math, and serial CRC packet codecs in pure Python modules decoupled from `rclpy` so `pytest` runs rapidly without a ROS daemon or display.
2. **Do NOT use Gazebo Classic** (deprecated on ROS 2 Jazzy). Target **RViz 2** first and **Webots (`webots_ros2`)** for physics simulation.
3. **Do NOT mix hardware-specific serial/bus code** into `terra_locomotion`, `terra_manipulation`, `terra_perception`, or `terra_navigation`.
4. **Do NOT skip verification gates:** Every phase must pass its build, validation, and test checks before starting the next phase.

---

## 5. Standard Build, Validation & Test Commands

Run inside Ubuntu 24.04 (ROS 2 Jazzy) from `~/hexapod_ws`:

```bash
# Source ROS 2 Jazzy
source /opt/ros/jazzy/setup.bash

# Build workspace (or specific packages)
colcon build --symlink-install
colcon build --symlink-install --packages-select terra_interfaces terra_description

# Source workspace overlay
source install/setup.bash

# Validate Xacro -> URDF
xacro src/terra_description/urdf/terra_hex.urdf.xacro > /tmp/terra_hex.urdf
check_urdf /tmp/terra_hex.urdf

# Run unit tests
pytest
colcon test --event-handlers console_direct+
colcon test-result --verbose
```
