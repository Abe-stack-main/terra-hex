# TERRA-HEX Webots Simulator Guide (Phase 4)

This guide covers setup, launching, driving, crane manipulation, 1-button automated Pick & Stow, sensor visualization, and scale-invariant world regeneration for `terra_sim_webots` on **WSL2 Ubuntu 24.04 + ROS 2 Jazzy + Windows Webots R2025a**.

---

## 1. Prerequisites (One-Time Setup)

1. **WSL2 (`Ubuntu-24.04` with ROS 2 Jazzy):**
   ```bash
   sudo apt update && sudo apt install -y ros-jazzy-webots-ros2
   ```
2. **Windows Host (for GPU-accelerated 3D rendering):**
   ```powershell
   winget install Cyberbotics.Webots
   ```
   *(Or install Webots R2025a from https://cyberbotics.com into `C:\Program Files\Webots`.)*
3. **Build the workspace (in WSL2):**
   ```bash
   cd ~/hexapod_ws
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install
   source install/setup.bash
   ```

> **WSL2 Networking Note:** `webots_sim.launch.py` automatically detects WSL2 `dnsTunneling` (`10.255.255.254` in `/etc/resolv.conf`) and routes the Webots TCP bridge (`port 1234`) to the true Windows host gateway from `ip route`. If you ever need to override the host IP manually, set `WEBOTS_HOST_IP=<ip>` before launching.

---

## 2. Launching the Proving Ground Simulation

**Terminal 1 (Webots 3D GUI + `Ros2Supervisor` + `TerraWebotsDriver` + Locomotion & Manipulation nodes):**
```bash
cd ~/hexapod_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch terra_sim_webots webots_sim.launch.py
```

### Useful Launch Arguments
| Argument | Default | Description |
| :--- | :--- | :--- |
| `world` | `terra_proving_ground.wbt` | World file inside `terra_sim_webots/worlds/` |
| `mode` | `realtime` | Simulation speed: `realtime` or `fast` |
| `gui` | `true` | Set `false` for headless automated physics runs |
| `launch_controllers` | `true` | Launches `terra_locomotion` and `terra_manipulation` (with `/joint_states` owned exclusively by Webots) |
| `use_rviz` | `false` | Set `true` to open a split-screen RViz 2 telemetry view (`/scan`, TF tree, support polygon, crane markers) |

Example with split-screen RViz 2:
```bash
ros2 launch terra_sim_webots webots_sim.launch.py use_rviz:=true
```

---

## 3. Controlling the Robot & Crane Arm

### Option A: Unified One-Terminal Drive + Arm + 1-Button Auto-Pick (Recommended)
Open **Terminal 2**:
```bash
source /opt/ros/jazzy/setup.bash
source ~/hexapod_ws/install/setup.bash
ros2 run terra_manipulation crane_teleop
```

| Keys | Function |
| :--- | :--- |
| `W / S` | Drive Forward / Reverse (`vx`) |
| `A / D` | Strafe Left / Right (`vy`) |
| `Q / E` | Turn CCW / CW (`wz`) |
| `Space` | Stop base |
| `1 / 2 / 3 / 4` | Switch Gait (`1` Tripod, `2` Ripple, `3` Wave, `4` Stance) |
| `I / K` | Crane TCP Forward / Back (`+X / -X`) |
| `J / L` | Crane TCP Left / Right (`+Y / -Y`) |
| `R / F` | Crane TCP Lift UP / Lower DOWN (`+Z / -Z`) |
| `U / O` | Wrist Pitch Up / Down |
| `G / H` | Gripper **G**rab (close) / Release (open wide) (`[` / `]` for fine nudge) |
| `T` | **Ready Hover** preset (unfolds arm forward over ground with claw wide open) |
| `B` | **Rear Cargo Bay** preset (swings over bin while keeping current grip; press `H` to drop) |
| `X` | **Stow** arm compactly |
| **`P`** | **1-Button Auto Pick & Stow** — automatically locks onto the nearest in-range sample object (or current TCP cursor), picks it up, swings aft, drops it in the rear cargo bay, and stows |

### Option B: Standalone 1-Button Proximity Pick Trigger
If you prefer driving with `ros2 run terra_locomotion gait_teleop` in Terminal 2, run the standalone proximity picker in **Terminal 3**:
```bash
source /opt/ros/jazzy/setup.bash
source ~/hexapod_ws/install/setup.bash
ros2 run terra_sim_webots auto_pick_button
```
- Drive near any proving-ground sample (`sample_rock_near`, `sample_ore_field_1`, `sample_core_field_2`).
- When the HUD displays **`IN RANGE`**, press **`Enter`** or **`Space`** once to run the full automated Pick & Stow.
- Hands-free demo mode (triggers automatically as soon as you enter range):
  ```bash
  ros2 run terra_sim_webots auto_pick_button --ros-args -p auto_trigger:=true
  ```

---

## 4. Enabling Sensor Visual Overlays (LiDAR Rays, Point Cloud & Camera Cones)

`TerraWebotsDriver` automatically activates the 360° 2D LiDAR point cloud and RGB-D camera streams. In the **Webots top menu bar**, enable any combination of:

- **View → Optional Rendering → Show Lidar Ray Paths** *(glowing 360° laser scan fan)*
- **View → Optional Rendering → Show Lidar Point Cloud** *(3D hit dots on ramps, walls, and obstacles)*
- **View → Optional Rendering → Show Camera Frustum** *(front OAK-D Lite RGB field-of-view cone)*
- **View → Optional Rendering → Show RangeFinder Frustum** *(depth camera cone)*

---

## 5. Active ROS 2 Topics & Interfaces in Simulation

| Topic / Action / Service | Type | Direction | Purpose |
| :--- | :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Input | Holonomic velocity command (`vx`, `vy`, `wz`) |
| `/locomotion/gait_mode` | `terra_interfaces/srv/SetGait` | Service | Switch between `TRIPOD`, `RIPPLE`, `WAVE`, `STANCE` |
| `/manipulation/teleop_cmd` | `std_msgs/msg/Float64MultiArray` | Input | Manual Cartesian TCP jog or preset command |
| `/manipulation/pick_and_stow` | `terra_interfaces/action/PickAndStow` | Action | Full 13-stage automated pick, lift, stow, and home |
| `/terra/leg_joint_commands` | `std_msgs/msg/Float64MultiArray` | Internal | 18-joint leg targets from `terra_locomotion` → Webots |
| `/terra/crane_joint_commands` | `std_msgs/msg/Float64MultiArray` | Internal | 5-value crane + gripper targets from `terra_manipulation` → Webots |
| `/joint_states` | `sensor_msgs/msg/JointState` | Output | 28 simulated joint positions, velocities, and torques (50 Hz) |
| `/imu/data` | `sensor_msgs/msg/Imu` | Output | Simulated BNO085 IMU feeding `BodyStabilizer` (50 Hz) |
| `/scan` | `sensor_msgs/msg/LaserScan` | Output | 360° CCW 2D LiDAR scan (`lidar_link`, 10 Hz) |
| `/camera/color/image_raw` & `camera_info` | `sensor_msgs/msg/Image`, `CameraInfo` | Output | Front OAK-D Lite RGB stream (`camera_optical_frame`, 10 Hz) |
| `/camera/depth/image_rect_raw` | `sensor_msgs/msg/Image` (`32FC1`) | Output | Front OAK-D Lite depth stream (`camera_optical_frame`, 10 Hz) |
| `/sim/foot_contacts` | `std_msgs/msg/Float64MultiArray` | Output | 6 TPU foot bumper ground-contact flags (`fl..rr`) |
| `/sim/ground_truth_odom` | `nav_msgs/msg/Odometry` | Output | GPS + IMU ground truth for simulation evaluation |
| `/sim/nearest_pick_target` | `terra_interfaces/msg/PickTarget` | Output | Live `base_link` 3D pose & in-range flag for nearest sample |

---

## 6. Regenerating Assets After Scaling / YAML Changes

Both `protos/TerraHex.proto` and `worlds/terra_proving_ground.wbt` are generated deterministically from `src/terra_description/config/dimensions_05m.yaml` and `src/terra_sim_webots/config/webots_params.yaml`. After editing any physical parameter (or scaling up to Phase B), regenerate with:

```bash
ros2 run terra_sim_webots generate_webots_assets
```

---

## 7. Running Automated Verification Tests

```bash
cd ~/hexapod_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
pytest -v src/terra_description/test src/terra_locomotion/test src/terra_manipulation/test src/terra_sim_webots/test
```
