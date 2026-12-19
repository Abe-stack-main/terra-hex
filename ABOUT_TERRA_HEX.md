# About TERRA-HEX

**An autonomous 6-legged explorer and transport robot designed to walk over rough ground, pick up objects, and carry them where wheeled robots can't go.**

---

## The Big Idea

Most robots use wheels, which work great on flat floors and roads—but get stuck on rocks, mud, roots, slopes, and uneven outdoor terrain. **TERRA-HEX** uses six insect-like legs to step over obstacles while keeping its body level, combined with a top-mounted robotic crane arm, a 3-finger claw, and a rear cargo bin so it can actually *do useful work* in the field.

The goal is an end-to-end autonomous mission loop:
1. **Explore** rough outdoor terrain without getting stuck or tipping over.
2. **Identify** target objects (such as rock/mineral samples or timber pieces) using onboard cameras and sensors.
3. **Pick & Stow** the object from the ground using its 4-joint crane arm and adaptive 3-finger gripper, placing it into its rear cargo bay.
4. **Transport & Return** safely, automatically adjusting its walking style and balance when carrying heavy loads or climbing slopes.

---

## Built Small First, Designed to Scale Big

TERRA-HEX is engineered around a **dual-scale architecture**:

- **Phase A — Small-Scale Prototype (Current Focus):**  
  Fits inside a compact **0.50 × 0.50 × 0.50 m** cube, weighs about **3.5 kg**, and carries up to **1.5 kg** of cargo. Built with accessible parts (3D-printed brackets, twin-deck frame, serial bus servos, Raspberry Pi 5, ESP32, OAK-D Lite depth camera, 2D LiDAR, and IMU) so every piece of walking, grasping, simulation, and navigation software can be built and proven affordably.
- **Phase B — Light-Truck Utility Scale (Future Vision):**  
  A **2.5–4.0 m** heavy-duty utility hexapod for tasks like light mining, remote sample collection, and selective low-impact logging. Because physical sizes and joint limits are never hardcoded in the control software, scaling up only requires updating the configuration file and swapping the hardware actuator bridge.

---

## How the Project Is Organized

The workspace is split into clean, independent ROS 2 Jazzy packages so each subsystem can be tested and upgraded on its own:

| Package | What It Does | Status |
| :--- | :--- | :--- |
| `terra_interfaces` | Shared message, service, and action definitions used between subsystems | Done |
| `terra_description` | Parameterized 3D robot model (URDF/Xacro), dimensions config, and RViz viewer | Done |
| `terra_locomotion` | 6-leg walking math, Tripod/Ripple/Wave gaits, slope/payload balance, and leg odometry | Done |
| `terra_manipulation` | 4-DoF crane arm math, 3-finger gripper controller, MoveIt 2 config, and Pick-and-Stow action | Done |
| `terra_sim_webots` | Outdoor rough-terrain physics simulation in Webots | Upcoming (Phase 4) |
| `terra_perception` | Camera-based object detection and 3D target localization | Upcoming (Phase 5) |
| `terra_navigation` | Mapping (SLAM), localization, autonomous path planning (Nav2), and mission runner | Upcoming (Phase 5) |
| `terra_hw_bridge` | Hardware abstraction layer and ESP32 servo controller firmware | Upcoming (Phase 6) |

---

## Try the Current Demos (ROS 2 Jazzy / Ubuntu 24.04)

```bash
# 1. Clone and enter the workspace
git clone https://github.com/Abe-stack-main/terra-hex.git hexapod_ws
cd hexapod_ws

# 2. (Optional) Download the official hardware datasheets into docs/references/pdfs/
python3 scripts/fetch_docs.py

# 3. Build all packages
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

# 4. Run automated verification tests (57 unit & integration checks)
pytest src/terra_description/test src/terra_locomotion/test src/terra_manipulation/test
```

### Visual RViz 2 Demos
```bash
# Inspect the robot model and 0.50 m envelope bounds (Phase 1)
ros2 launch terra_description display_rviz.launch.py

# Watch the hexapod walk across Tripod, Ripple, and Wave gaits (Phase 2)
ros2 launch terra_locomotion rviz_gait_sim.launch.py demo_mode:=true

# Watch the crane arm pick up 3 ground samples and stow them in the rear cargo bay (Phase 3)
ros2 launch terra_manipulation rviz_crane_sim.launch.py demo_mode:=true
```

---

## Project Documentation

- **[README.md](README.md)** — Technical workspace layout & quickstart
- **[AGENTS.md](AGENTS.md)** — Engineering rules, scale-invariance invariants, and ROS 2 interface contracts
- **[docs/bom.md](docs/bom.md)** — Full Bill of Materials, mass/torque/power budgets, and Phase B scale-up map
- **[docs/daily-progress-log.md](docs/daily-progress-log.md)** — Living progress tracker, verified test runs, and roadmap
- **[docs/references/INDEX.md](docs/references/INDEX.md)** — Hardware datasheet and documentation index
