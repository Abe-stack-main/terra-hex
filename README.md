# TERRA-HEX — Modular Autonomous 6-Legged Explorer & Transport Robot

**TERRA-HEX** is a modular, scale-invariant ROS 2 Jazzy robotics workspace for a 6-legged autonomous outdoor exploration and transport robot equipped with a 4-DoF crane manipulator arm, 3-finger adaptive underactuated gripper, rear modular cargo bay, RGB-D perception, and holonomic Nav2 navigation.

## Dual-Scale Design Philosophy
- **Phase A (Current Prototype):** `0.50 × 0.50 × 0.50 m` operating/stowed envelope, ~3.5 kg dry mass, 1.5 kg payload (5.0 kg max gross), built with FDM PETG/ASA parts, laser-cut twin decks, 23× Feetech STS3215 serial bus servos, Raspberry Pi 5, ESP32, OAK-D Lite, 2D LiDAR, and BNO085 IMU.
- **Phase B (Light-Truck Utility Scale):** Scales to a 2.5–4.0 m mining/logging hexapod by replacing only `terra_hw_bridge` and updating YAML/Xacro physical parameters.

## Workspace Layout
```text
hexapod_ws/
├── AGENTS.md                        # Workspace rules, invariants, build/test commands
├── README.md                        # System overview & quickstart
├── docs/
│   ├── bom.md                       # Complete small-scale & scale-up BOM + budgets
│   └── references/                  # Auto-downloaded official PDFs & web reference index
├── scripts/
│   └── fetch_docs.py                # Datasheet downloader & reference index generator
└── src/
    ├── terra_interfaces/            # Custom .msg, .srv, .action definitions
    ├── terra_description/           # Parameterized Xacro/URDF, YAML dimensions, RViz2
    ├── terra_locomotion/            # (Phase 2) Leg IK/FK, Tripod/Ripple/Wave gaits, stabilizer
    ├── terra_manipulation/          # (Phase 3) 4-DoF crane IK, 3-finger gripper, PickAndStow
    ├── terra_sim_webots/            # (Phase 4) Webots rough-terrain physics simulation
    ├── terra_perception/            # (Phase 5) RGB-D object detection & 3D localization
    ├── terra_navigation/            # (Phase 5) EKF, slam_toolbox, holonomic Nav2, mission node
    └── terra_hw_bridge/             # (Phase 6) Abstract actuator interface & ESP32 firmware
```

## Quickstart (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
cd ~/hexapod_ws
source /opt/ros/jazzy/setup.bash

# Phase 0: Download hardware datasheets & build offline reference index
python3 scripts/fetch_docs.py

# Phase 1: Build interfaces & robot description
colcon build --symlink-install --packages-select terra_interfaces terra_description
source install/setup.bash

# Validate URDF
xacro src/terra_description/urdf/terra_hex.urdf.xacro > /tmp/terra_hex.urdf
check_urdf /tmp/terra_hex.urdf

# Launch interactive RViz 2 visualization with 0.5 m envelope markers
ros2 launch terra_description display_rviz.launch.py
```

See [About TERRA-HEX](ABOUT_TERRA_HEX.md) for an overview of the project vision and demos, [Webots Simulator Guide](docs/webots-simulator-guide.md) for running and driving the Phase 4 physics simulation, [AGENTS.md](AGENTS.md) for engineering invariants, and [docs/bom.md](docs/bom.md) for the full Bill of Materials and mass/torque/power analysis.
