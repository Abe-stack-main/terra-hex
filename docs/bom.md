# TERRA-HEX Bill of Materials (BOM) & Engineering Budgets

**Target Prototype (Phase A):** `0.50 × 0.50 × 0.50 m` nominal operating/stowed envelope  
**Target Dry Mass:** ~3.5 kg | **Payload Capacity:** 1.5 kg | **Max Gross Mass:** 5.0 kg  
**Scale-Up Target (Phase B):** 2.5–4.0 m light-truck utility hexapod (mining, quarry sample retrieval, selective logging)

---

## 1. Small-Scale Prototype BOM & Scale-Up Mapping

### A. Mechanical Structure (Easy-to-Produce Prototyping Parts)

| Item | Specification | Qty | Est. Cost (USD) | Purpose / Notes | Scale-Up Equivalent (Light Truck) |
| --- | --- | --- | --- | --- | --- |
| Chassis Decks | 4 mm Laser-cut Birch Plywood / 3 mm 6061-T6 Al / 4 mm PETG | 2 | \$25 | Top & bottom octagonal decks (240 × 180 mm) | Welded tubular steel / 6061-T6 spaceframe |
| Structural Legs, Arm & 3-Finger Gripper | FDM 3D-printed **PETG or ASA** (40% gyroid infill, 4 walls) | ~2 kg spool | \$50 | Coxa/femur/tibia links, crane boom/stick/wrist, 3-finger adaptive claw, removable cargo bin (~0.78 kg net printed mass) | CNC plate steel / cast aluminum booms & hardened steel 3-tine grapple |
| Foot Pads | 3D-printed **TPU 95A** or silicone rubber end-caps | 6 | \$15 | High-friction outdoor traction + passive shock damping | Vulcanized rubber / cleated steel grouser pads |
| Hardware & Bearings | M3/M4 stainless hex bolts, locknuts, brass heat-set inserts, 6802/608ZZ flanged bearings, 45 mm M4 standoffs | 1 kit | \$45 | Dual-supported servo horn idler bearings (critical for femur & boom bending loads) | Tapered roller bearings & hardened pivot pins |
| Gripper Elastic Tendons | 1.5 mm braided Dyneema cord + light extension springs | 1 set | \$15 | Passive underactuated finger compliance for uneven rocks/logs | Hydraulic parallel-link / pressure-compensated grapple |

### B. Actuators (Modular Daisy-Chain Architecture)

| Item | Specification | Qty | Est. Cost (USD) | Purpose / Notes | Scale-Up Equivalent |
| --- | --- | --- | --- | --- | --- |
| Leg & Crane Servos | **Feetech STS3215** (12 V, 30 kg·cm / 2.94 N·m stall, 12-bit magnetic encoder, 1 Mbps TTL serial bus, load/temp/position feedback) | 23 (+2 spares) | \$460 (\$500 w/ spares) | 18 for legs (6×3) + 4 for crane arm + 1 for 3-finger gripper drive | High-torque brushless planetary actuators (CANopen) or proportional electro-hydraulic cylinders |
| Servo Driver / Bus Board | Waveshare Bus Servo Adapter (UART-to-TTL half-duplex) or ESP32 Servo Driver Board | 2 | \$24 | Split into Left/Right + Arm buses for 200 Hz bandwidth & fault isolation | Industrial CANopen / EtherCAT hydraulic valve manifold |

### C. Compute, Control & Perception

| Item | Specification | Qty | Est. Cost (USD) | Purpose / Notes | Scale-Up Equivalent |
| --- | --- | --- | --- | --- | --- |
| High-Level SBC | **Raspberry Pi 5 (8 GB RAM)** + Active Cooler + 64 GB A2 microSD / NVMe HAT | 1 | \$110 | Runs ROS 2 Jazzy, Nav2, MoveIt 2, OpenCV/YOLO | Ruggedized industrial x86/Jetson AGX Orin (IP67) |
| Real-Time Low-Level MCU | **ESP32-WROOM-32 DevKit** | 1 | \$10 | Deterministic 200 Hz servo bus polling, foot contact sensing, hardware E-stop watchdog | Automotive safety PLC / STM32H7 CANopen controller |
| RGB-D AI Camera | **Luxonis OAK-D Lite** (USB-C, onboard VPU for YOLO + stereo depth) | 1 | \$150 | Offloads neural vision inference from Pi 5 CPU | Dual IP67 stereo depth + thermal industrial cameras |
| 2D LiDAR | **LDRobot LD19** (preferred outdoors) or **SLAMTEC RPLIDAR A1M8** (360° ToF/triangulation) | 1 | \$90 | 360° SLAM & obstacle avoidance; mount underslung/front-low for crane clearance | 3D Solid-State / 32-channel automotive LiDAR (Ouster/Livox) |
| 9-DoF IMU | **Bosch BNO085** (or **BNO055**) breakout (I2C/SPI) | 1 | \$25 | Onboard fused quaternion for slope leveling & EKF | Industrial tactical-grade MEMS IMU + RTK-GNSS |
| Foot Contact Sensors | Waterproof tactile microswitches or 10 mm FSRs (optional Phase 2) | 6 | \$18 | Terrain-adaptive swing termination on rocky ground | Hydraulic pressure / inline strain-gauge load cells |

### D. Power & Safety

| Item | Specification | Qty | Est. Cost (USD) | Purpose / Notes | Scale-Up Equivalent |
| --- | --- | --- | --- | --- | --- |
| Main Battery | **3S (11.1 V) 5000–6000 mAh LiPo** (≥30C, XT60) | 1 | \$55 | Direct 11.1–12.6 V bus matches STS3215 rated voltage | 48–400 V LiFePO4 traction pack or diesel-electric genset |
| Logic Buck Converter | 12 V → **5 V / 5 A USB-C PD** step-down regulator | 1 | \$18 | Clean, brownout-proof power for Raspberry Pi 5 & sensors | Isolated industrial DC-DC converter (24 V / 12 V / 5 V) |
| Power Distribution & Safety | XT60 PDB + **40 A inline fuse** + physical **E-Stop rocker/mushroom switch** + LiPo voltage alarm | 1 | \$25 | Mandatory hardware cut-off for all actuator power | Contactor safety relay + dual-channel wireless & physical E-stop |

**Estimated Prototype Total (excluding spares):** **~\$1,135 USD** (~\$1,175 USD with 2 spare STS3215 servos).

---

## 2. Mass Budget

| Subsystem | Est. Mass (kg) | Notes |
| --- | --- | --- |
| Twin Chassis Decks (4 mm birch / PETG) | 0.22 | Ribbed/lightened octagonal plates (240 × 180 mm) |
| 3D-Printed Legs, Crane, 3-Finger Gripper & Cargo Bay | 0.78 | Net printed PETG/ASA mass (use ribbed trusses to stay ≤ 0.80 kg) |
| TPU Foot Pads, Bearings, Standoffs, Fasteners & Tendons | 0.22 | Includes dual-supported flanged idler bearings |
| Actuators (23× STS3215 @ 55 g) + Horns & Harnesses | 1.32 | 1.265 kg bare servos + ~55 g cables/horns |
| Compute & Sensors (Pi 5, ESP32, OAK-D Lite, LD19, BNO085) | 0.36 | Includes active cooler & sensor mounts |
| Battery (3S 5500 mAh LiPo) + Buck + PDB + E-Stop | 0.48 | Mounted centered low inside twin deck for low CoM |
| Contingency (wiring, zip ties, heat-set inserts) | 0.12 | ~3.5% margin |
| **Total Prototype Dry Mass** | **3.50 kg** | Matches target specification |
| **Rear Cargo Bay Payload Capacity** | **1.50 kg** | Max ~0.35 kg per single crane pick; 1.50 kg cumulative cargo |
| **Max Gross Operating Mass** | **5.00 kg** | Used for worst-case torque & structural verification |

---

## 3. Torque & Structural Margin Analysis

Feetech STS3215 rated performance at 12 V: **2.94 N·m stall torque** (~1.0–1.2 N·m recommended continuous duty to prevent thermal derating).

### 3.1 Leg Femur Static Torque (`L1 = 42 mm`, nominal reach `r ≈ 137 mm` → femur lever arm `0.095 m`)

| Load Case | Gait (Stance Legs) | Load / Stance Leg | Static Femur Torque | % of Stall (2.94 N·m) | Operating Guidance |
| --- | --- | --- | --- | --- | --- |
| Dry (3.5 kg / 34.3 N) | Tripod (3) | 11.4 N | 1.09 N·m | 37% | Nominal fast flat traversal |
| Dry (3.5 kg / 34.3 N) | Ripple (4) | 8.6 N | 0.82 N·m | 28% | Uneven gravel/dirt |
| Dry (3.5 kg / 34.3 N) | Wave (5) | 6.9 N | 0.65 N·m | 22% | Steep inclines (15°–25°) |
| Loaded (5.0 kg / 49.1 N) | Tripod (3) | 16.4 N | 1.55 N·m | 53% | Short level bursts only; avoid slopes |
| Loaded (5.0 kg / 49.1 N) | Ripple (4) | 12.3 N | 1.17 N·m | 40% | Standard loaded traversal |
| Loaded (5.0 kg / 49.1 N) | Wave (5) | 9.8 N | 0.93 N·m | 32% | **Mandatory** for heavy cargo (>0.5 kg) & slopes |

### 3.2 Crane Arm `boom_pitch` Torque (Full Horizontal Extension ≈ 0.365 m)
- Distal arm self-weight (3 distal servos ~0.165 kg + printed links ~0.15 kg = 0.315 kg at ~0.19 m CoM): **0.59 N·m**.
- Grasping a **0.30 kg** sample rock/log at 0.365 m reach: `0.30 × 9.81 × 0.365 = 1.07 N·m`.
- Combined worst-case static `boom_pitch` torque: **1.66 N·m** (~56% stall). Keep single-object pick mass ≤ 0.35 kg and command smooth trapezoidal velocity profiles; accumulate up to 1.50 kg across multiple picks inside the rear cargo bay.

---

## 4. Electrical Power Budget

| Rail / Subsystem | Voltage | Typical Power / Current | Peak Power / Current | Notes |
| --- | --- | --- | --- | --- |
| Raspberry Pi 5 + Cooler | 5 V | 10 W (2.0 A @ 5 V) | 15 W (3.0 A @ 5 V) | Powered via dedicated 5 V / 5 A buck |
| OAK-D Lite + LiDAR + ESP32 + IMU | 5 V | 6 W (1.2 A @ 5 V) | 9 W (1.8 A @ 5 V) | Shares 5 V / 5 A buck (~4.8 A peak < 5 A rating) |
| **Total Logic Load (on 3S bus @ 90% eff.)** | **11.1 V** | **~18 W (~1.6 A)** | **~27 W (~2.4 A)** | Isolated from servo brownouts |
| 23× STS3215 Servo Bus (walking + crane) | 11.1 V | 45 W (~4.1 A avg) | 180–250 W (16–22 A) | Protected by **40 A inline fuse** + software load limits |
| **Total System Draw** | **11.1 V** | **~63 W (~5.7 A)** | **~275 W (~25 A)** | **~45–55 min** active mission on 3S 5500 mAh (61 Wh) |

---

## 5. 3D-Printing & Fabrication Notes

- **Filament:** **PETG** (good outdoor UV/moisture resistance, easy to print) or **ASA** (higher heat deflection for hot sun & warm servo housings). Avoid PLA for structural joints near warm STS3215 servos.
- **Slicer Settings:** 0.4 mm nozzle, 0.2 mm layer height, **4 perimeters/walls**, **40% gyroid infill**, 5 top/bottom layers. Orient femur and crane boom links flat on the build plate so layer lines run parallel to primary bending stresses.
- **Bearings & Fasteners:** Every femur and crane boom pivot MUST use a **double-shear clevis with a flanged 6802/608ZZ idler bearing** opposite the servo horn—never cantilever heavy legs solely on the servo output spline.
- **Inserts:** Use M3/M4 brass heat-set inserts on all recurring assembly joints (deck standoffs, cargo-bay latch, sensor brackets).
- **Cargo Bay:** Print with flared upper guide lips (+15° funnel flare) and a dovetail quick-swap latch on the aft upper deck so the bin swaps cleanly for auxiliary batteries, winches, or sensor pods.
