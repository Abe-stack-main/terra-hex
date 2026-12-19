"""Gate 4 tests: Pure-Python Webots bridge, ROS 2 driver plugin smoke test, and boundary audit."""

from __future__ import annotations

import ast
import importlib
import math
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

from nav_msgs.msg import Odometry
import pytest
import rclpy
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from std_msgs.msg import Float64MultiArray

from terra_sim_webots.bridge_core import (
    CRANE_JOINT_NAMES,
    FOOT_SENSOR_NAMES,
    GRIPPER_DISTAL_JOINTS,
    GRIPPER_PROXIMAL_JOINTS,
    WebotsJointBridge,
    compute_camera_intrinsics,
    evaluate_foot_contacts,
    rpy_to_quaternion,
    sanitize_lidar_ranges,
    select_nearest_sample,
    world_point_to_base_link,
)
from terra_sim_webots.terra_webots_driver import TerraWebotsDriver

WS_SRC = Path(__file__).resolve().parents[2]
DIMS_YAML = WS_SRC / "terra_description" / "config" / "dimensions_05m.yaml"
SIM_YAML = WS_SRC / "terra_sim_webots" / "config" / "webots_params.yaml"
WEBOTS_URDF = WS_SRC / "terra_sim_webots" / "resource" / "terra_hex_webots.urdf"
PKG_PY_DIR = WS_SRC / "terra_sim_webots" / "terra_sim_webots"


def test_joint_bridge_initialization_and_clamping() -> None:
    bridge = WebotsJointBridge.from_yaml(DIMS_YAML)
    assert len(bridge.joint_names) == 28
    assert len(bridge.leg_joint_names) == 18

    # Initial leg stance & crane stowed pose
    init = bridge.targets
    assert init["fl_coxa_joint"] == pytest.approx(0.0)
    assert init["fl_femur_joint"] == pytest.approx(-0.0033)
    assert init["fl_tibia_joint"] == pytest.approx(-1.6365)
    assert init["crane_boom_pitch_joint"] == pytest.approx(1.350)
    assert init["gripper_finger_1_proximal_joint"] == pytest.approx(-0.200)
    assert init["gripper_finger_1_distal_joint"] == pytest.approx(0.55 * (-0.200) + 0.45)

    # Reject wrong length or NaN
    assert not bridge.apply_leg_command([0.0] * 17)
    assert not bridge.apply_leg_command([float("nan")] + [0.0] * 17)
    assert not bridge.apply_crane_command([0.0] * 4)
    assert not bridge.apply_crane_command([0.0, float("inf"), 0.0, 0.0, 0.0])

    # Clamp out-of-range leg command to YAML limits
    overshoot_legs = [5.0, 5.0, 5.0] * 6
    assert bridge.apply_leg_command(overshoot_legs)
    t = bridge.targets
    assert t["fl_coxa_joint"] == pytest.approx(0.8727)
    assert t["fl_femur_joint"] == pytest.approx(1.5708)
    assert t["fl_tibia_joint"] == pytest.approx(-0.2618)

    # Crane + 3-finger mimic expansion
    assert bridge.apply_crane_command([0.5, 1.0, -1.5, -0.3, -0.60])
    t = bridge.targets
    assert t["crane_base_yaw_joint"] == pytest.approx(0.5)
    assert t["crane_boom_pitch_joint"] == pytest.approx(1.0)
    assert t["crane_stick_pitch_joint"] == pytest.approx(-1.5)
    assert t["crane_wrist_pitch_joint"] == pytest.approx(-0.3)
    for p_name in GRIPPER_PROXIMAL_JOINTS:
        assert t[p_name] == pytest.approx(-0.60)
    for d_name in GRIPPER_DISTAL_JOINTS:
        assert t[d_name] == pytest.approx(0.55 * (-0.60) + 0.45)


def test_joint_state_snapshot_velocities_and_nan_resilience() -> None:
    bridge = WebotsJointBridge.from_yaml(DIMS_YAML)
    # First tick with NaN position falls back cleanly to initial position
    snap0 = bridge.build_joint_state_snapshot({"fl_coxa_joint": float("nan")}, dt_s=0.02)
    idx = snap0.names.index("fl_coxa_joint")
    assert snap0.positions[idx] == pytest.approx(0.0)
    assert snap0.velocities[idx] == pytest.approx(0.0)

    # Second tick computes exact finite-difference velocity
    snap1 = bridge.build_joint_state_snapshot(
        {"fl_coxa_joint": 0.04}, {"fl_coxa_joint": 1.25}, dt_s=0.02
    )
    assert snap1.positions[idx] == pytest.approx(0.04)
    assert snap1.velocities[idx] == pytest.approx(2.0)
    assert snap1.efforts[idx] == pytest.approx(1.25)


def test_sensor_conversion_utilities() -> None:
    qx, qy, qz, qw = rpy_to_quaternion(0.0, 0.0, math.pi / 2.0)
    assert math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) == pytest.approx(1.0)
    assert qz == pytest.approx(math.sin(math.pi / 4.0))
    assert qw == pytest.approx(math.cos(math.pi / 4.0))

    # LiDAR CW -> CCW reversal and clamping
    raw = [0.02, 1.5, float("nan"), 15.0, 2.5]
    ccw = sanitize_lidar_ranges(raw, min_range=0.1, max_range=12.0, reverse_for_ccw=True)
    assert ccw[0] == pytest.approx(2.5)
    assert math.isinf(ccw[1])
    assert math.isinf(ccw[2])
    assert ccw[3] == pytest.approx(1.5)
    assert math.isinf(ccw[4])

    # Camera intrinsics
    fx, fy, cx, cy = compute_camera_intrinsics(320, 240, math.pi / 2.0)
    assert fx == pytest.approx(160.0)
    assert fy == pytest.approx(160.0)
    assert cx == pytest.approx(160.0)
    assert cy == pytest.approx(120.0)

    # Foot contacts
    contacts = evaluate_foot_contacts({"fl_foot_bumper": 1.0, "rr_foot_bumper": float("nan")})
    assert contacts == [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    # World-to-base_link transform (90 deg yaw CCW around +Z) & sample range selector
    rot_90z = [0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    bx, by, bz = world_point_to_base_link((0.0, 0.27, 0.023), (0.0, 0.0, 0.145), rot_90z)
    assert (bx, by, bz) == pytest.approx((0.27, 0.0, -0.122))

    samples = [
        ("stowed_rock", (0.0, -0.05, 0.20), 0.045, 0.06),  # aft & above deck -> skipped
        ("far_rock", (0.0, 1.20, 0.023), 0.045, 0.06),
        ("near_rock", (0.0, 0.27, 0.023), 0.045, 0.06),
    ]
    cand = select_nearest_sample(
        (0.0, 0.0, 0.145),
        rot_90z,
        samples,
        turret_mount_xy=(0.075, 0.0),
        min_turret_radius_m=0.11,
        max_turret_radius_m=0.255,
    )
    assert cand is not None
    assert cand.name == "near_rock"
    assert cand.in_range is True


class _MockMotor:
    def __init__(self, initial: float = 0.0) -> None:
        self.position = initial
        self.velocity = 0.0
        self.torque_enabled = False

    def setVelocity(self, v: float) -> None:
        self.velocity = float(v)

    def setPosition(self, p: float) -> None:
        self.position = float(p)

    def enableTorqueFeedback(self, _ms: int) -> None:
        self.torque_enabled = True

    def getTorqueFeedback(self) -> float:
        return 0.42


class _MockPositionSensor:
    def __init__(self, motor: _MockMotor) -> None:
        self._motor = motor
        self.enabled = False

    def enable(self, _ms: int) -> None:
        self.enabled = True

    def getValue(self) -> float:
        return self._motor.position


class _MockInertialUnit:
    def enable(self, _ms: int) -> None:
        pass

    def getRollPitchYaw(self) -> list[float]:
        return [0.05, -0.03, 0.20]


class _MockVec3Sensor:
    def __init__(self, vals: list[float]) -> None:
        self._vals = vals

    def enable(self, _ms: int) -> None:
        pass

    def getValues(self) -> list[float]:
        return list(self._vals)


class _MockLidar:
    def enable(self, _ms: int) -> None:
        pass

    def getRangeImage(self) -> list[float]:
        return [2.0] * 360

    def getFov(self) -> float:
        return 2.0 * math.pi

    def getMinRange(self) -> float:
        return 0.08

    def getMaxRange(self) -> float:
        return 12.0


class _MockCamera:
    def enable(self, _ms: int) -> None:
        pass

    def getWidth(self) -> int:
        return 16

    def getHeight(self) -> int:
        return 12

    def getFov(self) -> float:
        return 1.204

    def getImage(self) -> bytes:
        return bytes([128] * (16 * 12 * 4))


class _MockDepthCamera:
    def enable(self, _ms: int) -> None:
        pass

    def getWidth(self) -> int:
        return 16

    def getHeight(self) -> int:
        return 12

    def getRangeImage(self) -> list[float]:
        return [1.25] * (16 * 12)


class _MockTouchSensor:
    def __init__(self, value: float) -> None:
        self._val = value

    def enable(self, _ms: int) -> None:
        pass

    def getValue(self) -> float:
        return self._val


class _MockWebotsRobot:
    def __init__(self) -> None:
        bridge = WebotsJointBridge.from_yaml(DIMS_YAML)
        self.devices: dict[str, object] = {}
        self.motors: dict[str, _MockMotor] = {}
        for spec in bridge.joint_specs:
            m = _MockMotor(spec.initial_position)
            self.motors[spec.name] = m
            self.devices[spec.name] = m
            self.devices[spec.sensor_name] = _MockPositionSensor(m)
        self.devices["imu_orientation"] = _MockInertialUnit()
        self.devices["imu_gyro"] = _MockVec3Sensor([0.01, -0.02, 0.03])
        self.devices["imu_accel"] = _MockVec3Sensor([0.0, 0.0, 9.81])
        self.devices["gps_ground_truth"] = _MockVec3Sensor([0.12, -0.04, 0.145])
        self.devices["lidar_2d"] = _MockLidar()
        self.devices["camera_rgb"] = _MockCamera()
        self.devices["camera_depth"] = _MockDepthCamera()
        for idx, sname in enumerate(FOOT_SENSOR_NAMES):
            self.devices[sname] = _MockTouchSensor(1.0 if idx % 2 == 0 else 0.0)

    def getBasicTimeStep(self) -> float:
        return 20.0

    def getDevice(self, name: str):
        return self.devices[name]


def test_terra_webots_driver_ros2_loop_end_to_end() -> None:
    if not rclpy.ok():
        rclpy.init(args=None)

    mock_robot = _MockWebotsRobot()
    driver = TerraWebotsDriver()
    driver.init(
        SimpleNamespace(robot=mock_robot),
        {
            "config_file": str(DIMS_YAML),
            "sim_params_file": str(SIM_YAML),
            "use_sim_time": False,
        },
    )

    probe = rclpy.create_node("terra_webots_driver_test_probe")
    received: dict[str, object] = {}

    probe.create_subscription(JointState, "/joint_states", lambda m: received.__setitem__("js", m), 10)
    probe.create_subscription(Imu, "/imu/data", lambda m: received.__setitem__("imu", m), 10)
    probe.create_subscription(LaserScan, "/scan", lambda m: received.__setitem__("scan", m), 10)
    probe.create_subscription(Image, "/camera/color/image_raw", lambda m: received.__setitem__("rgb", m), 10)
    probe.create_subscription(CameraInfo, "/camera/color/camera_info", lambda m: received.__setitem__("info", m), 10)
    probe.create_subscription(Image, "/camera/depth/image_rect_raw", lambda m: received.__setitem__("depth", m), 10)
    probe.create_subscription(Float64MultiArray, "/sim/foot_contacts", lambda m: received.__setitem__("contacts", m), 10)
    probe.create_subscription(Odometry, "/sim/ground_truth_odom", lambda m: received.__setitem__("gt", m), 10)

    leg_pub = probe.create_publisher(Float64MultiArray, "/terra/leg_joint_commands", 10)
    crane_pub = probe.create_publisher(Float64MultiArray, "/terra/crane_joint_commands", 10)

    try:
        # Send valid leg + crane/gripper commands and spin both nodes
        leg_msg = Float64MultiArray(data=[0.12, 0.05, -1.55] * 6)
        crane_msg = Float64MultiArray(data=[0.35, 0.90, -1.40, -0.45, -0.50])
        for _ in range(12):
            leg_pub.publish(leg_msg)
            crane_pub.publish(crane_msg)
            driver.step()
            for _ in range(8):
                rclpy.spin_once(probe, timeout_sec=0.005)

        # Verify motors updated to commanded positions (including 3-finger mimic)
        assert mock_robot.motors["fl_coxa_joint"].position == pytest.approx(0.12)
        assert mock_robot.motors["rr_tibia_joint"].position == pytest.approx(-1.55)
        assert mock_robot.motors["crane_base_yaw_joint"].position == pytest.approx(0.35)
        assert mock_robot.motors["gripper_finger_2_proximal_joint"].position == pytest.approx(-0.50)
        assert mock_robot.motors["gripper_finger_3_distal_joint"].position == pytest.approx(
            0.55 * (-0.50) + 0.45
        )

        # Verify all expected ROS 2 topics published valid messages
        assert "js" in received and len(received["js"].name) == 28
        assert "imu" in received and received["imu"].header.frame_id == "imu_link"
        assert "scan" in received and len(received["scan"].ranges) == 360
        assert "rgb" in received and received["rgb"].encoding == "bgra8"
        assert "info" in received and received["info"].width == 16
        assert "depth" in received and received["depth"].encoding == "32FC1"
        assert "contacts" in received and list(received["contacts"].data) == [1.0, 0.0, 1.0, 0.0, 1.0, 0.0]
        assert "gt" in received and received["gt"].pose.pose.position.z == pytest.approx(0.145)
    finally:
        probe.destroy_node()
        driver._node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_webots_urdf_plugin_reference_is_importable() -> None:
    root = ET.fromstring(WEBOTS_URDF.read_text(encoding="utf-8"))
    plugin = root.find("./webots/plugin")
    assert plugin is not None
    plugin_type = plugin.attrib["type"]
    mod_name, cls_name = plugin_type.rsplit(".", 1)
    mod = importlib.import_module(mod_name)
    cls = getattr(mod, cls_name)
    assert callable(getattr(cls, "init", None))
    assert callable(getattr(cls, "step", None))


def test_strict_cross_package_boundary_rule() -> None:
    """Enforce AGENTS.md §2: no internal Python imports from sibling TERRA packages."""
    forbidden = {
        "terra_locomotion",
        "terra_manipulation",
        "terra_perception",
        "terra_navigation",
        "terra_hw_bridge",
        "terra_description",
    }
    for py_file in PKG_PY_DIR.glob("*.py"):
        tree = ast.parse(py_file.read_text(encoding="utf-8"), filename=str(py_file))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    top = alias.name.split(".")[0]
                    assert top not in forbidden, f"{py_file.name} illegally imports {alias.name}"
            elif isinstance(node, ast.ImportFrom) and node.module:
                top = node.module.split(".")[0]
                assert top not in forbidden, f"{py_file.name} illegally imports {node.module}"
