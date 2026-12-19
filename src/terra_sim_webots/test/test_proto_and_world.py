"""Gate 4 tests: Webots R2025a PROTO/world syntax, URDF parity, and Phase B scale invariance."""

from __future__ import annotations

import copy
from pathlib import Path
import re
import subprocess
import xml.etree.ElementTree as ET

import pytest
import yaml

from terra_sim_webots.bridge_core import FOOT_SENSOR_NAMES, WebotsJointBridge
from terra_sim_webots.proto_builder import (
    build_proving_ground_world,
    build_terra_hex_proto,
    compute_robot_mass_summary,
)

WS_SRC = Path(__file__).resolve().parents[2]
DIMS_YAML = WS_SRC / "terra_description" / "config" / "dimensions_05m.yaml"
URDF_XACRO = WS_SRC / "terra_description" / "urdf" / "terra_hex.urdf.xacro"
SIM_YAML = WS_SRC / "terra_sim_webots" / "config" / "webots_params.yaml"
PROTO_PATH = WS_SRC / "terra_sim_webots" / "protos" / "TerraHex.proto"
WORLD_PATH = WS_SRC / "terra_sim_webots" / "worlds" / "terra_proving_ground.wbt"


def _assert_balanced_vrml(text: str) -> None:
    """Verify every `{}` and `[]` delimiter in VRML text is properly balanced."""
    stack: list[str] = []
    pairs = {"}": "{", "]": "["}
    in_string = False
    for line in text.splitlines():
        for ch in line:
            if ch == '"':
                in_string = not in_string
                continue
            if in_string:
                continue
            if ch == "#":
                break
            if ch in ("{", "["):
                stack.append(ch)
            elif ch in pairs:
                assert stack and stack[-1] == pairs[ch], f"Unmatched '{ch}' in VRML"
                stack.pop()
    assert not in_string, "Unterminated string literal in VRML"
    assert not stack, f"Unclosed VRML delimiters: {stack}"


def test_checked_in_proto_and_world_match_yaml_and_are_valid_vrml() -> None:
    dims = yaml.safe_load(DIMS_YAML.read_text(encoding="utf-8"))
    sim_cfg = yaml.safe_load(SIM_YAML.read_text(encoding="utf-8"))

    proto_text = PROTO_PATH.read_text(encoding="utf-8")
    world_text = WORLD_PATH.read_text(encoding="utf-8")

    assert proto_text.startswith("#VRML_SIM R2025a utf8\n")
    assert world_text.startswith("#VRML_SIM R2025a utf8\n")
    _assert_balanced_vrml(proto_text)
    _assert_balanced_vrml(world_text)

    # Checked-in assets must match deterministic regeneration from YAML
    assert proto_text == build_terra_hex_proto(dims)
    assert world_text == build_proving_ground_world(dims, sim_cfg)
    assert 'EXTERNPROTO "../protos/TerraHex.proto"' in world_text
    assert 'controller "<extern>"' in world_text


def test_proto_joints_and_sensors_match_compiled_urdf() -> None:
    proto_text = PROTO_PATH.read_text(encoding="utf-8")
    bridge = WebotsJointBridge.from_yaml(DIMS_YAML)
    expected_joints = set(bridge.joint_names)
    assert len(expected_joints) == 28

    # Check compiled Xacro URDF revolute joints match 1-to-1
    res = subprocess.run(
        ["xacro", str(URDF_XACRO), f"config_file:={DIMS_YAML}"],
        capture_output=True,
        text=True,
        check=True,
    )
    root = ET.fromstring(res.stdout)
    urdf_revolute = {
        j.attrib["name"]
        for j in root.findall("joint")
        if j.attrib.get("type") == "revolute"
    }
    assert urdf_revolute == expected_joints

    # Check every revolute joint has both a RotationalMotor and PositionSensor in TerraHex.proto
    motor_names = set(re.findall(r'RotationalMotor\s*\{\s*name\s+"([^"]+)"', proto_text))
    sensor_names = set(re.findall(r'PositionSensor\s*\{\s*name\s+"([^"]+)"', proto_text))
    assert motor_names == expected_joints
    assert sensor_names == {f"{j}_sensor" for j in expected_joints}

    # Check all onboard sensors and 6 foot TouchSensor bumpers
    for required_device in (
        "imu_orientation",
        "imu_gyro",
        "imu_accel",
        "gps_ground_truth",
        "lidar_2d",
        "camera_rgb",
        "camera_depth",
        *FOOT_SENSOR_NAMES,
    ):
        assert f'name "{required_device}"' in proto_text


def test_mass_summary_matches_phase_a_budget() -> None:
    dims = yaml.safe_load(DIMS_YAML.read_text(encoding="utf-8"))
    summary = compute_robot_mass_summary(dims)
    assert 3.0 < summary.total_robot_mass_kg < 4.2
    assert summary.body_rigid_mass_kg < summary.total_robot_mass_kg
    # Combined chassis+cargo+sensors CoM stays cleanly inside chassis envelope
    cx, cy, cz = summary.body_com_xyz
    assert abs(cx) < float(dims["chassis"]["length"]) * 0.25
    assert abs(cy) < 1e-6
    assert abs(cz) < float(dims["chassis"]["height"])


def test_phase_b_six_x_scale_invariance() -> None:
    dims = yaml.safe_load(DIMS_YAML.read_text(encoding="utf-8"))
    sim_cfg = yaml.safe_load(SIM_YAML.read_text(encoding="utf-8"))

    scale = 6.0
    mass_scale = scale ** 3
    scaled = copy.deepcopy(dims)

    for key in ("length", "width", "height", "deck_thickness", "ground_clearance", "base_link_z",
                "upper_deck_z_local", "lower_deck_z_local", "standoff_radius"):
        scaled["chassis"][key] *= scale
    scaled["chassis"]["mass"] *= mass_scale

    for key in ("length", "width", "height", "wall_thickness", "mount_x", "mount_y", "mount_z",
                "drop_target_x", "drop_target_y", "drop_target_z"):
        scaled["cargo_bay"][key] *= scale
    scaled["cargo_bay"]["mass"] *= mass_scale
    scaled["cargo_bay"]["max_payload_mass"] *= mass_scale

    for key in ("l1_coxa", "l2_femur", "l3_tibia", "nominal_radial_reach", "foot_radius",
                "coxa_radius", "femur_width", "femur_thickness", "tibia_radius"):
        scaled["legs"][key] *= scale
    for key in ("coxa_mass", "femur_mass", "tibia_mass"):
        scaled["legs"][key] *= mass_scale
    scaled["legs"]["servo_effort_limit"] *= scale ** 4
    for m in scaled["legs"]["mounts"].values():
        m["x"] *= scale
        m["y"] *= scale
        m["z"] *= scale

    for key in ("mount_x", "mount_y", "mount_z", "turret_height", "turret_radius",
                "l_boom", "l_stick", "l_wrist", "link_width", "link_thickness"):
        scaled["crane"][key] *= scale
    for key in ("turret_mass", "boom_mass", "stick_mass", "wrist_mass"):
        scaled["crane"][key] *= mass_scale
    scaled["crane"]["servo_effort_limit"] *= scale ** 4

    for key in ("palm_radius", "palm_length", "finger_radial_offset", "proximal_length",
                "distal_length", "finger_width", "finger_thickness", "tcp_offset_x"):
        scaled["gripper"][key] *= scale
    for key in ("palm_mass", "proximal_mass", "distal_mass"):
        scaled["gripper"][key] *= mass_scale
    scaled["gripper"]["effort_limit"] *= scale ** 4

    for sensor_name in ("imu", "lidar", "camera"):
        s = scaled["sensors"][sensor_name]
        s["x"] *= scale
        s["y"] *= scale
        s["z"] *= scale
        s["mass"] *= mass_scale
    scaled["sensors"]["lidar"]["radius"] *= scale
    scaled["sensors"]["lidar"]["height"] *= scale
    for key in ("length", "width", "height"):
        scaled["sensors"]["camera"][key] *= scale

    proto_b = build_terra_hex_proto(scaled)
    world_b = build_proving_ground_world(scaled, sim_cfg)
    _assert_balanced_vrml(proto_b)
    _assert_balanced_vrml(world_b)

    expected_base_z = float(scaled["chassis"]["base_link_z"])
    assert f"translation  0 0 {expected_base_z:.6f}".rstrip("0").rstrip(".") in proto_b
    assert f"translation 0 0 {expected_base_z:.6f}".rstrip("0").rstrip(".") in world_b

    # Verify total mass scales cubically
    m_a = compute_robot_mass_summary(dims).total_robot_mass_kg
    m_b = compute_robot_mass_summary(scaled).total_robot_mass_kg
    assert m_b == pytest.approx(m_a * mass_scale, rel=1e-2)
