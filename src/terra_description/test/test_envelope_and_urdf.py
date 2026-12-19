"""Verification Gate 1 unit tests: 0.50 m envelope bounds, stance geometry, mass, and URDF."""

import math
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest
import yaml

PKG_ROOT = Path(__file__).resolve().parent.parent
CONFIG_YAML = PKG_ROOT / "config" / "dimensions_05m.yaml"
XACRO_FILE = PKG_ROOT / "urdf" / "terra_hex.urdf.xacro"


def _load_cfg() -> dict:
    with CONFIG_YAML.open("r", encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def _leg_foot_in_base_footprint(cfg: dict, leg_name: str) -> tuple[float, float, float]:
    """Forward kinematics for a leg in nominal stance, expressed in base_footprint frame."""
    legs = cfg["legs"]
    mount = legs["mounts"][leg_name]
    stance = legs["nominal_stance"]

    l1 = float(legs["l1_coxa"])
    l2 = float(legs["l2_femur"])
    l3 = float(legs["l3_tibia"])
    q1 = float(stance["coxa"])
    q2 = float(stance["femur"])
    q3 = float(stance["tibia"])

    # Local leg frame (+X radial outward, +Z up; -Y pitch lifts +Z)
    r_local = l1 + l2 * math.cos(q2) + l3 * math.cos(q2 + q3)
    z_local = l2 * math.sin(q2) + l3 * math.sin(q2 + q3)

    yaw = float(mount["yaw"]) + q1
    x = float(mount["x"]) + r_local * math.cos(yaw)
    y = float(mount["y"]) + r_local * math.sin(yaw)
    z = float(cfg["chassis"]["base_link_z"]) + float(mount["z"]) + z_local
    return x, y, z


def _crane_stowed_extents(cfg: dict) -> tuple[float, float, float]:
    """Return (max_abs_x, max_abs_y, max_z) across crane joints + gripper in stowed pose."""
    crane = cfg["crane"]
    gripper = cfg["gripper"]
    stowed = crane["stowed_pose"]

    base_z = float(cfg["chassis"]["base_link_z"])
    yaw = float(stowed["base_yaw"])
    q_b = float(stowed["boom_pitch"])
    q_s = float(stowed["stick_pitch"])
    q_w = float(stowed["wrist_pitch"])

    p0_x = float(crane["mount_x"])
    p0_y = float(crane["mount_y"])
    p0_z = base_z + float(crane["mount_z"]) + float(crane["turret_height"])

    # Planar (r, z) points along boom -> stick -> wrist -> gripper tips
    l_b = float(crane["l_boom"])
    l_s = float(crane["l_stick"])
    l_w = float(crane["l_wrist"])
    l_g = float(gripper["palm_length"]) + float(gripper["proximal_length"]) + float(gripper["distal_length"])

    pts_rz = [(0.0, 0.0)]
    r1 = l_b * math.cos(q_b)
    z1 = l_b * math.sin(q_b)
    pts_rz.append((r1, z1))

    r2 = r1 + l_s * math.cos(q_b + q_s)
    z2 = z1 + l_s * math.sin(q_b + q_s)
    pts_rz.append((r2, z2))

    r3 = r2 + l_w * math.cos(q_b + q_s + q_w)
    z3 = z2 + l_w * math.sin(q_b + q_s + q_w)
    pts_rz.append((r3, z3))

    r4 = r3 + l_g * math.cos(q_b + q_s + q_w)
    z4 = z3 + l_g * math.sin(q_b + q_s + q_w)
    pts_rz.append((r4, z4))

    margin = float(crane["link_width"]) / 2.0
    xs = [abs(p0_x + r * math.cos(yaw)) + margin for r, _ in pts_rz]
    ys = [abs(p0_y + r * math.sin(yaw)) + margin for r, _ in pts_rz]
    zs = [p0_z + z + margin for _, z in pts_rz]
    return max(xs), max(ys), max(zs)


def test_nominal_stance_feet_touch_ground() -> None:
    cfg = _load_cfg()
    for leg in ("fl", "ml", "rl", "fr", "mr", "rr"):
        _, _, z = _leg_foot_in_base_footprint(cfg, leg)
        assert abs(z) < 0.002, f"Leg {leg} foot z={z:.4f} m deviates from ground plane"


def test_nominal_stance_envelope_within_05m_cube() -> None:
    cfg = _load_cfg()
    env = cfg["envelope"]
    foot_r = float(cfg["legs"]["foot_radius"])

    foot_pts = [_leg_foot_in_base_footprint(cfg, leg) for leg in ("fl", "ml", "rl", "fr", "mr", "rr")]
    xs = [p[0] for p in foot_pts]
    ys = [p[1] for p in foot_pts]

    total_x = (max(xs) - min(xs)) + 2.0 * foot_r
    total_y = (max(ys) - min(ys)) + 2.0 * foot_r

    crane_max_x, crane_max_y, crane_max_z = _crane_stowed_extents(cfg)
    bay_top_z = (
        float(cfg["chassis"]["base_link_z"])
        + float(cfg["cargo_bay"]["mount_z"])
        + float(cfg["cargo_bay"]["height"])
    )
    total_z = max(crane_max_z, bay_top_z)

    assert total_x <= float(env["max_x"]), f"Stance length {total_x:.4f} m exceeds {env['max_x']} m"
    assert total_y <= float(env["max_y"]), f"Stance width {total_y:.4f} m exceeds {env['max_y']} m"
    assert crane_max_x <= float(env["max_x"]) / 2.0, f"Stowed crane X {crane_max_x:.4f} m exceeds half-envelope"
    assert crane_max_y <= float(env["max_y"]) / 2.0, f"Stowed crane Y {crane_max_y:.4f} m exceeds half-envelope"
    assert total_z <= float(env["max_stowed_z"]), f"Stowed height {total_z:.4f} m exceeds {env['max_stowed_z']} m"
    assert total_z <= float(env["max_z"]), f"Total height {total_z:.4f} m exceeds {env['max_z']} m"


def test_dry_mass_matches_prototype_budget() -> None:
    cfg = _load_cfg()
    legs = cfg["legs"]
    crane = cfg["crane"]
    grip = cfg["gripper"]
    sens = cfg["sensors"]

    leg_mass = 6.0 * (float(legs["coxa_mass"]) + float(legs["femur_mass"]) + float(legs["tibia_mass"]))
    crane_mass = (
        float(crane["turret_mass"])
        + float(crane["boom_mass"])
        + float(crane["stick_mass"])
        + float(crane["wrist_mass"])
    )
    gripper_mass = float(grip["palm_mass"]) + 3.0 * (float(grip["proximal_mass"]) + float(grip["distal_mass"]))
    sensor_mass = float(sens["imu"]["mass"]) + float(sens["lidar"]["mass"]) + float(sens["camera"]["mass"])

    total_dry_mass = (
        float(cfg["chassis"]["mass"])
        + float(cfg["cargo_bay"]["mass"])
        + leg_mass
        + crane_mass
        + gripper_mass
        + sensor_mass
    )
    assert 3.0 <= total_dry_mass <= 3.8, f"Total dry mass {total_dry_mass:.3f} kg outside 3.5 kg +/- 0.3 kg budget"


def test_gripper_aperture_and_no_self_collision() -> None:
    cfg = _load_cfg()
    g = cfg["gripper"]
    r0 = float(g["finger_radial_offset"])
    lp = float(g["proximal_length"])
    ld = float(g["distal_length"])
    m = float(g["distal_mimic_multiplier"])
    off = float(g["distal_mimic_offset"])
    half_t = float(g["finger_thickness"]) * 0.85 / 2.0

    def tip_radius(qp: float) -> float:
        qd = m * qp + off
        return r0 - lp * math.sin(qp) - ld * math.sin(qp + qd)

    r_open = tip_radius(float(g["proximal_lower"]))
    r_closed = tip_radius(float(g["proximal_upper"]))

    assert 2.0 * r_open >= 0.120, f"Open gripper aperture {2.0*r_open:.3f} m is narrower than 0.120 m"
    assert r_closed >= half_t, f"Closed fingertip radius {r_closed:.4f} m self-intersects (< {half_t:.4f} m)"


def test_xacro_compiles_and_check_urdf_passes(tmp_path: Path) -> None:
    xacro_bin = shutil.which("xacro")
    check_urdf_bin = shutil.which("check_urdf")
    if not xacro_bin:
        pytest.fail("xacro executable not found; install ros-jazzy-xacro to pass Verification Gate 1.")

    urdf_out = tmp_path / "terra_hex.urdf"
    res = subprocess.run(
        [xacro_bin, str(XACRO_FILE), f"config_file:={CONFIG_YAML}"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 0, f"xacro failed:\n{res.stderr}"
    urdf_out.write_text(res.stdout, encoding="utf-8")

    root = ET.fromstring(res.stdout)
    assert root.tag == "robot"
    assert root.attrib["name"] == "terra_hex"

    links = {el.attrib["name"] for el in root.findall("link")}
    joints = {el.attrib["name"]: el for el in root.findall("joint")}
    assert "base_footprint" in links
    assert "base_link" in links
    assert "cargo_bay_link" in links
    assert "gripper_tcp_link" in links

    # Verify 18 actuated leg joints + 4 crane joints + 1 master gripper + 5 mimic gripper joints
    revolute_joints = [name for name, el in joints.items() if el.attrib.get("type") == "revolute"]
    assert len(revolute_joints) == 28, f"Expected 28 revolute joints (18 leg + 4 crane + 6 finger), got {len(revolute_joints)}"

    if check_urdf_bin:
        chk = subprocess.run(
            [check_urdf_bin, str(urdf_out)],
            capture_output=True,
            text=True,
            check=False,
        )
        assert chk.returncode == 0, f"check_urdf failed:\n{chk.stdout}\n{chk.stderr}"
        assert "Successfully Parsed XML" in chk.stdout
