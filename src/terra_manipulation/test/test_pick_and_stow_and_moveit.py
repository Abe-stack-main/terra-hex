"""Gate 3 tests for PickAndStow planner/executor, MoveIt 2 config skeleton, and package boundaries."""

from __future__ import annotations

import ast
import copy
import math
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest
import yaml

from terra_manipulation.crane_kinematics import (
    CRANE_JOINT_NAMES,
    CraneIKUnreachableError,
    CraneKinematics,
)
from terra_manipulation.gripper_controller import GripperController
from terra_manipulation.pick_and_stow_planner import (
    PickAndStowExecutor,
    PickAndStowPlanner,
    PlannerConfig,
)

PKG_ROOT = Path(__file__).resolve().parent.parent
WS_SRC = PKG_ROOT.parent
CONFIG_YAML = WS_SRC / "terra_description" / "config" / "dimensions_05m.yaml"
XACRO_FILE = WS_SRC / "terra_description" / "urdf" / "terra_hex.urdf.xacro"
MOVEIT_DIR = PKG_ROOT / "config" / "moveit"


def _load_yaml(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def test_pick_and_stow_full_cycle_velocity_collision_and_accuracy() -> None:
    kin = CraneKinematics.from_yaml(CONFIG_YAML)
    gripper = GripperController.from_yaml(CONFIG_YAML)
    planner = PickAndStowPlanner(kin, gripper, PlannerConfig())

    targets = [
        ("rock_sample", (0.26, 0.08, -0.120), 0.050),
        ("timber_dowel", (0.28, -0.07, -0.123), 0.044),
        ("mineral_core", (0.24, 0.00, -0.115), 0.060),
    ]

    dt = 0.02
    current_q = kin.stowed_pose
    for obj_cls, target_xyz, diam in targets:
        plan = planner.plan(
            current_q,
            target_xyz,
            object_class=obj_cls,
            estimated_diameter_m=diam,
            return_home_after_stow=True,
        )
        executor = PickAndStowExecutor(plan, current_q, gripper)

        prev_q = current_q
        prev_grip = gripper.position
        saw_grasp_accuracy = False
        saw_drop_accuracy = False

        for _ in range(1500):
            snap = executor.step(dt, object_present=True)
            assert kin.limits.contains(snap.crane_angles)

            # Enforce servo velocity bounds at every 50 Hz tick
            max_crane_vel = snap.crane_angles.max_abs_diff(prev_q) / dt
            assert max_crane_vel <= kin.servo_velocity_limit + 1e-4, (
                f"Crane velocity {max_crane_vel:.3f} rad/s exceeded limit {kin.servo_velocity_limit} "
                f"in state {snap.current_state}"
            )
            grip_vel = abs(snap.gripper_status.proximal_position - prev_grip) / dt
            assert grip_vel <= gripper.velocity_limit + 1e-4

            # Enforce collision-free arm posture throughout pick, transit, drop, and stow
            allow_ground = snap.current_state in ("DESCEND_TO_GRASP", "GRASPING", "LIFTING")
            chk = kin.check_collision(snap.crane_angles, allow_ground_contact=allow_ground)
            assert chk.collision_free, f"Collision in {snap.current_state}: {chk.reason}"

            tcp = kin.forward_kinematics(snap.crane_angles).xyz
            if snap.current_state == "GRASPING" and math.dist(tcp, target_xyz) < 1e-3:
                saw_grasp_accuracy = True
            if snap.current_state == "RELEASING" and math.dist(tcp, kin.cargo_drop_target) < 1e-3:
                saw_drop_accuracy = True

            prev_q = snap.crane_angles
            prev_grip = snap.gripper_status.proximal_position
            if snap.done:
                break

        assert executor.done and executor.success, f"PickAndStow failed: {snap.message}"
        assert saw_grasp_accuracy, f"TCP did not reach grasp target {target_xyz}"
        assert saw_drop_accuracy, f"TCP did not reach cargo drop target {kin.cargo_drop_target}"
        assert snap.object_stowed is True
        assert snap.crane_angles.max_abs_diff(kin.stowed_pose) < 1e-5
        current_q = snap.crane_angles


def test_planner_rejects_unreachable_underground_and_oversized_targets() -> None:
    kin = CraneKinematics.from_yaml(CONFIG_YAML)
    gripper = GripperController.from_yaml(CONFIG_YAML)
    planner = PickAndStowPlanner(kin, gripper)

    with pytest.raises(CraneIKUnreachableError):
        planner.plan(kin.stowed_pose, (0.90, 0.0, -0.10), estimated_diameter_m=0.05)

    with pytest.raises(CraneIKUnreachableError):
        planner.plan(kin.stowed_pose, (0.25, 0.0, -0.25), estimated_diameter_m=0.05)

    with pytest.raises(ValueError):
        planner.plan(kin.stowed_pose, (0.25, 0.0, -0.12), estimated_diameter_m=0.30)


def test_missed_grasp_and_cancel_abort_safely() -> None:
    kin = CraneKinematics.from_yaml(CONFIG_YAML)
    gripper = GripperController.from_yaml(CONFIG_YAML)
    planner = PickAndStowPlanner(kin, gripper)

    plan = planner.plan(kin.stowed_pose, (0.26, 0.0, -0.120), estimated_diameter_m=0.05)
    executor = PickAndStowExecutor(plan, kin.stowed_pose, gripper)
    for _ in range(1000):
        snap = executor.step(0.02, object_present=False)
        if snap.done:
            break
    assert executor.done
    assert executor.success is False
    assert snap.object_stowed is False

    # Mid-flight cancellation
    executor2 = PickAndStowExecutor(plan, kin.stowed_pose, gripper)
    executor2.step(0.02, object_present=True)
    executor2.cancel()
    snap2 = executor2.step(0.02, object_present=True)
    assert snap2.done and not snap2.success


def test_pick_and_stow_phase_b_6x_scale_invariance() -> None:
    scale = 6.0
    cfg_a = _load_yaml(CONFIG_YAML)
    cfg_b = copy.deepcopy(cfg_a)
    for key in ("max_x", "max_y", "max_z", "max_stowed_z"):
        cfg_b["envelope"][key] *= scale
    for key in ("length", "width", "height", "deck_thickness", "ground_clearance", "base_link_z", "upper_deck_z_local", "lower_deck_z_local"):
        cfg_b["chassis"][key] *= scale
    for key in ("length", "width", "height", "wall_thickness", "mount_x", "mount_y", "mount_z", "drop_target_x", "drop_target_y", "drop_target_z"):
        cfg_b["cargo_bay"][key] *= scale
    for key in ("mount_x", "mount_y", "mount_z", "turret_height", "turret_radius", "l_boom", "l_stick", "l_wrist", "link_width", "link_thickness"):
        cfg_b["crane"][key] *= scale
    for key in ("palm_radius", "palm_length", "finger_radial_offset", "proximal_length", "distal_length", "finger_width", "finger_thickness", "tcp_offset_x"):
        cfg_b["gripper"][key] *= scale

    kin_b = CraneKinematics(cfg_b)
    grip_b = GripperController(cfg_b)
    planner_b = PickAndStowPlanner(kin_b, grip_b)

    target_b = (0.26 * scale, 0.06 * scale, -0.115 * scale)
    plan_b = planner_b.plan(
        kin_b.stowed_pose,
        target_b,
        object_class="boulder_sample",
        estimated_diameter_m=0.05 * scale,
        return_home_after_stow=True,
    )
    exec_b = PickAndStowExecutor(plan_b, kin_b.stowed_pose, grip_b)
    for _ in range(1500):
        snap = exec_b.step(0.02, object_present=True)
        if snap.done:
            break
    assert exec_b.done and exec_b.success
    assert snap.object_stowed is True


def test_moveit_config_skeleton_matches_compiled_urdf() -> None:
    xacro_bin = shutil.which("xacro")
    if not xacro_bin:
        pytest.fail("xacro executable not found; cannot validate MoveIt SRDF against URDF.")

    res = subprocess.run(
        [xacro_bin, str(XACRO_FILE), f"config_file:={CONFIG_YAML}"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 0, f"xacro failed:\n{res.stderr}"
    urdf_root = ET.fromstring(res.stdout)
    urdf_links = {el.attrib["name"] for el in urdf_root.findall("link")}
    urdf_joints = {el.attrib["name"]: el for el in urdf_root.findall("joint")}

    # Validate SRDF XML references against compiled URDF
    srdf_root = ET.parse(MOVEIT_DIR / "terra_hex.srdf").getroot()
    assert srdf_root.tag == "robot"
    assert srdf_root.attrib["name"] == "terra_hex"

    groups = {g.attrib["name"]: g for g in srdf_root.findall("group")}
    assert "crane_arm" in groups
    assert "gripper" in groups

    chain = groups["crane_arm"].find("chain")
    assert chain is not None
    assert chain.attrib["base_link"] in urdf_links
    assert chain.attrib["tip_link"] in urdf_links

    for gs in srdf_root.findall("group_state"):
        for j_el in gs.findall("joint"):
            jname = j_el.attrib["name"]
            val = float(j_el.attrib["value"])
            assert jname in urdf_joints, f"SRDF group_state references unknown joint '{jname}'"
            lim = urdf_joints[jname].find("limit")
            assert lim is not None
            assert float(lim.attrib["lower"]) - 1e-5 <= val <= float(lim.attrib["upper"]) + 1e-5

    for pj in srdf_root.findall("passive_joint"):
        assert pj.attrib["name"] in urdf_joints

    for dc in srdf_root.findall("disable_collisions"):
        assert dc.attrib["link1"] in urdf_links
        assert dc.attrib["link2"] in urdf_links

    # Validate MoveIt YAML files
    kin_yaml = _load_yaml(MOVEIT_DIR / "kinematics.yaml")
    assert "crane_arm" in kin_yaml
    assert kin_yaml["crane_arm"]["position_only_ik"] is True

    jl_yaml = _load_yaml(MOVEIT_DIR / "joint_limits.yaml")
    for jname in CRANE_JOINT_NAMES:
        assert jname in jl_yaml["joint_limits"]
        assert jl_yaml["joint_limits"][jname]["max_velocity"] == pytest.approx(3.5)

    ctrl_yaml = _load_yaml(MOVEIT_DIR / "moveit_controllers.yaml")
    arm_joints = ctrl_yaml["moveit_simple_controller_manager"]["crane_arm_controller"]["joints"]
    assert tuple(arm_joints) == CRANE_JOINT_NAMES

    ompl_yaml = _load_yaml(MOVEIT_DIR / "ompl_planning.yaml")
    assert "crane_arm" in ompl_yaml


def test_strict_cross_package_boundary_rule() -> None:
    forbidden = (
        "terra_locomotion",
        "terra_perception",
        "terra_navigation",
        "terra_sim_webots",
        "terra_hw_bridge",
    )
    pkg_py_dir = PKG_ROOT / "terra_manipulation"
    for py_file in pkg_py_dir.glob("*.py"):
        tree = ast.parse(py_file.read_text(encoding="utf-8"), filename=str(py_file))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    assert not any(alias.name.startswith(f) for f in forbidden), (
                        f"Forbidden cross-package import '{alias.name}' in {py_file.name}"
                    )
            elif isinstance(node, ast.ImportFrom) and node.module:
                assert not any(node.module.startswith(f) for f in forbidden), (
                    f"Forbidden cross-package import '{node.module}' in {py_file.name}"
                )
