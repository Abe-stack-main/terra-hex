"""Gate 3 unit tests for the 3-finger adaptive gripper kinematics and effort controller."""

from __future__ import annotations

import copy
from pathlib import Path

import pytest
import yaml

from terra_manipulation.gripper_controller import (
    GRIPPER_JOINT_NAMES,
    GripperController,
    GripperState,
)

WS_SRC = Path(__file__).resolve().parents[2]
CONFIG_YAML = WS_SRC / "terra_description" / "config" / "dimensions_05m.yaml"


def _load_cfg() -> dict:
    with CONFIG_YAML.open("r", encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def test_aperture_bounds_and_diameter_inversion() -> None:
    ctrl = GripperController.from_yaml(CONFIG_YAML)
    assert ctrl.max_aperture_m >= 0.120
    assert ctrl.min_aperture_m >= 0.008  # Non-zero clearance, no self-intersection

    for frac in (0.05, 0.25, 0.50, 0.75, 0.95):
        target_d = ctrl.min_aperture_m + frac * (ctrl.max_aperture_m - ctrl.min_aperture_m)
        q = ctrl.joint_angle_for_diameter(target_d)
        recovered = ctrl.aperture_diameter(q)
        assert abs(recovered - target_d) < 1e-6

    with pytest.raises(ValueError):
        ctrl.joint_angle_for_diameter(ctrl.max_aperture_m + 0.05, clamp=False)


def test_mimic_joint_positions_match_urdf_coupling() -> None:
    ctrl = GripperController.from_yaml(CONFIG_YAML)
    q_p = -0.42
    joints = ctrl.all_joint_positions(q_p)
    assert tuple(joints.keys()) == GRIPPER_JOINT_NAMES
    assert joints["gripper_finger_1_proximal_joint"] == pytest.approx(q_p)
    assert joints["gripper_finger_2_proximal_joint"] == pytest.approx(q_p)
    assert joints["gripper_finger_3_proximal_joint"] == pytest.approx(q_p)
    expected_d = ctrl.distal_mimic_multiplier * q_p + ctrl.distal_mimic_offset
    for i in (1, 2, 3):
        assert joints[f"gripper_finger_{i}_distal_joint"] == pytest.approx(expected_d)


def test_adaptive_grasp_velocity_limit_and_holding_transition() -> None:
    ctrl = GripperController.from_yaml(CONFIG_YAML, velocity_scale=0.70, target_effort_ratio=0.45)
    dt = 0.02

    # Open to pre-grasp
    obj_d = 0.055
    ctrl.command_open(diameter_m=obj_d * 1.4)
    prev_q = ctrl.position
    for _ in range(100):
        st = ctrl.step(dt)
        vel = abs(st.proximal_position - prev_q) / dt
        assert vel <= ctrl.velocity_limit + 1e-6
        prev_q = st.proximal_position
        if st.state == GripperState.OPEN:
            break
    assert ctrl.state == GripperState.OPEN

    # Grasp object -> should transition cleanly to HOLDING with effort >= target
    ctrl.command_grasp(expected_diameter_m=obj_d)
    for _ in range(150):
        st = ctrl.step(dt, simulated_object_diameter_m=obj_d)
        vel = abs(st.proximal_position - prev_q) / dt
        assert vel <= ctrl.velocity_limit + 1e-6
        prev_q = st.proximal_position
        if st.state == GripperState.HOLDING:
            break

    assert ctrl.state == GripperState.HOLDING
    assert ctrl.effort_nm >= ctrl.target_effort_nm - 1e-6
    assert ctrl.status().object_detected is True


def test_empty_grasp_detects_closed_empty_and_external_effort_override() -> None:
    ctrl = GripperController.from_yaml(CONFIG_YAML)
    dt = 0.02
    ctrl.command_open()
    for _ in range(100):
        if ctrl.step(dt).state == GripperState.OPEN:
            break

    # Close on empty air -> must report CLOSED_EMPTY, never HOLDING
    ctrl.command_grasp(expected_diameter_m=None)
    for _ in range(200):
        st = ctrl.step(dt, simulated_object_diameter_m=None)
        if st.state == GripperState.CLOSED_EMPTY:
            break
    assert ctrl.state == GripperState.CLOSED_EMPTY
    assert ctrl.status().object_detected is False

    # External hardware torque feedback override (for future Webots / ESP32 STS3215 bridge)
    ctrl.command_open()
    for _ in range(100):
        if ctrl.step(dt).state == GripperState.OPEN:
            break
    ctrl.command_grasp()
    st = ctrl.step(dt, measured_effort_nm=ctrl.target_effort_nm + 0.1)
    assert st.state == GripperState.HOLDING
    assert st.object_detected is True


def test_gripper_phase_b_6x_scale_invariance() -> None:
    scale = 6.0
    cfg_a = _load_cfg()
    cfg_b = copy.deepcopy(cfg_a)
    for key in (
        "palm_radius",
        "palm_length",
        "finger_radial_offset",
        "proximal_length",
        "distal_length",
        "finger_width",
        "finger_thickness",
        "tcp_offset_x",
    ):
        cfg_b["gripper"][key] *= scale

    g_a = GripperController(cfg_a)
    g_b = GripperController(cfg_b)
    assert g_b.max_aperture_m == pytest.approx(g_a.max_aperture_m * scale, rel=1e-6)
    assert g_b.min_aperture_m == pytest.approx(g_a.min_aperture_m * scale, rel=1e-6)

    q_a = g_a.joint_angle_for_diameter(0.060)
    q_b = g_b.joint_angle_for_diameter(0.060 * scale)
    assert abs(q_a - q_b) < 1e-6


def test_manual_command_position_clamping_and_slew() -> None:
    gc = GripperController.from_yaml(CONFIG_YAML)
    assert gc.command_position(-10.0) == pytest.approx(gc.proximal_lower)
    for _ in range(40):
        gc.step(0.02)
    assert gc.position == pytest.approx(gc.proximal_lower)

    assert gc.command_position(10.0) == pytest.approx(gc.proximal_upper)
    for _ in range(40):
        gc.step(0.02)
    assert gc.position == pytest.approx(gc.proximal_upper)
