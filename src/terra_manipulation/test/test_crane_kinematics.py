"""Gate 3 unit tests for pure-Python 4-DoF crane kinematics, Jacobian, collision, and scale invariance."""

from __future__ import annotations

import copy
import math
from pathlib import Path

import pytest
import yaml

from terra_manipulation.crane_kinematics import (
    CraneIKUnreachableError,
    CraneJointAngles,
    CraneKinematics,
)

WS_SRC = Path(__file__).resolve().parents[2]
CONFIG_YAML = WS_SRC / "terra_description" / "config" / "dimensions_05m.yaml"


def _load_cfg() -> dict:
    with CONFIG_YAML.open("r", encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def _scale_cfg(cfg: dict, factor: float) -> dict:
    """Scale all linear dimensions by ``factor`` to verify Phase B light-truck scale invariance."""
    out = copy.deepcopy(cfg)
    for key in ("max_x", "max_y", "max_z", "max_stowed_z"):
        out["envelope"][key] *= factor
    for key in ("length", "width", "height", "deck_thickness", "ground_clearance", "base_link_z", "upper_deck_z_local", "lower_deck_z_local"):
        out["chassis"][key] *= factor
    for key in ("length", "width", "height", "wall_thickness", "mount_x", "mount_y", "mount_z", "drop_target_x", "drop_target_y", "drop_target_z"):
        out["cargo_bay"][key] *= factor
    for key in ("mount_x", "mount_y", "mount_z", "turret_height", "turret_radius", "l_boom", "l_stick", "l_wrist", "link_width", "link_thickness"):
        out["crane"][key] *= factor
    for key in ("palm_radius", "palm_length", "finger_radial_offset", "proximal_length", "distal_length", "finger_width", "finger_thickness", "tcp_offset_x"):
        out["gripper"][key] *= factor
    return out


def test_fk_ik_roundtrip_across_workspace() -> None:
    kin = CraneKinematics.from_yaml(CONFIG_YAML)
    test_cases = [
        ((0.26, 0.00, -0.115), -math.pi / 2.0),  # Front center ground pick
        ((0.25, 0.09, -0.115), -math.pi / 2.0),  # Front-left ground pick
        ((0.25, -0.09, -0.115), -math.pi / 2.0),  # Front-right ground pick
        ((0.30, 0.05, 0.020), -0.60),            # Elevated forward reach
        (kin.cargo_drop_target, -1.4835),        # Rear cargo bay drop target
    ]
    for target_xyz, desired_pitch in test_cases:
        q = kin.inverse_kinematics(target_xyz, pitch=desired_pitch, allow_pitch_search=False)
        assert kin.limits.contains(q)
        pose = kin.forward_kinematics(q)
        pos_err = math.dist(pose.xyz, target_xyz)
        pitch_err = abs(pose.pitch - desired_pitch)
        assert pos_err < 1e-6, f"FK/IK position error {pos_err:.2e} m for {target_xyz}"
        assert pitch_err < 1e-6, f"FK/IK pitch error {pitch_err:.2e} rad for {target_xyz}"


def test_analytical_jacobian_matches_finite_differences() -> None:
    kin = CraneKinematics.from_yaml(CONFIG_YAML)
    postures = [
        CraneJointAngles(0.0, 0.35, -1.25, -0.65),
        CraneJointAngles(0.65, 0.85, -1.60, -0.50),
        CraneJointAngles(-1.10, 1.20, -1.10, -1.40),
        CraneJointAngles(3.05, 1.45, -1.05, -1.85),
    ]
    eps = 1e-6
    for q in postures:
        jac = kin.jacobian(q)
        vals = list(q.as_tuple())
        for j in range(4):
            q_plus = list(vals)
            q_minus = list(vals)
            q_plus[j] += eps
            q_minus[j] -= eps
            p_plus = kin.forward_kinematics(CraneJointAngles(*q_plus))
            p_minus = kin.forward_kinematics(CraneJointAngles(*q_minus))
            num_col = (
                (p_plus.x - p_minus.x) / (2.0 * eps),
                (p_plus.y - p_minus.y) / (2.0 * eps),
                (p_plus.z - p_minus.z) / (2.0 * eps),
                (p_plus.pitch - p_minus.pitch) / (2.0 * eps),
            )
            for i in range(4):
                assert abs(jac[i][j] - num_col[i]) < 1e-5, (
                    f"Jacobian mismatch at ({i},{j}): analytic={jac[i][j]}, numeric={num_col[i]}"
                )


def test_stowed_pose_within_05m_cube_and_collision_free() -> None:
    kin = CraneKinematics.from_yaml(CONFIG_YAML)
    assert kin.limits.contains(kin.stowed_pose)
    max_x, max_y, max_z = kin.stowed_extents_base_footprint()
    assert max_x <= 0.5 * kin.envelope_max_x
    assert max_y <= 0.5 * kin.envelope_max_y
    assert max_z <= kin.envelope_max_stowed_z
    chk = kin.check_collision(kin.stowed_pose)
    assert chk.collision_free, f"Stowed pose collided: {chk.reason}"


def test_cargo_bay_drop_target_is_reachable_and_collision_free() -> None:
    kin = CraneKinematics.from_yaml(CONFIG_YAML)
    q_drop = kin.inverse_kinematics(
        kin.cargo_drop_target,
        pitch=-1.4835,
        allow_pitch_search=True,
        check_collision=True,
    )
    pose = kin.forward_kinematics(q_drop)
    assert math.dist(pose.xyz, kin.cargo_drop_target) < 1e-6
    chk = kin.check_collision(q_drop)
    assert chk.collision_free, f"Cargo drop pose collided: {chk.reason}"


def test_collision_checker_rejects_chassis_and_underground_poses() -> None:
    kin = CraneKinematics.from_yaml(CONFIG_YAML)
    # Force arm straight downward into chassis / below ground
    underground_q = CraneJointAngles(0.0, -0.45, -1.20, -0.50)
    chk_ground = kin.check_collision(underground_q)
    assert not chk_ground.collision_free

    # Target well beyond maximum geometric reach raises CraneIKUnreachableError
    with pytest.raises(CraneIKUnreachableError):
        kin.inverse_kinematics((kin.mount_x + kin.max_reach + 0.15, 0.0, 0.0), allow_pitch_search=True)


def test_phase_b_6x_scale_invariance() -> None:
    scale = 6.0
    cfg_a = _load_cfg()
    cfg_b = _scale_cfg(cfg_a, scale)
    kin_a = CraneKinematics(cfg_a)
    kin_b = CraneKinematics(cfg_b)

    target_a = (0.27, 0.06, -0.115)
    target_b = tuple(c * scale for c in target_a)

    q_a = kin_a.inverse_kinematics(target_a, pitch=-math.pi / 2.0)
    q_b = kin_b.inverse_kinematics(target_b, pitch=-math.pi / 2.0)
    assert q_a.max_abs_diff(q_b) < 1e-6

    pose_a = kin_a.forward_kinematics(q_a)
    pose_b = kin_b.forward_kinematics(q_b)
    assert math.dist((pose_a.x * scale, pose_a.y * scale, pose_a.z * scale), pose_b.xyz) < 1e-6
    assert kin_b.check_collision(q_b, allow_ground_contact=True).collision_free
