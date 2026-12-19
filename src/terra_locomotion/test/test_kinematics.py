"""Verification Gate 2 tests: 3-DoF analytical leg FK/IK, Jacobian, limits, and scale invariance."""

from __future__ import annotations

import copy
import math
from pathlib import Path
import random

import pytest
import yaml

from terra_locomotion.kinematics import (
    LEG_ORDER,
    HexapodKinematics,
    IKUnreachableError,
    compute_support_polygon_2d,
    support_polygon_margin,
)


def _config_path() -> Path:
    src_path = Path(__file__).resolve().parents[2] / "terra_description" / "config" / "dimensions_05m.yaml"
    if src_path.exists():
        return src_path
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("terra_description")) / "config" / "dimensions_05m.yaml"


@pytest.fixture(scope="module")
def kin() -> HexapodKinematics:
    return HexapodKinematics.from_yaml(_config_path())


def test_nominal_stance_matches_yaml_and_touches_ground(kin: HexapodKinematics) -> None:
    nominal_feet = kin.nominal_foot_positions()
    for leg in LEG_ORDER:
        angles = kin.inverse_kinematics(leg, nominal_feet[leg], clamp=False)
        assert abs(angles.coxa - kin.nominal_stance_angles.coxa) < 1e-3
        assert abs(angles.femur - kin.nominal_stance_angles.femur) < 1e-3
        assert abs(angles.tibia - kin.nominal_stance_angles.tibia) < 1e-3

        fx, fy, fz = kin.foot_in_base_footprint(leg, angles.coxa, angles.femur, angles.tibia)
        assert abs(fx - nominal_feet[leg][0]) < 1e-6
        assert abs(fy - nominal_feet[leg][1]) < 1e-6
        assert abs(fz) < 1e-6, f"Leg {leg} nominal foot z={fz} not on ground plane"


def test_fk_ik_roundtrip_across_workspace(kin: HexapodKinematics) -> None:
    rng = random.Random(42)
    lim = kin.limits
    # Sample interior joint angles safely inside limits for all 6 legs
    for leg in LEG_ORDER:
        for _ in range(50):
            q1 = rng.uniform(lim.coxa_lower + 0.05, lim.coxa_upper - 0.05)
            q2 = rng.uniform(max(lim.femur_lower + 0.05, -0.9), min(lim.femur_upper - 0.05, 0.9))
            q3 = rng.uniform(lim.tibia_lower + 0.05, lim.tibia_upper - 0.05)

            foot = kin.forward_kinematics(leg, q1, q2, q3)
            # Skip points tucked behind hip mount where coxa atan2 flips by pi
            mount = kin.mounts[leg]
            r_local = kin.l1_coxa + kin.l2_femur * math.cos(q2) + kin.l3_tibia * math.cos(q2 + q3)
            if r_local <= 0.02:
                continue

            solved = kin.inverse_kinematics(leg, foot, clamp=False)
            recovered = kin.forward_kinematics(leg, solved.coxa, solved.femur, solved.tibia)
            err = math.dist(foot, recovered)
            assert err < 1e-6, f"Leg {leg} FK/IK roundtrip error {err:.2e} m exceeds 1e-6 m"
            assert abs(solved.coxa - q1) < 1e-5
            assert abs(solved.femur - q2) < 1e-5
            assert abs(solved.tibia - q3) < 1e-5


def test_unreachable_targets_raise_and_clamped_ik_stays_in_limits(kin: HexapodKinematics) -> None:
    # Far beyond L1 + L2 + L3 reach
    far_target = (2.0, 2.0, -0.145)
    with pytest.raises(IKUnreachableError):
        kin.inverse_kinematics("fl", far_target, clamp=False)

    clamped = kin.inverse_kinematics("fl", far_target, clamp=True)
    assert kin.limits.contains(clamped)

    # Behind coxa azimuth cone
    behind_target = (-0.5, -0.5, -0.145)
    with pytest.raises(IKUnreachableError):
        kin.inverse_kinematics("fl", behind_target, clamp=False)

    clamped_behind = kin.inverse_kinematics("fl", behind_target, clamp=True)
    assert kin.limits.contains(clamped_behind)


def test_analytical_jacobian_matches_finite_differences(kin: HexapodKinematics) -> None:
    eps = 1e-6
    q = (0.18, 0.12, -1.45)
    for leg in LEG_ORDER:
        jac = kin.leg_jacobian(leg, *q)
        for col in range(3):
            q_plus = list(q)
            q_minus = list(q)
            q_plus[col] += eps
            q_minus[col] -= eps
            p_plus = kin.forward_kinematics(leg, *q_plus)
            p_minus = kin.forward_kinematics(leg, *q_minus)
            for row in range(3):
                fd = (p_plus[row] - p_minus[row]) / (2.0 * eps)
                assert abs(jac[row][col] - fd) < 1e-5


def test_scale_invariance_phase_b_light_truck_scale() -> None:
    """Scaling YAML physical dimensions by 6x (3.0 m truck hexapod) works with zero code changes."""
    with _config_path().open("r", encoding="utf-8") as fh:
        cfg = yaml.safe_load(fh)

    scale = 6.0
    big = copy.deepcopy(cfg)
    for key in ("length", "width", "height", "ground_clearance", "base_link_z"):
        big["chassis"][key] = float(big["chassis"][key]) * scale
    for key in ("l1_coxa", "l2_femur", "l3_tibia", "nominal_radial_reach", "foot_radius"):
        big["legs"][key] = float(big["legs"][key]) * scale
    for leg in LEG_ORDER:
        for axis in ("x", "y", "z"):
            big["legs"]["mounts"][leg][axis] = float(big["legs"]["mounts"][leg][axis]) * scale

    big_kin = HexapodKinematics(big)
    nominal_feet = big_kin.nominal_foot_positions()
    for leg in LEG_ORDER:
        # Offset 20 cm in X/Y/Z on the 3 m robot
        tx, ty, tz = nominal_feet[leg]
        target = (tx + 0.15, ty - 0.10, tz + 0.18)
        ang = big_kin.inverse_kinematics(leg, target, clamp=False)
        rec = big_kin.forward_kinematics(leg, ang.coxa, ang.femur, ang.tibia)
        assert math.dist(target, rec) < 1e-6


def test_support_polygon_margin_geometry() -> None:
    square = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
    hull = compute_support_polygon_2d(square)
    assert len(hull) == 4
    assert abs(support_polygon_margin(square, (0.0, 0.0)) - 1.0) < 1e-9
    assert abs(support_polygon_margin(square, (0.5, 0.0)) - 0.5) < 1e-9
    assert support_polygon_margin(square, (1.5, 0.0)) < 0.0
    assert support_polygon_margin([(0.0, 0.0), (1.0, 0.0)], (0.5, 0.0)) < 0.0
