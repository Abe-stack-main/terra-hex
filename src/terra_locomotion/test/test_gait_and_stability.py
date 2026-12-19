"""Verification Gate 2 tests: Tripod/Ripple/Wave gait static stability, limits, and transitions."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from terra_locomotion.gait_generator import (
    GAIT_RIPPLE,
    GAIT_STANCE,
    GAIT_TRIPOD,
    GAIT_WAVE,
    GaitCommand,
    GaitGenerator,
    GaitParams,
)
from terra_locomotion.kinematics import LEG_ORDER, HexapodKinematics, support_polygon_margin


def _config_path() -> Path:
    src_path = Path(__file__).resolve().parents[2] / "terra_description" / "config" / "dimensions_05m.yaml"
    if src_path.exists():
        return src_path
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("terra_description")) / "config" / "dimensions_05m.yaml"


@pytest.fixture(scope="module")
def kin() -> HexapodKinematics:
    return HexapodKinematics.from_yaml(_config_path())


@pytest.mark.parametrize(
    ("gait_id", "min_stance_legs"),
    [
        (GAIT_TRIPOD, 3),
        (GAIT_RIPPLE, 4),
        (GAIT_WAVE, 5),
        (GAIT_STANCE, 6),
    ],
)
@pytest.mark.parametrize(
    "cmd",
    [
        GaitCommand(vx=0.12, vy=0.0, wz=0.0),
        GaitCommand(vx=0.0, vy=0.10, wz=0.0),
        GaitCommand(vx=0.08, vy=-0.08, wz=0.0),
        GaitCommand(vx=0.0, vy=0.0, wz=0.60),
        GaitCommand(vx=0.08, vy=0.04, wz=-0.35),
    ],
)
def test_static_stability_and_joint_limits_across_all_gaits(
    kin: HexapodKinematics,
    gait_id: int,
    min_stance_legs: int,
    cmd: GaitCommand,
) -> None:
    gen = GaitGenerator(kin, GaitParams(gait_type=gait_id, step_frequency=1.0))
    dt = 0.02  # 50 Hz
    z_ground = -kin.base_link_z

    for _ in range(100):  # 2 full cycles
        out = gen.step(dt, cmd)
        stance_legs = [leg for leg in LEG_ORDER if out.in_stance[leg]]
        assert len(stance_legs) >= min_stance_legs, (
            f"Gait {gait_id} dropped to {len(stance_legs)} stance legs (< {min_stance_legs})"
        )

        # Static stability margin must stay strictly positive (> 20 mm)
        stance_xy = [(out.foot_positions[leg][0], out.foot_positions[leg][1]) for leg in stance_legs]
        margin = support_polygon_margin(stance_xy, (0.0, 0.0))
        assert margin > 0.020, (
            f"Gait {gait_id} cmd={cmd} phase={out.cycle_phase:.3f}: margin {margin:.4f} m <= 0.020 m"
        )

        # Verify ground contact in stance, upward clearance in swing, and exact IK inside joint limits
        for leg in LEG_ORDER:
            fx, fy, fz = out.foot_positions[leg]
            if out.in_stance[leg]:
                assert abs(fz - z_ground) < 1e-6, f"Stance leg {leg} z={fz} off ground {z_ground}"
            else:
                assert fz >= z_ground - 1e-9, f"Swing leg {leg} penetrated ground"
                assert fz <= z_ground + gen.step_height + 1e-6

            angles = kin.inverse_kinematics(leg, (fx, fy, fz), clamp=False)
            assert kin.limits.contains(angles)


def test_swing_arc_reaches_step_height_smoothly(kin: HexapodKinematics) -> None:
    gen = GaitGenerator(kin, GaitParams(gait_type=GAIT_TRIPOD, step_frequency=1.0))
    cmd = GaitCommand(vx=0.10)
    z_ground = -kin.base_link_z

    # At phase=0.75 (midpoint of swing for fl, whose offset is 0.0 and beta=0.5)
    feet, in_stance, _ = gen.compute_foot_targets(cmd, phase=0.75)
    assert not in_stance["fl"]
    assert abs((feet["fl"][2] - z_ground) - gen.step_height) < 1e-6

    # At liftoff (0.5001) and touchdown (0.9999), vertical clearance is nearly zero
    feet_lift, _, _ = gen.compute_foot_targets(cmd, phase=0.501)
    feet_touch, _, _ = gen.compute_foot_targets(cmd, phase=0.999)
    assert (feet_lift["fl"][2] - z_ground) < 1e-3
    assert (feet_touch["fl"][2] - z_ground) < 1e-3


def test_online_gait_transitions_are_continuous(kin: HexapodKinematics) -> None:
    gen = GaitGenerator(kin, GaitParams(gait_type=GAIT_TRIPOD, step_frequency=1.0))
    cmd = GaitCommand(vx=0.10, vy=0.03, wz=0.15)
    dt = 0.02

    prev_angles = kin.solve_all_legs(gen.step(dt, cmd).foot_positions, clamp=True)
    max_joint_step = 0.0

    schedule = [
        (25, GAIT_RIPPLE),
        (60, GAIT_WAVE),
        (95, GAIT_STANCE),
        (120, GAIT_TRIPOD),
    ]
    schedule_map = dict(schedule)

    for tick in range(1, 150):
        if tick in schedule_map:
            ok, _ = gen.set_gait(schedule_map[tick], transition_duration_s=0.4)
            assert ok
        out = gen.step(dt, cmd)
        curr_angles = kin.solve_all_legs(out.foot_positions, clamp=True)
        for leg in LEG_ORDER:
            for a, b in zip(prev_angles[leg].as_tuple(), curr_angles[leg].as_tuple()):
                max_joint_step = max(max_joint_step, abs(b - a))
        prev_angles = curr_angles

    # Verify every tick stays within the configured actuator velocity limit (rad/s * dt)
    max_allowed_step = kin.servo_velocity_limit * dt
    assert max_joint_step < max_allowed_step, (
        f"Joint step {max_joint_step:.4f} rad exceeds servo velocity limit {max_allowed_step:.4f} rad/tick"
    )


def test_auto_wave_enforcement_for_heavy_cargo_and_steep_slope(kin: HexapodKinematics) -> None:
    gen = GaitGenerator(kin, GaitParams(gait_type=GAIT_TRIPOD))
    # Light cargo + flat terrain -> stays TRIPOD
    switched, _ = gen.enforce_safety_gait(payload_mass_kg=0.30, roll_rad=0.05, pitch_rad=-0.05)
    assert not switched
    assert gen.active_gait == GAIT_TRIPOD

    # Heavy cargo (>0.50 kg) -> enforces WAVE
    switched, reason = gen.enforce_safety_gait(payload_mass_kg=0.85, roll_rad=0.0, pitch_rad=0.0)
    assert switched
    assert gen.active_gait == GAIT_WAVE
    assert "payload" in reason

    # Steep slope (>15 deg) from RIPPLE -> enforces WAVE
    gen.set_gait(GAIT_RIPPLE, transition_duration_s=0.2)
    switched, reason = gen.enforce_safety_gait(payload_mass_kg=0.0, roll_rad=0.0, pitch_rad=math.radians(18.0))
    assert switched
    assert gen.active_gait == GAIT_WAVE
    assert "tilt" in reason
