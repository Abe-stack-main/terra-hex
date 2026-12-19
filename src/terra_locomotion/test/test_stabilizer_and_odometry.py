"""Verification Gate 2 tests: IMU pitch/roll stabilizer, payload CoM shift, and leg odometry."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from terra_locomotion.body_stabilizer import (
    BodyStabilizer,
    StabilizerConfig,
    quat_to_rpy,
    rpy_to_quat,
)
from terra_locomotion.gait_generator import (
    GAIT_RIPPLE,
    GAIT_TRIPOD,
    GAIT_WAVE,
    GaitCommand,
    GaitGenerator,
    GaitParams,
)
from terra_locomotion.kinematics import LEG_ORDER, HexapodKinematics, support_polygon_margin
from terra_locomotion.leg_odometry import LegOdometry


def _config_path() -> Path:
    src_path = Path(__file__).resolve().parents[2] / "terra_description" / "config" / "dimensions_05m.yaml"
    if src_path.exists():
        return src_path
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("terra_description")) / "config" / "dimensions_05m.yaml"


@pytest.fixture(scope="module")
def kin() -> HexapodKinematics:
    return HexapodKinematics.from_yaml(_config_path())


def test_quaternion_rpy_roundtrip() -> None:
    for r, p, y in [
        (0.0, 0.0, 0.0),
        (0.18, -0.12, 0.75),
        (-0.22, 0.25, -1.85),
    ]:
        q = rpy_to_quat(r, p, y)
        r2, p2, y2 = quat_to_rpy(*q)
        assert abs(r - r2) < 1e-6
        assert abs(p - p2) < 1e-6
        assert abs(y - y2) < 1e-6


def test_imu_stabilizer_pitch_and_roll_sign_conventions(kin: HexapodKinematics) -> None:
    stab = BodyStabilizer(
        kin,
        StabilizerConfig(kp_roll=1.0, kp_pitch=1.0, kd_roll=0.0, kd_pitch=0.0, max_tilt_rad=0.3),
    )
    nominal = kin.nominal_foot_positions()

    # 1. Nose pitched DOWN (+pitch): front feet (fl, fr) extend downward (more negative z), rear retract
    off_nose_down = stab.compute_pose_offset(0.0, math.radians(10.0), use_filter=False)
    feet_nd = stab.apply(nominal, off_nose_down)
    assert feet_nd["fl"][2] < nominal["fl"][2]
    assert feet_nd["fr"][2] < nominal["fr"][2]
    assert feet_nd["rl"][2] > nominal["rl"][2]
    assert feet_nd["rr"][2] > nominal["rr"][2]

    # 2. Nose pitched UP (-pitch): front feet retract upward, rear feet extend downward
    off_nose_up = stab.compute_pose_offset(0.0, math.radians(-10.0), use_filter=False)
    feet_nu = stab.apply(nominal, off_nose_up)
    assert feet_nu["fl"][2] > nominal["fl"][2]
    assert feet_nu["rl"][2] < nominal["rl"][2]

    # 3. Right side tilted DOWN (+roll): right feet (fr, mr, rr) extend downward, left retract upward
    off_right_down = stab.compute_pose_offset(math.radians(10.0), 0.0, use_filter=False)
    feet_rd = stab.apply(nominal, off_right_down)
    assert feet_rd["mr"][2] < nominal["mr"][2]
    assert feet_rd["ml"][2] > nominal["ml"][2]

    # 4. Left side tilted DOWN (-roll): left feet extend downward, right retract upward
    off_left_down = stab.compute_pose_offset(math.radians(-10.0), 0.0, use_filter=False)
    feet_ld = stab.apply(nominal, off_left_down)
    assert feet_ld["ml"][2] < nominal["ml"][2]
    assert feet_ld["mr"][2] > nominal["mr"][2]

    # Verify all stabilized feet at +/-10 deg tilt remain strictly IK-reachable inside joint limits
    for feet in (feet_nd, feet_nu, feet_rd, feet_ld):
        for leg in LEG_ORDER:
            ang = kin.inverse_kinematics(leg, feet[leg], clamp=False)
            assert kin.limits.contains(ang)


def test_payload_com_shift_recenters_support_polygon(kin: HexapodKinematics) -> None:
    stab = BodyStabilizer(kin, StabilizerConfig(enable_com_shift=True))
    nominal = kin.nominal_foot_positions()

    payload_kg = 1.5  # Full Phase A cargo load in rear bay (mount_x = -0.050 m)
    com_xy = stab.compute_com_xy(payload_kg)
    assert com_xy[0] < 0.0  # Rear bay pulls CoM aft

    offset = stab.compute_pose_offset(0.0, 0.0, payload_mass_kg=payload_kg, use_filter=False)
    shifted = stab.apply(nominal, offset)

    # Shifted feet move aft in base_link so combined CoM stays centered in the support polygon
    avg_x_nom = sum(nominal[leg][0] for leg in LEG_ORDER) / 6.0
    avg_x_shifted = sum(shifted[leg][0] for leg in LEG_ORDER) / 6.0
    assert avg_x_shifted < avg_x_nom
    assert abs(avg_x_shifted - com_xy[0]) < 1e-4

    # Stability margin at shifted stance is strictly improved over unshifted stance for rear tripod
    rear_tripod = ["fl", "mr", "rl"]
    m_unshifted = support_polygon_margin([(nominal[l][0], nominal[l][1]) for l in rear_tripod], com_xy)
    m_shifted = support_polygon_margin([(shifted[l][0], shifted[l][1]) for l in rear_tripod], com_xy)
    assert m_shifted > m_unshifted > 0.05


@pytest.mark.parametrize("gait_id", [GAIT_TRIPOD, GAIT_RIPPLE, GAIT_WAVE])
def test_leg_odometry_recovers_holonomic_motion(kin: HexapodKinematics, gait_id: int) -> None:
    dt = 0.02
    duration_s = 2.0
    steps = int(duration_s / dt)

    # 1. Pure forward motion (+vx)
    gen = GaitGenerator(kin, GaitParams(gait_type=gait_id, step_frequency=1.0))
    odom = LegOdometry()
    cmd_fwd = GaitCommand(vx=0.06, vy=0.0, wz=0.0)
    expected_x = 0.0
    for i in range(steps):
        out = gen.step(dt, cmd_fwd)
        odom.update(out.foot_positions, out.in_stance, dt)
        if i > 0:
            expected_x += cmd_fwd.vx * out.stride_scale * dt
    assert abs(odom.state.x - expected_x) < 0.005
    assert abs(odom.state.y) < 0.005
    assert abs(odom.state.yaw) < 0.01

    # 2. Pure lateral strafe (+vy)
    gen.reset()
    odom.reset()
    cmd_strafe = GaitCommand(vx=0.0, vy=0.05, wz=0.0)
    expected_y = 0.0
    for i in range(steps):
        out = gen.step(dt, cmd_strafe)
        odom.update(out.foot_positions, out.in_stance, dt)
        if i > 0:
            expected_y += cmd_strafe.vy * out.stride_scale * dt
    assert abs(odom.state.x) < 0.005
    assert abs(odom.state.y - expected_y) < 0.005
    assert abs(odom.state.yaw) < 0.01

    # 3. Pure in-place yaw rotation (+wz)
    gen.reset()
    odom.reset()
    cmd_yaw = GaitCommand(vx=0.0, vy=0.0, wz=0.25)
    expected_yaw = 0.0
    for i in range(steps):
        out = gen.step(dt, cmd_yaw)
        odom.update(out.foot_positions, out.in_stance, dt)
        if i > 0:
            expected_yaw += cmd_yaw.wz * out.stride_scale * dt
    assert abs(odom.state.x) < 0.01
    assert abs(odom.state.y) < 0.01
    assert abs(odom.state.yaw - expected_yaw) < 0.04
