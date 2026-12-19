"""TERRA-HEX modular, scale-invariant hexapod locomotion package."""

from terra_locomotion.body_stabilizer import BodyPoseOffset, BodyStabilizer, StabilizerConfig
from terra_locomotion.gait_generator import (
    GAIT_RIPPLE,
    GAIT_STANCE,
    GAIT_TRIPOD,
    GAIT_WAVE,
    GaitCommand,
    GaitGenerator,
    GaitParams,
    GaitStepOutput,
)
from terra_locomotion.kinematics import (
    LEG_ORDER,
    HexapodKinematics,
    IKUnreachableError,
    JointAngles,
    JointLimits,
    LegMount,
    compute_support_polygon_2d,
    support_polygon_margin,
)
from terra_locomotion.leg_odometry import LegOdometry, OdometryState

__all__ = [
    "BodyPoseOffset",
    "BodyStabilizer",
    "GAIT_RIPPLE",
    "GAIT_STANCE",
    "GAIT_TRIPOD",
    "GAIT_WAVE",
    "GaitCommand",
    "GaitGenerator",
    "GaitParams",
    "GaitStepOutput",
    "HexapodKinematics",
    "IKUnreachableError",
    "JointAngles",
    "JointLimits",
    "LEG_ORDER",
    "LegMount",
    "LegOdometry",
    "OdometryState",
    "StabilizerConfig",
    "compute_support_polygon_2d",
    "support_polygon_margin",
]
