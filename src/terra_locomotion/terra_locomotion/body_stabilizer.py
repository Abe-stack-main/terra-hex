"""Pure-Python IMU pitch/roll body stabilizer and payload-aware CoM shift controller.

Keeps the chassis level on uneven terrain (up to +/-15 deg leveling authority)
and shifts the body forward when cargo is loaded into the rear cargo bay so the
combined Center of Mass stays centered inside the support polygon.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Mapping, Sequence

from terra_locomotion.kinematics import LEG_ORDER, HexapodKinematics


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def quat_to_rpy(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    """Convert a ROS quaternion ``(x, y, z, w)`` to intrinsic ZYX ``(roll, pitch, yaw)``."""
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        return (0.0, 0.0, 0.0)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm

    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(_clamp(sinp, -1.0, 1.0))

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (roll, pitch, yaw)


def rpy_to_quat(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """Convert ``(roll, pitch, yaw)`` (radians) to ROS quaternion ``(x, y, z, w)``."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)

    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    return (qx, qy, qz, qw)


@dataclass
class StabilizerConfig:
    """Tuning gains and safety limits for IMU leveling and CoM compensation."""

    enabled: bool = True
    kp_roll: float = 0.85
    kp_pitch: float = 0.85
    kd_roll: float = 0.08
    kd_pitch: float = 0.08
    max_tilt_rad: float = 0.2618          # +/-15 deg
    deadband_rad: float = 0.005           # Ignore tiny sensor jitter (~0.3 deg)
    lpf_alpha: float = 0.35               # Exponential smoothing on tilt correction
    enable_com_shift: bool = True
    max_com_shift_ratio: float = 0.28     # Max CoM shift as fraction of l2_femur


@dataclass(frozen=True)
class BodyPoseOffset:
    """Stabilizing body posture correction expressed in ``base_link``."""

    roll_corr: float = 0.0
    pitch_corr: float = 0.0
    foot_shift_x: float = 0.0
    foot_shift_y: float = 0.0
    body_height_delta: float = 0.0


class BodyStabilizer:
    """Computes stabilized foot targets in ``base_link`` from IMU & payload telemetry."""

    def __init__(
        self,
        kinematics: HexapodKinematics,
        config: StabilizerConfig | None = None,
    ) -> None:
        self._kin = kinematics
        self._cfg = config if config is not None else StabilizerConfig()
        self._filt_roll: float = 0.0
        self._filt_pitch: float = 0.0

    def reset(self) -> None:
        self._filt_roll = 0.0
        self._filt_pitch = 0.0

    def compute_com_xy(self, payload_mass_kg: float) -> tuple[float, float]:
        """Return combined robot + cargo CoM ``(x, y)`` in ``base_link``."""
        m_payload = max(0.0, float(payload_mass_kg))
        m_total = self._kin.dry_mass_kg + m_payload
        if m_total <= 1e-9 or m_payload <= 0.0:
            return (0.0, 0.0)
        bx, by = self._kin.cargo_mount_xy
        return (m_payload * bx / m_total, m_payload * by / m_total)

    def compute_pose_offset(
        self,
        measured_roll: float,
        measured_pitch: float,
        *,
        roll_rate: float = 0.0,
        pitch_rate: float = 0.0,
        payload_mass_kg: float = 0.0,
        body_height_delta: float = 0.0,
        use_filter: bool = True,
    ) -> BodyPoseOffset:
        """Compute clamped roll/pitch leveling angles and payload CoM foot shift."""
        if not self._cfg.enabled:
            return BodyPoseOffset(body_height_delta=float(body_height_delta))

        r_in = 0.0 if abs(measured_roll) < self._cfg.deadband_rad else float(measured_roll)
        p_in = 0.0 if abs(measured_pitch) < self._cfg.deadband_rad else float(measured_pitch)

        raw_roll = _clamp(
            self._cfg.kp_roll * r_in + self._cfg.kd_roll * float(roll_rate),
            -self._cfg.max_tilt_rad,
            self._cfg.max_tilt_rad,
        )
        raw_pitch = _clamp(
            self._cfg.kp_pitch * p_in + self._cfg.kd_pitch * float(pitch_rate),
            -self._cfg.max_tilt_rad,
            self._cfg.max_tilt_rad,
        )

        if use_filter:
            a = _clamp(self._cfg.lpf_alpha, 0.0, 1.0)
            self._filt_roll = a * raw_roll + (1.0 - a) * self._filt_roll
            self._filt_pitch = a * raw_pitch + (1.0 - a) * self._filt_pitch
            roll_corr = self._filt_roll
            pitch_corr = self._filt_pitch
        else:
            roll_corr = raw_roll
            pitch_corr = raw_pitch

        foot_shift_x = 0.0
        foot_shift_y = 0.0
        if self._cfg.enable_com_shift and payload_mass_kg > 0.0:
            # Shifting feet in base_link by +com_xy centers the support polygon directly under the CoM
            com_x, com_y = self.compute_com_xy(payload_mass_kg)
            max_shift = self._cfg.max_com_shift_ratio * self._kin.l2_femur
            shift_mag = math.hypot(com_x, com_y)
            if shift_mag > max_shift and shift_mag > 1e-12:
                scale = max_shift / shift_mag
                com_x *= scale
                com_y *= scale
            foot_shift_x = com_x
            foot_shift_y = com_y

        return BodyPoseOffset(
            roll_corr=roll_corr,
            pitch_corr=pitch_corr,
            foot_shift_x=foot_shift_x,
            foot_shift_y=foot_shift_y,
            body_height_delta=float(body_height_delta),
        )

    def apply(
        self,
        foot_positions: Mapping[str, Sequence[float]],
        offset: BodyPoseOffset,
    ) -> dict[str, tuple[float, float, float]]:
        """Transform foot targets in ``base_link`` to level the chassis and recenter CoM.

        REP-103 sign convention:
          - ``pitch_corr > 0`` (nose tilted down) extends front feet (``x > 0``) downward
            (more negative ``z``) and retracts rear feet upward to level the chassis.
          - ``roll_corr > 0`` (right side tilted down) extends right feet (``y < 0``) downward
            and retracts left feet (``y > 0``) upward to level the chassis.
        """
        cr, sr = math.cos(offset.roll_corr), math.sin(offset.roll_corr)
        cp, sp = math.cos(offset.pitch_corr), math.sin(offset.pitch_corr)

        adjusted: dict[str, tuple[float, float, float]] = {}
        for leg in LEG_ORDER:
            fx = float(foot_positions[leg][0]) + offset.foot_shift_x
            fy = float(foot_positions[leg][1]) + offset.foot_shift_y
            fz = float(foot_positions[leg][2]) - offset.body_height_delta

            # Apply R_y(pitch_corr) @ R_x(roll_corr) @ [fx, fy, fz]^T
            y1 = cr * fy - sr * fz
            z1 = sr * fy + cr * fz

            x2 = cp * fx + sp * z1
            z2 = -sp * fx + cp * z1

            adjusted[leg] = (x2, y1, z2)
        return adjusted
