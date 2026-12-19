"""Pure-Python joint mapping, clamping, and sensor conversion core for Webots.

Kept strictly decoupled from `rclpy` and Webots `controller` APIs so Gate 4
unit tests run cleanly without a simulator or ROS daemon (`AGENTS.md` §4.1).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any, Mapping, Sequence

import yaml

LEG_ORDER: tuple[str, ...] = ("fl", "ml", "rl", "fr", "mr", "rr")
CRANE_JOINT_NAMES: tuple[str, ...] = (
    "crane_base_yaw_joint",
    "crane_boom_pitch_joint",
    "crane_stick_pitch_joint",
    "crane_wrist_pitch_joint",
)
GRIPPER_PROXIMAL_JOINTS: tuple[str, ...] = (
    "gripper_finger_1_proximal_joint",
    "gripper_finger_2_proximal_joint",
    "gripper_finger_3_proximal_joint",
)
GRIPPER_DISTAL_JOINTS: tuple[str, ...] = (
    "gripper_finger_1_distal_joint",
    "gripper_finger_2_distal_joint",
    "gripper_finger_3_distal_joint",
)
GRIPPER_JOINT_NAMES: tuple[str, ...] = (
    "gripper_finger_1_proximal_joint",
    "gripper_finger_1_distal_joint",
    "gripper_finger_2_proximal_joint",
    "gripper_finger_2_distal_joint",
    "gripper_finger_3_proximal_joint",
    "gripper_finger_3_distal_joint",
)
FOOT_SENSOR_NAMES: tuple[str, ...] = tuple(f"{leg}_foot_bumper" for leg in LEG_ORDER)


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


@dataclass(frozen=True)
class JointSpec:
    """Physical joint metadata derived exclusively from dimensions YAML."""

    name: str
    sensor_name: str
    lower: float
    upper: float
    max_velocity: float
    max_effort: float
    initial_position: float


@dataclass(frozen=True)
class JointStateSnapshot:
    """Ordered snapshot ready for publishing on `/joint_states`."""

    names: tuple[str, ...]
    positions: tuple[float, ...]
    velocities: tuple[float, ...]
    efforts: tuple[float, ...]


class WebotsJointBridge:
    """Pure-Python command router and state aggregator for all 28 TERRA-HEX joints."""

    def __init__(
        self,
        joint_specs: Sequence[JointSpec],
        *,
        distal_mimic_multiplier: float,
        distal_mimic_offset: float,
    ) -> None:
        self._specs: tuple[JointSpec, ...] = tuple(joint_specs)
        self._spec_by_name: dict[str, JointSpec] = {s.name: s for s in self._specs}
        self._distal_mult = float(distal_mimic_multiplier)
        self._distal_off = float(distal_mimic_offset)

        self._leg_joint_names: tuple[str, ...] = tuple(
            f"{leg}_{part}_joint"
            for leg in LEG_ORDER
            for part in ("coxa", "femur", "tibia")
        )
        self._targets: dict[str, float] = {
            s.name: _clamp(s.initial_position, s.lower, s.upper) for s in self._specs
        }
        self._last_positions: dict[str, float] = dict(self._targets)

    @classmethod
    def from_yaml(cls, config_path: Path | str) -> WebotsJointBridge:
        """Instantiate the 28-joint bridge from `dimensions_*.yaml`."""
        data: dict[str, Any] = yaml.safe_load(Path(config_path).read_text(encoding="utf-8"))
        legs = data["legs"]
        crane = data["crane"]
        grip = data["gripper"]

        leg_lim = legs["limits"]
        stance = legs["nominal_stance"]
        leg_vel = float(legs["servo_velocity_limit"])
        leg_eff = float(legs["servo_effort_limit"])

        specs: list[JointSpec] = []
        for leg in LEG_ORDER:
            specs.append(
                JointSpec(
                    name=f"{leg}_coxa_joint",
                    sensor_name=f"{leg}_coxa_joint_sensor",
                    lower=float(leg_lim["coxa_lower"]),
                    upper=float(leg_lim["coxa_upper"]),
                    max_velocity=leg_vel,
                    max_effort=leg_eff,
                    initial_position=float(stance["coxa"]),
                )
            )
            specs.append(
                JointSpec(
                    name=f"{leg}_femur_joint",
                    sensor_name=f"{leg}_femur_joint_sensor",
                    lower=float(leg_lim["femur_lower"]),
                    upper=float(leg_lim["femur_upper"]),
                    max_velocity=leg_vel,
                    max_effort=leg_eff,
                    initial_position=float(stance["femur"]),
                )
            )
            specs.append(
                JointSpec(
                    name=f"{leg}_tibia_joint",
                    sensor_name=f"{leg}_tibia_joint_sensor",
                    lower=float(leg_lim["tibia_lower"]),
                    upper=float(leg_lim["tibia_upper"]),
                    max_velocity=leg_vel,
                    max_effort=leg_eff,
                    initial_position=float(stance["tibia"]),
                )
            )

        crane_lim = crane["limits"]
        stowed = crane["stowed_pose"]
        crane_vel = float(crane["servo_velocity_limit"])
        crane_eff = float(crane["servo_effort_limit"])
        crane_entries = (
            ("crane_base_yaw_joint", "base_yaw_lower", "base_yaw_upper", "base_yaw"),
            ("crane_boom_pitch_joint", "boom_pitch_lower", "boom_pitch_upper", "boom_pitch"),
            ("crane_stick_pitch_joint", "stick_pitch_lower", "stick_pitch_upper", "stick_pitch"),
            ("crane_wrist_pitch_joint", "wrist_pitch_lower", "wrist_pitch_upper", "wrist_pitch"),
        )
        for jname, low_k, high_k, stow_k in crane_entries:
            specs.append(
                JointSpec(
                    name=jname,
                    sensor_name=f"{jname}_sensor",
                    lower=float(crane_lim[low_k]),
                    upper=float(crane_lim[high_k]),
                    max_velocity=crane_vel,
                    max_effort=crane_eff,
                    initial_position=float(stowed[stow_k]),
                )
            )

        p_low = float(grip["proximal_lower"])
        p_high = float(grip["proximal_upper"])
        m_mult = float(grip["distal_mimic_multiplier"])
        m_off = float(grip["distal_mimic_offset"])
        d_low = p_low * m_mult + m_off
        d_high = p_high * m_mult + m_off
        q_prox_0 = float(grip["stowed_position"])
        q_dist_0 = q_prox_0 * m_mult + m_off
        g_vel = float(grip["velocity_limit"])
        g_eff = float(grip["effort_limit"])

        for idx in (1, 2, 3):
            p_name = f"gripper_finger_{idx}_proximal_joint"
            d_name = f"gripper_finger_{idx}_distal_joint"
            specs.append(
                JointSpec(
                    name=p_name,
                    sensor_name=f"{p_name}_sensor",
                    lower=p_low,
                    upper=p_high,
                    max_velocity=g_vel,
                    max_effort=g_eff,
                    initial_position=q_prox_0,
                )
            )
            specs.append(
                JointSpec(
                    name=d_name,
                    sensor_name=f"{d_name}_sensor",
                    lower=d_low,
                    upper=d_high,
                    max_velocity=g_vel,
                    max_effort=g_eff,
                    initial_position=q_dist_0,
                )
            )

        return cls(
            specs,
            distal_mimic_multiplier=m_mult,
            distal_mimic_offset=m_off,
        )

    @property
    def joint_specs(self) -> tuple[JointSpec, ...]:
        return self._specs

    @property
    def joint_names(self) -> tuple[str, ...]:
        return tuple(s.name for s in self._specs)

    @property
    def leg_joint_names(self) -> tuple[str, ...]:
        return self._leg_joint_names

    @property
    def targets(self) -> dict[str, float]:
        return dict(self._targets)

    def apply_leg_command(self, values: Sequence[float]) -> bool:
        """Validate and clamp an 18-element `/terra/leg_joint_commands` vector."""
        if len(values) != 18:
            return False
        parsed = [float(v) for v in values]
        if any(not math.isfinite(v) for v in parsed):
            return False

        for name, raw in zip(self._leg_joint_names, parsed):
            spec = self._spec_by_name[name]
            self._targets[name] = _clamp(raw, spec.lower, spec.upper)
        return True

    def apply_crane_command(self, values: Sequence[float]) -> bool:
        """Validate and clamp a 5-element `/terra/crane_joint_commands` vector.

        Layout: `[base_yaw, boom_pitch, stick_pitch, wrist_pitch, gripper_master]`.
        Expands `gripper_master` across all 3 proximal and 3 distal mimic joints.
        """
        if len(values) != 5:
            return False
        parsed = [float(v) for v in values]
        if any(not math.isfinite(v) for v in parsed):
            return False

        for name, raw in zip(CRANE_JOINT_NAMES, parsed[:4]):
            spec = self._spec_by_name[name]
            self._targets[name] = _clamp(raw, spec.lower, spec.upper)

        master_spec = self._spec_by_name[GRIPPER_PROXIMAL_JOINTS[0]]
        q_prox = _clamp(parsed[4], master_spec.lower, master_spec.upper)
        q_dist = q_prox * self._distal_mult + self._distal_off

        for name in GRIPPER_PROXIMAL_JOINTS:
            spec = self._spec_by_name[name]
            self._targets[name] = _clamp(q_prox, spec.lower, spec.upper)
        for name in GRIPPER_DISTAL_JOINTS:
            spec = self._spec_by_name[name]
            self._targets[name] = _clamp(q_dist, spec.lower, spec.upper)
        return True

    def build_joint_state_snapshot(
        self,
        measured_positions: Mapping[str, float],
        measured_efforts: Mapping[str, float] | None = None,
        dt_s: float = 0.02,
    ) -> JointStateSnapshot:
        """Aggregate measured Webots sensor readings into a clean 28-joint snapshot."""
        efforts_map = measured_efforts or {}
        safe_dt = max(1e-4, float(dt_s))

        names: list[str] = []
        positions: list[float] = []
        velocities: list[float] = []
        efforts: list[float] = []

        for spec in self._specs:
            raw_pos = measured_positions.get(spec.name, float("nan"))
            if math.isfinite(raw_pos):
                pos = float(raw_pos)
            else:
                pos = self._last_positions[spec.name]

            vel = (pos - self._last_positions[spec.name]) / safe_dt
            self._last_positions[spec.name] = pos

            raw_eff = efforts_map.get(spec.name, 0.0)
            eff = float(raw_eff) if math.isfinite(raw_eff) else 0.0

            names.append(spec.name)
            positions.append(pos)
            velocities.append(vel)
            efforts.append(eff)

        return JointStateSnapshot(
            names=tuple(names),
            positions=tuple(positions),
            velocities=tuple(velocities),
            efforts=tuple(efforts),
        )


def rpy_to_quaternion(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """Convert ZYX intrinsic RPY (Webots InertialUnit convention) to (x, y, z, w)."""
    cr = math.cos(0.5 * roll)
    sr = math.sin(0.5 * roll)
    cp = math.cos(0.5 * pitch)
    sp = math.sin(0.5 * pitch)
    cy = math.cos(0.5 * yaw)
    sy = math.sin(0.5 * yaw)

    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    return (qx, qy, qz, qw)


def sanitize_lidar_ranges(
    raw_ranges: Sequence[float],
    min_range: float,
    max_range: float,
    *,
    reverse_for_ccw: bool = True,
) -> list[float]:
    """Convert Webots clockwise Lidar range image into ROS 2 CCW LaserScan ranges."""
    ordered = reversed(raw_ranges) if reverse_for_ccw else iter(raw_ranges)
    sanitized: list[float] = []
    for val in ordered:
        fval = float(val)
        if not math.isfinite(fval) or fval < min_range or fval > max_range:
            sanitized.append(float("inf"))
        else:
            sanitized.append(fval)
    return sanitized


def compute_camera_intrinsics(
    width: int, height: int, horizontal_fov_rad: float
) -> tuple[float, float, float, float]:
    """Compute pinhole camera `(fx, fy, cx, cy)` from resolution and horizontal FOV."""
    if width <= 0 or height <= 0:
        raise ValueError("Camera width and height must be positive")
    if horizontal_fov_rad <= 0.0 or horizontal_fov_rad >= math.pi:
        raise ValueError("Camera horizontal_fov_rad must be in (0, pi)")

    fx = 0.5 * float(width) / math.tan(0.5 * float(horizontal_fov_rad))
    fy = fx
    cx = 0.5 * float(width)
    cy = 0.5 * float(height)
    return (fx, fy, cx, cy)


def evaluate_foot_contacts(
    raw_values: Mapping[str, float], threshold: float = 0.5
) -> list[float]:
    """Return ordered 6-element foot contact status (`fl..rr`) from bumper readings."""
    out: list[float] = []
    for sensor_name in FOOT_SENSOR_NAMES:
        val = float(raw_values.get(sensor_name, 0.0))
        if not math.isfinite(val):
            out.append(0.0)
        else:
            out.append(1.0 if val >= threshold else 0.0)
    return out


@dataclass(frozen=True)
class SampleTargetCandidate:
    """Localized sample prop expressed in `base_link` frame with crane reachability flag."""

    name: str
    xyz_base_link: tuple[float, float, float]
    turret_radial_m: float
    turret_yaw_rad: float
    diameter_m: float
    mass_kg: float
    in_range: bool


def world_point_to_base_link(
    point_world: Sequence[float],
    robot_pos_world: Sequence[float],
    robot_rot_row_major_9: Sequence[float],
) -> tuple[float, float, float]:
    """Transform a 3D world point into the robot's `base_link` frame using R^T (p - t)."""
    dx = float(point_world[0]) - float(robot_pos_world[0])
    dy = float(point_world[1]) - float(robot_pos_world[1])
    dz = float(point_world[2]) - float(robot_pos_world[2])
    r = [float(v) for v in robot_rot_row_major_9]
    bx = r[0] * dx + r[3] * dy + r[6] * dz
    by = r[1] * dx + r[4] * dy + r[7] * dz
    bz = r[2] * dx + r[5] * dy + r[8] * dz
    return (bx, by, bz)


def select_nearest_sample(
    robot_pos_world: Sequence[float],
    robot_rot_row_major_9: Sequence[float],
    samples_world: Sequence[tuple[str, Sequence[float], float, float]],
    *,
    turret_mount_xy: tuple[float, float],
    min_turret_radius_m: float,
    max_turret_radius_m: float,
    max_abs_yaw_rad: float = 1.92,
    stowed_z_cutoff_m: float = 0.0,
) -> SampleTargetCandidate | None:
    """Return the nearest non-stowed sample in `base_link` with its crane reachability flag.

    `samples_world` entries are `(name, (wx, wy, wz), diameter_m, mass_kg)`.
    Samples resting inside the rear cargo bay (`x < 0` and `z > stowed_z_cutoff_m`) are skipped.
    """
    best: SampleTargetCandidate | None = None
    best_dist = math.inf
    tx, ty = turret_mount_xy

    for name, w_xyz, diam, mass in samples_world:
        if any(not math.isfinite(float(v)) for v in w_xyz):
            continue
        bx, by, bz = world_point_to_base_link(w_xyz, robot_pos_world, robot_rot_row_major_9)
        # Skip samples already stowed inside the rear cargo bay
        if bx < 0.0 and bz > stowed_z_cutoff_m:
            continue

        rx = bx - tx
        ry = by - ty
        r_turret = math.hypot(rx, ry)
        yaw_turret = math.atan2(ry, rx)
        in_range = (
            min_turret_radius_m <= r_turret <= max_turret_radius_m
            and abs(yaw_turret) <= max_abs_yaw_rad
            and bz < stowed_z_cutoff_m
        )
        if r_turret < best_dist:
            best_dist = r_turret
            best = SampleTargetCandidate(
                name=name,
                xyz_base_link=(bx, by, bz),
                turret_radial_m=r_turret,
                turret_yaw_rad=yaw_turret,
                diameter_m=float(diam),
                mass_kg=float(mass),
                in_range=in_range,
            )

    return best
