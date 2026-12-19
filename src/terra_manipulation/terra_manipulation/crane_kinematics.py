"""Pure-Python, scale-invariant 4-DoF crane arm kinematics & collision geometry.

All link lengths, turret mount offsets, joint limits, cargo-bay coordinates,
and chassis clearances are loaded from the robot dimensions YAML file
(e.g., ``dimensions_05m.yaml``). Zero ROS/rclpy dependencies so unit tests
execute rapidly in plain pytest.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Mapping, Sequence

import yaml

# Canonical joint ordering matching terra_description/urdf/crane_arm.xacro
CRANE_JOINT_NAMES: tuple[str, ...] = (
    "crane_base_yaw_joint",
    "crane_boom_pitch_joint",
    "crane_stick_pitch_joint",
    "crane_wrist_pitch_joint",
)

LEG_ORDER: tuple[str, ...] = ("fl", "ml", "rl", "fr", "mr", "rr")


class CraneIKUnreachableError(ValueError):
    """Raised when a target TCP pose lies outside crane reach, joint limits, or clearance."""


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def wrap_angle(angle: float) -> float:
    """Wrap an angle in radians to ``(-pi, pi]``."""
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped == -math.pi else wrapped


def shortest_angular_distance(start: float, end: float) -> float:
    """Return signed shortest delta in ``(-pi, pi]`` from ``start`` to ``end``."""
    return wrap_angle(end - start)


@dataclass(frozen=True)
class CraneJointLimits:
    """Revolute joint limits for the 4-DoF crane arm (radians)."""

    base_yaw_lower: float
    base_yaw_upper: float
    boom_pitch_lower: float
    boom_pitch_upper: float
    stick_pitch_lower: float
    stick_pitch_upper: float
    wrist_pitch_lower: float
    wrist_pitch_upper: float

    def contains(self, angles: CraneJointAngles, tol: float = 1e-6) -> bool:
        return (
            self.base_yaw_lower - tol <= angles.base_yaw <= self.base_yaw_upper + tol
            and self.boom_pitch_lower - tol <= angles.boom_pitch <= self.boom_pitch_upper + tol
            and self.stick_pitch_lower - tol <= angles.stick_pitch <= self.stick_pitch_upper + tol
            and self.wrist_pitch_lower - tol <= angles.wrist_pitch <= self.wrist_pitch_upper + tol
        )


@dataclass(frozen=True)
class CraneJointAngles:
    """Joint angles (radians) for the 4-DoF crane manipulator."""

    base_yaw: float
    boom_pitch: float
    stick_pitch: float
    wrist_pitch: float

    def as_tuple(self) -> tuple[float, float, float, float]:
        return (self.base_yaw, self.boom_pitch, self.stick_pitch, self.wrist_pitch)

    def as_dict(self) -> dict[str, float]:
        return {
            "crane_base_yaw_joint": self.base_yaw,
            "crane_boom_pitch_joint": self.boom_pitch,
            "crane_stick_pitch_joint": self.stick_pitch,
            "crane_wrist_pitch_joint": self.wrist_pitch,
        }

    def clamped(self, limits: CraneJointLimits) -> CraneJointAngles:
        return CraneJointAngles(
            base_yaw=_clamp(self.base_yaw, limits.base_yaw_lower, limits.base_yaw_upper),
            boom_pitch=_clamp(self.boom_pitch, limits.boom_pitch_lower, limits.boom_pitch_upper),
            stick_pitch=_clamp(self.stick_pitch, limits.stick_pitch_lower, limits.stick_pitch_upper),
            wrist_pitch=_clamp(self.wrist_pitch, limits.wrist_pitch_lower, limits.wrist_pitch_upper),
        )

    def max_abs_diff(self, other: CraneJointAngles) -> float:
        return max(
            abs(self.base_yaw - other.base_yaw),
            abs(self.boom_pitch - other.boom_pitch),
            abs(self.stick_pitch - other.stick_pitch),
            abs(self.wrist_pitch - other.wrist_pitch),
        )


@dataclass(frozen=True)
class CranePose:
    """End-effector TCP pose in ``base_link`` frame."""

    x: float
    y: float
    z: float
    pitch: float  # End-effector pitch in vertical turret plane (0=horizontal, -pi/2=straight down)
    yaw: float    # Turret azimuth angle (rad)

    @property
    def xyz(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.z)


@dataclass(frozen=True)
class CraneLinkPositions:
    """Key 3D points along the crane kinematic chain in ``base_link`` frame."""

    turret_base: tuple[float, float, float]
    shoulder: tuple[float, float, float]
    elbow: tuple[float, float, float]
    wrist: tuple[float, float, float]
    gripper_base: tuple[float, float, float]
    tcp: tuple[float, float, float]


@dataclass(frozen=True)
class CollisionCheckResult:
    """Outcome of pure-Python self-collision and ground clearance validation."""

    collision_free: bool
    reason: str
    min_ground_clearance_m: float


class CraneKinematics:
    """Analytical 4-DoF crane forward/inverse kinematics, Jacobian, and collision checker.

    Joint convention matches ``terra_description/urdf/crane_arm.xacro``:
      - ``base_yaw``: +Z rotation at ``(mount_x, mount_y, mount_z)``
      - ``boom_pitch``: -Y pitch at ``(0, 0, turret_height)`` (positive raises boom toward +Z)
      - ``stick_pitch``: -Y pitch at ``(l_boom, 0, 0)``
      - ``wrist_pitch``: -Y pitch at ``(l_stick, 0, 0)``
      - ``gripper_tcp_link``: fixed at ``l_wrist + tcp_offset_x`` along wrist +X axis
    """

    def __init__(self, cfg: Mapping[str, object]) -> None:
        crane_cfg = cfg["crane"]
        gripper_cfg = cfg["gripper"]
        chassis_cfg = cfg["chassis"]
        cargo_cfg = cfg["cargo_bay"]
        env_cfg = cfg.get("envelope", {})
        legs_cfg = cfg.get("legs", {})

        self.mount_x: float = float(crane_cfg["mount_x"])
        self.mount_y: float = float(crane_cfg["mount_y"])
        self.mount_z: float = float(crane_cfg["mount_z"])
        self.turret_height: float = float(crane_cfg["turret_height"])
        self.turret_radius: float = float(crane_cfg["turret_radius"])

        self.l_boom: float = float(crane_cfg["l_boom"])
        self.l_stick: float = float(crane_cfg["l_stick"])
        self.l_wrist: float = float(crane_cfg["l_wrist"])
        self.link_width: float = float(crane_cfg["link_width"])
        self.link_thickness: float = float(crane_cfg["link_thickness"])

        self.tcp_offset_x: float = float(gripper_cfg["tcp_offset_x"])
        self.l_eff: float = self.l_wrist + self.tcp_offset_x
        self.palm_radius: float = float(gripper_cfg["palm_radius"])
        self.palm_length: float = float(gripper_cfg["palm_length"])
        self.proximal_length: float = float(gripper_cfg["proximal_length"])
        self.distal_length: float = float(gripper_cfg["distal_length"])

        self.servo_effort_limit: float = float(crane_cfg.get("servo_effort_limit", 2.94))
        self.servo_velocity_limit: float = float(crane_cfg.get("servo_velocity_limit", 3.5))

        lim = crane_cfg["limits"]
        self.limits = CraneJointLimits(
            base_yaw_lower=float(lim["base_yaw_lower"]),
            base_yaw_upper=float(lim["base_yaw_upper"]),
            boom_pitch_lower=float(lim["boom_pitch_lower"]),
            boom_pitch_upper=float(lim["boom_pitch_upper"]),
            stick_pitch_lower=float(lim["stick_pitch_lower"]),
            stick_pitch_upper=float(lim["stick_pitch_upper"]),
            wrist_pitch_lower=float(lim["wrist_pitch_lower"]),
            wrist_pitch_upper=float(lim["wrist_pitch_upper"]),
        )

        stowed = crane_cfg["stowed_pose"]
        self.stowed_pose = CraneJointAngles(
            base_yaw=float(stowed["base_yaw"]),
            boom_pitch=float(stowed["boom_pitch"]),
            stick_pitch=float(stowed["stick_pitch"]),
            wrist_pitch=float(stowed["wrist_pitch"]),
        )

        # Chassis, cargo bay, and envelope specs for collision and stow planning
        self.base_link_z: float = float(chassis_cfg["base_link_z"])
        self.chassis_length: float = float(chassis_cfg["length"])
        self.chassis_width: float = float(chassis_cfg["width"])
        self.chassis_height: float = float(chassis_cfg["height"])
        self.upper_deck_z_local: float = float(chassis_cfg["upper_deck_z_local"])
        self.lower_deck_z_local: float = float(chassis_cfg["lower_deck_z_local"])

        self.cargo_length: float = float(cargo_cfg["length"])
        self.cargo_width: float = float(cargo_cfg["width"])
        self.cargo_height: float = float(cargo_cfg["height"])
        self.cargo_wall_thickness: float = float(cargo_cfg["wall_thickness"])
        self.cargo_mount_x: float = float(cargo_cfg["mount_x"])
        self.cargo_mount_y: float = float(cargo_cfg["mount_y"])
        self.cargo_mount_z: float = float(cargo_cfg["mount_z"])
        self.cargo_max_payload_mass: float = float(cargo_cfg["max_payload_mass"])
        self.cargo_drop_target: tuple[float, float, float] = (
            float(cargo_cfg["drop_target_x"]),
            float(cargo_cfg["drop_target_y"]),
            float(cargo_cfg["drop_target_z"]),
        )

        self.envelope_max_x: float = float(env_cfg.get("max_x", 0.500))
        self.envelope_max_y: float = float(env_cfg.get("max_y", 0.500))
        self.envelope_max_z: float = float(env_cfg.get("max_z", 0.500))
        self.envelope_max_stowed_z: float = float(env_cfg.get("max_stowed_z", 0.420))

        # Nominal leg standing pose for standalone RViz JointState publishing
        stance = legs_cfg.get("nominal_stance", {})
        self.nominal_leg_joints: dict[str, float] = {}
        for leg in LEG_ORDER:
            self.nominal_leg_joints[f"{leg}_coxa_joint"] = float(stance.get("coxa", 0.0))
            self.nominal_leg_joints[f"{leg}_femur_joint"] = float(stance.get("femur", 0.0))
            self.nominal_leg_joints[f"{leg}_tibia_joint"] = float(stance.get("tibia", -1.5))

    @classmethod
    def from_yaml(cls, config_path: str | Path) -> CraneKinematics:
        path = Path(config_path)
        with path.open("r", encoding="utf-8") as fh:
            cfg = yaml.safe_load(fh)
        return cls(cfg)

    @property
    def shoulder_origin(self) -> tuple[float, float, float]:
        """Boom pitch pivot origin in ``base_link`` frame."""
        return (self.mount_x, self.mount_y, self.mount_z + self.turret_height)

    @property
    def max_reach(self) -> float:
        """Maximum geometric radial reach from shoulder pivot to TCP."""
        return self.l_boom + self.l_stick + self.l_eff

    @property
    def ground_z_base_link(self) -> float:
        """Ground plane Z coordinate expressed in ``base_link`` frame."""
        return -self.base_link_z

    @property
    def cargo_rim_z_base_link(self) -> float:
        """Top rim Z coordinate of the rear cargo bay in ``base_link`` frame."""
        return self.cargo_mount_z + self.cargo_height

    def link_positions(self, angles: CraneJointAngles) -> CraneLinkPositions:
        """Return 3D positions of all crane joints and TCP in ``base_link``."""
        sx, sy, sz = self.shoulder_origin
        cy = math.cos(angles.base_yaw)
        syaw = math.sin(angles.base_yaw)

        q_b = angles.boom_pitch
        q_bs = q_b + angles.stick_pitch
        phi = q_bs + angles.wrist_pitch

        r1 = self.l_boom * math.cos(q_b)
        z1 = self.l_boom * math.sin(q_b)

        r2 = r1 + self.l_stick * math.cos(q_bs)
        z2 = z1 + self.l_stick * math.sin(q_bs)

        r_gb = r2 + self.l_wrist * math.cos(phi)
        z_gb = z2 + self.l_wrist * math.sin(phi)

        r_tcp = r2 + self.l_eff * math.cos(phi)
        z_tcp = z2 + self.l_eff * math.sin(phi)

        def to_base(r: float, z: float) -> tuple[float, float, float]:
            return (sx + r * cy, sy + r * syaw, sz + z)

        return CraneLinkPositions(
            turret_base=(self.mount_x, self.mount_y, self.mount_z),
            shoulder=(sx, sy, sz),
            elbow=to_base(r1, z1),
            wrist=to_base(r2, z2),
            gripper_base=to_base(r_gb, z_gb),
            tcp=to_base(r_tcp, z_tcp),
        )

    def forward_kinematics(self, angles: CraneJointAngles) -> CranePose:
        """Compute TCP pose ``(x, y, z, pitch, yaw)`` in ``base_link`` frame."""
        pts = self.link_positions(angles)
        phi = angles.boom_pitch + angles.stick_pitch + angles.wrist_pitch
        return CranePose(
            x=pts.tcp[0],
            y=pts.tcp[1],
            z=pts.tcp[2],
            pitch=phi,
            yaw=angles.base_yaw,
        )

    def tcp_in_base_footprint(self, angles: CraneJointAngles) -> tuple[float, float, float]:
        """Compute TCP ``(x, y, z)`` in ground-projected ``base_footprint`` frame."""
        pose = self.forward_kinematics(angles)
        return (pose.x, pose.y, pose.z + self.base_link_z)

    def jacobian(
        self,
        angles: CraneJointAngles,
    ) -> tuple[
        tuple[float, float, float, float],
        tuple[float, float, float, float],
        tuple[float, float, float, float],
        tuple[float, float, float, float],
    ]:
        """Analytical 4x4 Jacobian ``d(x, y, z, pitch) / d(yaw, boom, stick, wrist)``."""
        cy = math.cos(angles.base_yaw)
        sy = math.sin(angles.base_yaw)

        q_b = angles.boom_pitch
        q_bs = q_b + angles.stick_pitch
        phi = q_bs + angles.wrist_pitch

        lb_c = self.l_boom * math.cos(q_b)
        lb_s = self.l_boom * math.sin(q_b)
        ls_c = self.l_stick * math.cos(q_bs)
        ls_s = self.l_stick * math.sin(q_bs)
        le_c = self.l_eff * math.cos(phi)
        le_s = self.l_eff * math.sin(phi)

        r = lb_c + ls_c + le_c
        dr_db = -(lb_s + ls_s + le_s)
        dr_ds = -(ls_s + le_s)
        dr_dw = -le_s

        dz_db = r
        dz_ds = ls_c + le_c
        dz_dw = le_c

        return (
            (-r * sy, dr_db * cy, dr_ds * cy, dr_dw * cy),
            (r * cy, dr_db * sy, dr_ds * sy, dr_dw * sy),
            (0.0, dz_db, dz_ds, dz_dw),
            (0.0, 1.0, 1.0, 1.0),
        )

    def _solve_ik_fixed_pitch(
        self,
        target_xyz: Sequence[float],
        pitch: float,
        *,
        elbow_up: bool = True,
        flipped_yaw: bool = False,
        preferred_yaw: float = 0.0,
    ) -> CraneJointAngles | None:
        sx, sy, sz = self.shoulder_origin
        dx = float(target_xyz[0]) - sx
        dy = float(target_xyz[1]) - sy
        dz = float(target_xyz[2]) - sz

        horiz = math.hypot(dx, dy)
        if horiz < 1e-9:
            q_yaw = wrap_angle(preferred_yaw)
            r_tcp = 0.0
        else:
            base_az = math.atan2(dy, dx)
            if flipped_yaw:
                q_yaw = wrap_angle(base_az + math.pi)
                r_tcp = -horiz
            else:
                q_yaw = wrap_angle(base_az)
                r_tcp = horiz

        # Handle exact aft azimuth (+/-pi) when YAML limits round pi (e.g. +/-3.14159)
        if abs(abs(q_yaw) - math.pi) < 1e-4:
            if preferred_yaw < 0.0 and abs(self.limits.base_yaw_lower + math.pi) < 1e-3:
                q_yaw = self.limits.base_yaw_lower
            elif abs(self.limits.base_yaw_upper - math.pi) < 1e-3:
                q_yaw = self.limits.base_yaw_upper
            elif abs(self.limits.base_yaw_lower + math.pi) < 1e-3:
                q_yaw = self.limits.base_yaw_lower

        if not (self.limits.base_yaw_lower - 1e-5 <= q_yaw <= self.limits.base_yaw_upper + 1e-5):
            return None

        r_w = r_tcp - self.l_eff * math.cos(pitch)
        z_w = dz - self.l_eff * math.sin(pitch)

        d_sq = r_w * r_w + z_w * z_w
        denom = 2.0 * self.l_boom * self.l_stick
        if denom <= 0.0:
            return None

        cos_qs = (d_sq - self.l_boom * self.l_boom - self.l_stick * self.l_stick) / denom
        if cos_qs < -1.0 - 1e-6 or cos_qs > 1.0 + 1e-6:
            return None

        cos_qs_safe = _clamp(cos_qs, -1.0, 1.0)
        q_s = -math.acos(cos_qs_safe) if elbow_up else math.acos(cos_qs_safe)
        sin_qs = math.sin(q_s)

        alpha = math.atan2(z_w, r_w)
        beta = math.atan2(self.l_stick * sin_qs, self.l_boom + self.l_stick * cos_qs_safe)
        q_b = wrap_angle(alpha - beta)
        q_w = wrap_angle(pitch - (q_b + q_s))

        candidate = CraneJointAngles(
            base_yaw=q_yaw,
            boom_pitch=q_b,
            stick_pitch=q_s,
            wrist_pitch=q_w,
        )
        if not self.limits.contains(candidate):
            return None
        return candidate.clamped(self.limits)

    def inverse_kinematics(
        self,
        target_xyz: Sequence[float],
        *,
        pitch: float | None = None,
        preferred_pitch: float = -math.pi / 2.0,
        preferred_yaw: float = 0.0,
        allow_pitch_search: bool = False,
        elbow_up: bool = True,
        check_collision: bool = False,
        allow_ground_contact: bool = False,
    ) -> CraneJointAngles:
        """Analytical 4-DoF IK for target TCP ``(x, y, z)`` in ``base_link``.

        When ``pitch`` is specified and ``allow_pitch_search=False`` (default),
        solves strictly at that end-effector pitch (raising ``CraneIKUnreachableError``
        if unreachable or outside joint limits).
        When ``pitch is None`` or ``allow_pitch_search=True``, searches outward from
        ``preferred_pitch`` (or ``pitch``) to find the closest feasible pitch inside
        joint limits (and collision-free if ``check_collision=True``).
        """
        center_pitch = preferred_pitch if pitch is None else float(pitch)
        do_search = (pitch is None) or allow_pitch_search

        if not do_search:
            deltas = [0.0]
        else:
            deltas = [0.0]
            step = 0.04
            for k in range(1, 38):  # up to +/- 1.48 rad (~85 deg)
                deltas.append(k * step)
                deltas.append(-k * step)

        # Prefer requested elbow branch and non-flipped turret yaw first
        branch_order = [
            (elbow_up, False),
            (not elbow_up, False),
            (elbow_up, True),
            (not elbow_up, True),
        ]

        for delta in deltas:
            cand_pitch = center_pitch + delta
            for use_elbow_up, use_flipped in branch_order:
                sol = self._solve_ik_fixed_pitch(
                    target_xyz,
                    cand_pitch,
                    elbow_up=use_elbow_up,
                    flipped_yaw=use_flipped,
                    preferred_yaw=preferred_yaw,
                )
                if sol is None:
                    continue
                if check_collision:
                    chk = self.check_collision(sol, allow_ground_contact=allow_ground_contact)
                    if not chk.collision_free:
                        continue
                return sol

        raise CraneIKUnreachableError(
            f"Crane target ({target_xyz[0]:.4f}, {target_xyz[1]:.4f}, {target_xyz[2]:.4f}) m "
            f"(pitch={center_pitch:.3f} rad, search={do_search}) is unreachable within crane "
            f"link lengths and joint limits."
        )

    def check_collision(
        self,
        angles: CraneJointAngles,
        *,
        allow_ground_contact: bool = False,
        held_object_radius: float = 0.0,
    ) -> CollisionCheckResult:
        """Pure-Python geometric collision check against ground, chassis, and cargo bay."""
        if not self.limits.contains(angles):
            return CollisionCheckResult(False, "Joint angles exceed configured crane limits", -1.0)

        pts = self.link_positions(angles)
        z_ground = self.ground_z_base_link
        link_r = 0.45 * min(self.link_width, self.link_thickness)
        tcp_ground_margin = 0.0 if allow_ground_contact else max(0.03 * self.l_wrist, 0.2 * held_object_radius)

        # Chassis bounding box in base_link
        ch_hx = 0.5 * self.chassis_length
        ch_hy = 0.5 * self.chassis_width
        ch_z_min = self.lower_deck_z_local
        ch_z_max = self.upper_deck_z_local

        # Rear cargo bay outer walls & interior cavity in base_link
        bay_x_min = self.cargo_mount_x - 0.5 * self.cargo_length
        bay_x_max = self.cargo_mount_x + 0.5 * self.cargo_length
        bay_y_min = self.cargo_mount_y - 0.5 * self.cargo_width
        bay_y_max = self.cargo_mount_y + 0.5 * self.cargo_width
        bay_z_min = self.cargo_mount_z
        bay_z_max = self.cargo_mount_z + self.cargo_height

        # Inner open cavity where gripper TCP is permitted to descend during stow
        wall_pad = self.cargo_wall_thickness + 0.35 * self.link_thickness
        inner_x_min = bay_x_min + wall_pad
        inner_x_max = bay_x_max - wall_pad
        inner_y_min = bay_y_min + wall_pad
        inner_y_max = bay_y_max - wall_pad
        inner_z_floor = bay_z_min + self.cargo_wall_thickness

        def sample_segment(
            p0: tuple[float, float, float],
            p1: tuple[float, float, float],
            steps: int = 8,
            start_idx: int = 0,
        ) -> list[tuple[float, float, float]]:
            out: list[tuple[float, float, float]] = []
            for i in range(start_idx, steps + 1):
                t = i / float(steps)
                out.append((
                    p0[0] + t * (p1[0] - p0[0]),
                    p0[1] + t * (p1[1] - p0[1]),
                    p0[2] + t * (p1[2] - p0[2]),
                ))
            return out

        min_ground_clr = math.inf
        segments = [
            ("boom", pts.shoulder, pts.elbow, 2, link_r, False),
            ("stick", pts.elbow, pts.wrist, 0, link_r, False),
            ("wrist", pts.wrist, pts.gripper_base, 0, link_r, True),
            ("gripper", pts.gripper_base, pts.tcp, 0, tcp_ground_margin, True),
        ]

        for name, p0, p1, start_idx, ground_margin, allow_bay_interior in segments:
            for px, py, pz in sample_segment(p0, p1, steps=8, start_idx=start_idx):
                clr = pz - z_ground
                if clr < min_ground_clr:
                    min_ground_clr = clr
                if clr < ground_margin - 1e-6:
                    return CollisionCheckResult(
                        False,
                        f"Link '{name}' penetrates ground clearance (z={pz:.4f} m, ground={z_ground:.4f} m)",
                        clr,
                    )

                # Chassis AABB check (expanded slightly for link half-thickness)
                pad = 0.35 * self.link_thickness
                if (
                    -ch_hx - pad <= px <= ch_hx + pad
                    and -ch_hy - pad <= py <= ch_hy + pad
                    and ch_z_min - pad <= pz <= ch_z_max + 0.25 * pad
                ):
                    return CollisionCheckResult(
                        False,
                        f"Link '{name}' collides with chassis at ({px:.3f}, {py:.3f}, {pz:.3f})",
                        min_ground_clr,
                    )

                # Cargo bay wall/floor check
                in_bay_outer = (
                    bay_x_min - pad <= px <= bay_x_max + pad
                    and bay_y_min - pad <= py <= bay_y_max + pad
                    and bay_z_min <= pz <= bay_z_max + 0.25 * pad
                )
                if in_bay_outer:
                    in_open_cavity = (
                        allow_bay_interior
                        and inner_x_min <= px <= inner_x_max
                        and inner_y_min <= py <= inner_y_max
                        and pz >= inner_z_floor
                    )
                    if not in_open_cavity:
                        return CollisionCheckResult(
                            False,
                            f"Link '{name}' collides with cargo bay wall at ({px:.3f}, {py:.3f}, {pz:.3f})",
                            min_ground_clr,
                        )

        return CollisionCheckResult(True, "Collision-free", min_ground_clr)

    def stowed_extents_base_footprint(self) -> tuple[float, float, float]:
        """Return ``(max_abs_x, max_abs_y, max_z)`` across crane & gripper in stowed pose."""
        pts = self.link_positions(self.stowed_pose)
        phi = (
            self.stowed_pose.boom_pitch
            + self.stowed_pose.stick_pitch
            + self.stowed_pose.wrist_pitch
        )
        l_gripper_full = self.palm_length + self.proximal_length + self.distal_length
        cy = math.cos(self.stowed_pose.base_yaw)
        sy = math.sin(self.stowed_pose.base_yaw)
        tip = (
            pts.gripper_base[0] + l_gripper_full * math.cos(phi) * cy,
            pts.gripper_base[1] + l_gripper_full * math.cos(phi) * sy,
            pts.gripper_base[2] + l_gripper_full * math.sin(phi),
        )
        all_pts = (pts.shoulder, pts.elbow, pts.wrist, pts.gripper_base, pts.tcp, tip)
        margin = 0.5 * self.link_width
        max_x = max(abs(p[0]) + margin for p in all_pts)
        max_y = max(abs(p[1]) + margin for p in all_pts)
        max_z = max(p[2] + self.base_link_z + margin for p in all_pts)
        return (max_x, max_y, max_z)

    def compute_safe_transit_pose(
        self,
        yaw: float,
        *,
        clearance_ratio: float = 0.55,
    ) -> CraneJointAngles:
        """Compute a compact high-clearance transit pose at ``yaw`` that clears deck & cargo bay."""
        # Tuck elbow high above turret with gripper pointed downward above the cargo bay rim
        target_z = self.cargo_rim_z_base_link + clearance_ratio * self.cargo_height
        # Small positive radial offset from turret shoulder so boom+stick fold compactly overhead
        target_r = 0.55 * self.l_boom
        tx = self.mount_x + target_r * math.cos(yaw)
        ty = self.mount_y + target_r * math.sin(yaw)

        try:
            return self.inverse_kinematics(
                (tx, ty, target_z),
                pitch=-math.pi / 2.0,
                preferred_yaw=yaw,
                allow_pitch_search=True,
                elbow_up=True,
                check_collision=True,
            )
        except CraneIKUnreachableError:
            # Fallback: stowed fold rotated to requested yaw
            return CraneJointAngles(
                base_yaw=wrap_angle(yaw),
                boom_pitch=self.stowed_pose.boom_pitch,
                stick_pitch=self.stowed_pose.stick_pitch,
                wrist_pitch=self.stowed_pose.wrist_pitch,
            ).clamped(self.limits)
