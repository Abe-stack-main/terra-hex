"""Pure-Python, scale-invariant 3-DoF hexapod leg kinematics & stability geometry.

All link lengths, hip mount coordinates, joint limits, and nominal stance heights
are loaded from the robot dimensions YAML file (e.g., ``dimensions_05m.yaml``).
Zero ROS/rclpy dependencies so unit tests execute rapidly in plain pytest.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Mapping, Sequence

import yaml

# Canonical leg ordering across URDF, joint commands, and odometry
LEG_ORDER: tuple[str, ...] = ("fl", "ml", "rl", "fr", "mr", "rr")


class IKUnreachableError(ValueError):
    """Raised when a target foot position is outside geometric reach or joint limits."""


@dataclass(frozen=True)
class LegMount:
    """Hip mount pose relative to ``base_link``."""

    name: str
    x: float
    y: float
    z: float
    yaw: float


@dataclass(frozen=True)
class JointLimits:
    """Revolute joint limits for a 3-DoF leg (radians)."""

    coxa_lower: float
    coxa_upper: float
    femur_lower: float
    femur_upper: float
    tibia_lower: float
    tibia_upper: float

    def contains(self, angles: JointAngles, tol: float = 1e-6) -> bool:
        return (
            self.coxa_lower - tol <= angles.coxa <= self.coxa_upper + tol
            and self.femur_lower - tol <= angles.femur <= self.femur_upper + tol
            and self.tibia_lower - tol <= angles.tibia <= self.tibia_upper + tol
        )


@dataclass(frozen=True)
class JointAngles:
    """Joint angles (radians) for one RRR hexapod leg."""

    coxa: float
    femur: float
    tibia: float

    def as_tuple(self) -> tuple[float, float, float]:
        return (self.coxa, self.femur, self.tibia)

    def clamped(self, limits: JointLimits) -> JointAngles:
        return JointAngles(
            coxa=_clamp(self.coxa, limits.coxa_lower, limits.coxa_upper),
            femur=_clamp(self.femur, limits.femur_lower, limits.femur_upper),
            tibia=_clamp(self.tibia, limits.tibia_lower, limits.tibia_upper),
        )


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def wrap_angle(angle: float) -> float:
    """Wrap an angle in radians to ``(-pi, pi]``."""
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped == -math.pi else wrapped


class HexapodKinematics:
    """Analytical 3-DoF RRR hexapod forward/inverse kinematics and Jacobian.

    Joint convention matches ``terra_description/urdf/leg_macro.xacro``:
      - ``coxa``: Z-axis rotation added to ``mount.yaw``
      - ``femur``: -Y-axis pitch (positive lifts knee toward +Z)
      - ``tibia``: -Y-axis pitch (negative flexes tibia downward in knee-up posture)
    """

    def __init__(self, cfg: Mapping[str, object]) -> None:
        legs_cfg = cfg["legs"]
        chassis_cfg = cfg["chassis"]
        cargo_cfg = cfg["cargo_bay"]
        crane_cfg = cfg.get("crane", {})
        gripper_cfg = cfg.get("gripper", {})
        sensors_cfg = cfg.get("sensors", {})

        self.l1_coxa: float = float(legs_cfg["l1_coxa"])
        self.l2_femur: float = float(legs_cfg["l2_femur"])
        self.l3_tibia: float = float(legs_cfg["l3_tibia"])
        self.nominal_radial_reach: float = float(legs_cfg["nominal_radial_reach"])
        self.foot_radius: float = float(legs_cfg["foot_radius"])
        self.servo_effort_limit: float = float(legs_cfg.get("servo_effort_limit", 2.94))
        self.servo_velocity_limit: float = float(legs_cfg.get("servo_velocity_limit", 4.5))

        self.base_link_z: float = float(chassis_cfg["base_link_z"])
        self.ground_clearance: float = float(chassis_cfg["ground_clearance"])
        self.chassis_length: float = float(chassis_cfg["length"])
        self.chassis_width: float = float(chassis_cfg["width"])
        self.chassis_height: float = float(chassis_cfg["height"])

        self.cargo_mount_xy: tuple[float, float] = (
            float(cargo_cfg["mount_x"]),
            float(cargo_cfg["mount_y"]),
        )
        self.max_payload_mass: float = float(cargo_cfg["max_payload_mass"])

        # Compute total prototype dry mass from YAML component masses
        leg_mass = 6.0 * (
            float(legs_cfg["coxa_mass"])
            + float(legs_cfg["femur_mass"])
            + float(legs_cfg["tibia_mass"])
        )
        crane_mass = sum(
            float(crane_cfg.get(k, 0.0))
            for k in ("turret_mass", "boom_mass", "stick_mass", "wrist_mass")
        )
        gripper_mass = float(gripper_cfg.get("palm_mass", 0.0)) + 3.0 * (
            float(gripper_cfg.get("proximal_mass", 0.0))
            + float(gripper_cfg.get("distal_mass", 0.0))
        )
        sensor_mass = sum(
            float(s.get("mass", 0.0))
            for s in sensors_cfg.values()
            if isinstance(s, Mapping)
        )
        self.dry_mass_kg: float = (
            float(chassis_cfg["mass"])
            + float(cargo_cfg["mass"])
            + leg_mass
            + crane_mass
            + gripper_mass
            + sensor_mass
        )

        lim = legs_cfg["limits"]
        self.limits = JointLimits(
            coxa_lower=float(lim["coxa_lower"]),
            coxa_upper=float(lim["coxa_upper"]),
            femur_lower=float(lim["femur_lower"]),
            femur_upper=float(lim["femur_upper"]),
            tibia_lower=float(lim["tibia_lower"]),
            tibia_upper=float(lim["tibia_upper"]),
        )

        stance_cfg = legs_cfg["nominal_stance"]
        self.nominal_stance_angles = JointAngles(
            coxa=float(stance_cfg["coxa"]),
            femur=float(stance_cfg["femur"]),
            tibia=float(stance_cfg["tibia"]),
        )

        mounts_cfg = legs_cfg["mounts"]
        self.mounts: dict[str, LegMount] = {}
        for leg_name in LEG_ORDER:
            m = mounts_cfg[leg_name]
            self.mounts[leg_name] = LegMount(
                name=leg_name,
                x=float(m["x"]),
                y=float(m["y"]),
                z=float(m["z"]),
                yaw=float(m["yaw"]),
            )

        # Optional crane/gripper stowed defaults for full JointState publishing
        stowed = crane_cfg.get("stowed_pose", {})
        self.stowed_crane_joints: dict[str, float] = {
            "crane_base_yaw_joint": float(stowed.get("base_yaw", 0.0)),
            "crane_boom_pitch_joint": float(stowed.get("boom_pitch", 0.0)),
            "crane_stick_pitch_joint": float(stowed.get("stick_pitch", 0.0)),
            "crane_wrist_pitch_joint": float(stowed.get("wrist_pitch", 0.0)),
        }
        q_grip = float(gripper_cfg.get("stowed_position", -0.2))
        q_distal = (
            q_grip * float(gripper_cfg.get("distal_mimic_multiplier", 0.55))
            + float(gripper_cfg.get("distal_mimic_offset", 0.45))
        )
        self.stowed_gripper_joints: dict[str, float] = {
            "gripper_finger_1_proximal_joint": q_grip,
            "gripper_finger_2_proximal_joint": q_grip,
            "gripper_finger_3_proximal_joint": q_grip,
            "gripper_finger_1_distal_joint": q_distal,
            "gripper_finger_2_distal_joint": q_distal,
            "gripper_finger_3_distal_joint": q_distal,
        }

    @classmethod
    def from_yaml(cls, config_path: str | Path) -> HexapodKinematics:
        path = Path(config_path)
        with path.open("r", encoding="utf-8") as fh:
            cfg = yaml.safe_load(fh)
        return cls(cfg)

    def leg_joint_names(self) -> list[str]:
        """Return the 18 canonical leg joint names in ``LEG_ORDER``."""
        names: list[str] = []
        for leg in LEG_ORDER:
            names.extend((f"{leg}_coxa_joint", f"{leg}_femur_joint", f"{leg}_tibia_joint"))
        return names

    def forward_kinematics(
        self,
        leg_name: str,
        coxa: float,
        femur: float,
        tibia: float,
    ) -> tuple[float, float, float]:
        """Compute foot-tip ``(x, y, z)`` in ``base_link`` frame."""
        mount = self.mounts[leg_name]
        r_local = (
            self.l1_coxa
            + self.l2_femur * math.cos(femur)
            + self.l3_tibia * math.cos(femur + tibia)
        )
        z_local = self.l2_femur * math.sin(femur) + self.l3_tibia * math.sin(femur + tibia)

        yaw = mount.yaw + coxa
        x = mount.x + r_local * math.cos(yaw)
        y = mount.y + r_local * math.sin(yaw)
        z = mount.z + z_local
        return (x, y, z)

    def foot_in_base_footprint(
        self,
        leg_name: str,
        coxa: float,
        femur: float,
        tibia: float,
        body_height: float | None = None,
    ) -> tuple[float, float, float]:
        """Compute foot-tip ``(x, y, z)`` in ground-projected ``base_footprint`` frame."""
        x, y, z = self.forward_kinematics(leg_name, coxa, femur, tibia)
        h = self.base_link_z if body_height is None else float(body_height)
        return (x, y, z + h)

    def inverse_kinematics(
        self,
        leg_name: str,
        target_xyz: Sequence[float],
        *,
        clamp: bool = False,
    ) -> JointAngles:
        """Analytical knee-up 3-DoF IK for target foot ``(x, y, z)`` in ``base_link``.

        When ``clamp=False`` (default), raises ``IKUnreachableError`` if the target
        lies outside geometric workspace or configured joint limits.
        When ``clamp=True``, projects unreachable targets onto the nearest valid
        configuration inside joint limits for safe real-time execution.
        """
        mount = self.mounts[leg_name]
        dx = float(target_xyz[0]) - mount.x
        dy = float(target_xyz[1]) - mount.y
        dz = float(target_xyz[2]) - mount.z

        horiz = math.hypot(dx, dy)
        if horiz < 1e-9:
            raw_q1 = 0.0
        else:
            raw_q1 = wrap_angle(math.atan2(dy, dx) - mount.yaw)

        if not clamp and not (self.limits.coxa_lower - 1e-6 <= raw_q1 <= self.limits.coxa_upper + 1e-6):
            raise IKUnreachableError(
                f"Leg '{leg_name}' coxa angle {raw_q1:.4f} rad outside "
                f"[{self.limits.coxa_lower:.4f}, {self.limits.coxa_upper:.4f}]"
            )
        q1 = _clamp(raw_q1, self.limits.coxa_lower, self.limits.coxa_upper)

        yaw = mount.yaw + q1
        # Project horizontal vector onto the active coxa sagittal plane
        r_radial = dx * math.cos(yaw) + dy * math.sin(yaw)
        u = r_radial - self.l1_coxa
        v = dz

        d_sq = u * u + v * v
        denom = 2.0 * self.l2_femur * self.l3_tibia
        cos_q3 = (d_sq - self.l2_femur * self.l2_femur - self.l3_tibia * self.l3_tibia) / denom

        if not clamp and (cos_q3 < -1.0 - 1e-6 or cos_q3 > 1.0 + 1e-6):
            raise IKUnreachableError(
                f"Leg '{leg_name}' target ({target_xyz[0]:.4f}, {target_xyz[1]:.4f}, {target_xyz[2]:.4f}) "
                f"unreachable: planar distance {math.sqrt(d_sq):.4f} m outside "
                f"[{abs(self.l2_femur - self.l3_tibia):.4f}, {self.l2_femur + self.l3_tibia:.4f}] m"
            )

        cos_q3_safe = _clamp(cos_q3, -1.0, 1.0)
        # Knee-up posture selects negative tibia flexion (q3 < 0)
        q3 = -math.acos(cos_q3_safe)
        sin_q3 = math.sin(q3)

        alpha = math.atan2(v, u)
        beta = math.atan2(self.l3_tibia * sin_q3, self.l2_femur + self.l3_tibia * cos_q3_safe)
        q2 = wrap_angle(alpha - beta)

        angles = JointAngles(coxa=q1, femur=q2, tibia=q3)
        if not clamp and not self.limits.contains(angles):
            raise IKUnreachableError(
                f"Leg '{leg_name}' IK solution {angles} violates joint limits {self.limits}"
            )
        return angles.clamped(self.limits)

    def leg_jacobian(
        self,
        leg_name: str,
        coxa: float,
        femur: float,
        tibia: float,
    ) -> tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]:
        """Return analytical 3x3 Jacobian ``d(x, y, z) / d(coxa, femur, tibia)`` in ``base_link``."""
        mount = self.mounts[leg_name]
        yaw = mount.yaw + coxa
        cy, sy = math.cos(yaw), math.sin(yaw)

        l2_c2 = self.l2_femur * math.cos(femur)
        l2_s2 = self.l2_femur * math.sin(femur)
        l3_c23 = self.l3_tibia * math.cos(femur + tibia)
        l3_s23 = self.l3_tibia * math.sin(femur + tibia)

        r_local = self.l1_coxa + l2_c2 + l3_c23
        dr_dq2 = -(l2_s2 + l3_s23)
        dr_dq3 = -l3_s23
        dz_dq2 = l2_c2 + l3_c23
        dz_dq3 = l3_c23

        return (
            (-r_local * sy, dr_dq2 * cy, dr_dq3 * cy),
            (r_local * cy, dr_dq2 * sy, dr_dq3 * sy),
            (0.0, dz_dq2, dz_dq3),
        )

    def nominal_foot_positions(
        self,
        body_height: float | None = None,
    ) -> dict[str, tuple[float, float, float]]:
        """Return nominal standing foot ``(x, y, z)`` positions in ``base_link``."""
        z_ground = -(self.base_link_z if body_height is None else float(body_height))
        positions: dict[str, tuple[float, float, float]] = {}
        for leg_name in LEG_ORDER:
            m = self.mounts[leg_name]
            x = m.x + self.nominal_radial_reach * math.cos(m.yaw)
            y = m.y + self.nominal_radial_reach * math.sin(m.yaw)
            positions[leg_name] = (x, y, z_ground)
        return positions

    def solve_all_legs(
        self,
        foot_positions: Mapping[str, Sequence[float]],
        *,
        clamp: bool = True,
    ) -> dict[str, JointAngles]:
        """Solve IK for all 6 legs given a ``{leg_name: (x, y, z)}`` map."""
        return {
            leg: self.inverse_kinematics(leg, foot_positions[leg], clamp=clamp)
            for leg in LEG_ORDER
        }


def _cross_2d(o: tuple[float, float], a: tuple[float, float], b: tuple[float, float]) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def compute_support_polygon_2d(
    points_xy: Sequence[Sequence[float]],
) -> list[tuple[float, float]]:
    """Compute counter-clockwise 2D convex hull of stance foot contact points."""
    pts = sorted({(float(p[0]), float(p[1])) for p in points_xy})
    if len(pts) <= 2:
        return pts

    lower: list[tuple[float, float]] = []
    for p in pts:
        while len(lower) >= 2 and _cross_2d(lower[-2], lower[-1], p) <= 0.0:
            lower.pop()
        lower.append(p)

    upper: list[tuple[float, float]] = []
    for p in reversed(pts):
        while len(upper) >= 2 and _cross_2d(upper[-2], upper[-1], p) <= 0.0:
            upper.pop()
        upper.append(p)

    return lower[:-1] + upper[:-1]


def support_polygon_margin(
    stance_feet_xy: Sequence[Sequence[float]],
    com_xy: Sequence[float] = (0.0, 0.0),
) -> float:
    """Signed static stability margin (m) from projected CoM to support polygon edges.

    Positive values mean the CoM lies strictly inside the convex support polygon;
    zero means on the boundary; negative values indicate static instability.
    """
    hull = compute_support_polygon_2d(stance_feet_xy)
    if len(hull) < 3:
        return -1.0

    cx, cy = float(com_xy[0]), float(com_xy[1])
    min_inward_dist = math.inf
    n = len(hull)
    for i in range(n):
        x1, y1 = hull[i]
        x2, y2 = hull[(i + 1) % n]
        ex = x2 - x1
        ey = y2 - y1
        edge_len = math.hypot(ex, ey)
        if edge_len < 1e-12:
            continue
        # For CCW hull, inward unit normal is (-ey / edge_len, ex / edge_len)
        inward_dist = ((cx - x1) * (-ey) + (cy - y1) * ex) / edge_len
        if inward_dist < min_inward_dist:
            min_inward_dist = inward_dist

    return -1.0 if not math.isfinite(min_inward_dist) else min_inward_dist
