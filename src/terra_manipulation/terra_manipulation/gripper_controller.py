"""Pure-Python, scale-invariant 3-finger adaptive gripper kinematics & controller.

Models the 120-degree symmetric underactuated 3-finger claw defined in
``terra_description/urdf/crane_arm.xacro`` and ``dimensions_05m.yaml``.
Zero ROS/rclpy dependencies for fast deterministic pytest verification.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from pathlib import Path
from typing import Mapping

import yaml

GRIPPER_MASTER_JOINT: str = "gripper_finger_1_proximal_joint"

GRIPPER_JOINT_NAMES: tuple[str, ...] = (
    "gripper_finger_1_proximal_joint",
    "gripper_finger_2_proximal_joint",
    "gripper_finger_3_proximal_joint",
    "gripper_finger_1_distal_joint",
    "gripper_finger_2_distal_joint",
    "gripper_finger_3_distal_joint",
)


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class GripperState(str, Enum):
    """Discrete operating states for the 3-finger adaptive gripper."""

    STOWED = "STOWED"
    OPENING = "OPENING"
    OPEN = "OPEN"
    CLOSING = "CLOSING"
    HOLDING = "HOLDING"
    CLOSED_EMPTY = "CLOSED_EMPTY"


@dataclass(frozen=True)
class GripperStatus:
    """Snapshot of gripper kinematics, aperture, effort, and grasp state."""

    state: GripperState
    proximal_position: float
    distal_position: float
    aperture_m: float
    effort_nm: float
    object_detected: bool


class GripperController:
    """Scale-invariant kinematics and closed-loop effort/aperture controller."""

    def __init__(
        self,
        cfg: Mapping[str, object],
        *,
        velocity_scale: float = 0.70,
        target_effort_ratio: float = 0.45,
        min_contact_effort_ratio: float = 0.15,
    ) -> None:
        g = cfg["gripper"]
        self.palm_radius: float = float(g["palm_radius"])
        self.palm_length: float = float(g["palm_length"])
        self.finger_radial_offset: float = float(g["finger_radial_offset"])
        self.proximal_length: float = float(g["proximal_length"])
        self.distal_length: float = float(g["distal_length"])
        self.finger_thickness: float = float(g["finger_thickness"])
        self.tcp_offset_x: float = float(g["tcp_offset_x"])

        self.effort_limit: float = float(g["effort_limit"])
        self.velocity_limit: float = float(g["velocity_limit"])
        self.proximal_lower: float = float(g["proximal_lower"])
        self.proximal_upper: float = float(g["proximal_upper"])
        self.stowed_position: float = float(g["stowed_position"])
        self.distal_mimic_multiplier: float = float(g["distal_mimic_multiplier"])
        self.distal_mimic_offset: float = float(g["distal_mimic_offset"])

        self.velocity_scale: float = _clamp(float(velocity_scale), 0.05, 1.0)
        self.target_effort_nm: float = _clamp(float(target_effort_ratio), 0.1, 0.95) * self.effort_limit
        self.min_contact_effort_nm: float = (
            _clamp(float(min_contact_effort_ratio), 0.05, 0.8) * self.effort_limit
        )

        # Runtime state
        self._position: float = self.stowed_position
        self._target_position: float = self.stowed_position
        self._effort_nm: float = 0.0
        self._state: GripperState = GripperState.STOWED
        self._grasp_mode: bool = False
        self._active_target_effort_nm: float = self.target_effort_nm
        self._sim_object_diameter_m: float | None = None

    @classmethod
    def from_yaml(
        cls,
        config_path: str | Path,
        *,
        velocity_scale: float = 0.70,
        target_effort_ratio: float = 0.45,
        min_contact_effort_ratio: float = 0.15,
    ) -> GripperController:
        path = Path(config_path)
        with path.open("r", encoding="utf-8") as fh:
            cfg = yaml.safe_load(fh)
        return cls(
            cfg,
            velocity_scale=velocity_scale,
            target_effort_ratio=target_effort_ratio,
            min_contact_effort_ratio=min_contact_effort_ratio,
        )

    def distal_angle(self, q_proximal: float) -> float:
        """Compute passive tendon-coupled distal joint angle matching URDF mimic tag."""
        return self.distal_mimic_multiplier * q_proximal + self.distal_mimic_offset

    def fingertip_radius(self, q_proximal: float) -> float:
        """Radial distance from grasp centerline to fingertip at ``q_proximal`` (m)."""
        q_dist = self.distal_angle(q_proximal)
        return (
            self.finger_radial_offset
            - self.proximal_length * math.sin(q_proximal)
            - self.distal_length * math.sin(q_proximal + q_dist)
        )

    def aperture_diameter(self, q_proximal: float) -> float:
        """Inscribed fingertip grasp aperture diameter (m) at ``q_proximal``."""
        return 2.0 * self.fingertip_radius(q_proximal)

    @property
    def max_aperture_m(self) -> float:
        """Maximum fully-open grasp aperture diameter (m)."""
        return self.aperture_diameter(self.proximal_lower)

    @property
    def min_aperture_m(self) -> float:
        """Minimum fully-closed grasp aperture diameter (m)."""
        return self.aperture_diameter(self.proximal_upper)

    @property
    def position(self) -> float:
        return self._position

    @property
    def state(self) -> GripperState:
        return self._state

    @property
    def effort_nm(self) -> float:
        return self._effort_nm

    def joint_angle_for_diameter(self, diameter_m: float, *, clamp: bool = False) -> float:
        """Invert ``aperture_diameter(q) = diameter_m`` via bisection."""
        d_min = self.min_aperture_m
        d_max = self.max_aperture_m
        if not clamp and (diameter_m < d_min - 1e-6 or diameter_m > d_max + 1e-6):
            raise ValueError(
                f"Requested diameter {diameter_m:.4f} m outside gripper aperture "
                f"[{d_min:.4f}, {d_max:.4f}] m"
            )
        target = _clamp(float(diameter_m), d_min, d_max)

        # aperture_diameter(q) is strictly monotonically decreasing over [proximal_lower, proximal_upper]
        lo = self.proximal_lower
        hi = self.proximal_upper
        for _ in range(44):
            mid = 0.5 * (lo + hi)
            if self.aperture_diameter(mid) > target:
                lo = mid
            else:
                hi = mid
        return 0.5 * (lo + hi)

    def pre_grasp_angle(self, object_diameter_m: float, clearance_ratio: float = 0.25) -> float:
        """Return safe open proximal joint angle clearing an object of ``object_diameter_m``."""
        padded_diameter = object_diameter_m * (1.0 + clearance_ratio) + 0.10 * self.max_aperture_m
        return self.joint_angle_for_diameter(padded_diameter, clamp=True)

    def all_joint_positions(self, q_proximal: float | None = None) -> dict[str, float]:
        """Return all 6 URDF finger joint positions obeying mimic coupling."""
        q_p = self._position if q_proximal is None else _clamp(
            float(q_proximal), self.proximal_lower, self.proximal_upper
        )
        q_d = self.distal_angle(q_p)
        return {
            "gripper_finger_1_proximal_joint": q_p,
            "gripper_finger_2_proximal_joint": q_p,
            "gripper_finger_3_proximal_joint": q_p,
            "gripper_finger_1_distal_joint": q_d,
            "gripper_finger_2_distal_joint": q_d,
            "gripper_finger_3_distal_joint": q_d,
        }

    def command_open(self, diameter_m: float | None = None) -> float:
        """Command gripper to open fully or to a target aperture diameter (m)."""
        self._grasp_mode = False
        self._sim_object_diameter_m = None
        if diameter_m is None:
            self._target_position = self.proximal_lower
        else:
            self._target_position = self.joint_angle_for_diameter(diameter_m, clamp=True)
        self._state = GripperState.OPENING
        return self._target_position

    def command_stow(self) -> float:
        """Command gripper to its compact stowed position."""
        self._grasp_mode = False
        self._sim_object_diameter_m = None
        self._target_position = self.stowed_position
        self._state = GripperState.OPENING if self._target_position < self._position else GripperState.CLOSING
        return self._target_position

    def command_position(self, q_proximal: float) -> float:
        """Command gripper directly to a clamped proximal angle (for manual teleop)."""
        self._grasp_mode = False
        self._sim_object_diameter_m = None
        self._target_position = _clamp(float(q_proximal), self.proximal_lower, self.proximal_upper)
        self._state = GripperState.OPENING if self._target_position < self._position else GripperState.CLOSING
        return self._target_position

    def command_grasp(
        self,
        expected_diameter_m: float | None = None,
        *,
        target_effort_ratio: float | None = None,
    ) -> float:
        """Initiate adaptive closing grasp until contact effort reaches target."""
        self._grasp_mode = True
        self._sim_object_diameter_m = (
            None if expected_diameter_m is None else max(0.0, float(expected_diameter_m))
        )
        if target_effort_ratio is not None:
            self._active_target_effort_nm = _clamp(float(target_effort_ratio), 0.1, 0.95) * self.effort_limit
        else:
            self._active_target_effort_nm = self.target_effort_nm
        self._target_position = self.proximal_upper
        self._state = GripperState.CLOSING
        return self._target_position

    def _simulated_contact_effort(self, q_prox: float, obj_diameter_m: float | None) -> float:
        """Compliant tendon contact effort model (scale-invariant via max_aperture_m)."""
        if obj_diameter_m is None or obj_diameter_m <= 0.0:
            return 0.0
        aperture = self.aperture_diameter(q_prox)
        compression = obj_diameter_m - aperture
        if compression <= 0.0:
            return 0.0
        # Full effort_limit reached at 12% of max_aperture elastic tendon deflection
        stiffness = self.effort_limit / max(1e-6, 0.12 * self.max_aperture_m)
        return _clamp(stiffness * compression, 0.0, self.effort_limit)

    def step(
        self,
        dt: float,
        *,
        measured_effort_nm: float | None = None,
        simulated_object_diameter_m: float | None = None,
    ) -> GripperStatus:
        """Advance gripper state by ``dt`` seconds within servo velocity limits."""
        dt_safe = max(0.0, float(dt))
        max_delta = self.velocity_limit * self.velocity_scale * dt_safe

        obj_d = (
            self._sim_object_diameter_m
            if simulated_object_diameter_m is None
            else simulated_object_diameter_m
        )

        # Hold position while maintaining grasp
        if self._state == GripperState.HOLDING:
            self._effort_nm = (
                float(measured_effort_nm)
                if measured_effort_nm is not None
                else self._simulated_contact_effort(self._position, obj_d)
            )
            # Detect slip / object loss if effort drops below minimum contact threshold
            if self._effort_nm < self.min_contact_effort_nm:
                self._state = GripperState.CLOSING
            return self.status()

        diff = self._target_position - self._position
        if abs(diff) <= max_delta:
            self._position = self._target_position
        else:
            self._position += math.copysign(max_delta, diff)
        self._position = _clamp(self._position, self.proximal_lower, self.proximal_upper)

        if measured_effort_nm is not None:
            self._effort_nm = max(0.0, float(measured_effort_nm))
        else:
            self._effort_nm = self._simulated_contact_effort(self._position, obj_d)

        if self._grasp_mode:
            if self._effort_nm >= self._active_target_effort_nm:
                self._target_position = self._position
                self._state = GripperState.HOLDING
            elif abs(self._position - self.proximal_upper) <= 1e-6:
                if self._effort_nm >= self.min_contact_effort_nm:
                    self._state = GripperState.HOLDING
                else:
                    self._state = GripperState.CLOSED_EMPTY
            else:
                self._state = GripperState.CLOSING
        else:
            if abs(self._position - self._target_position) <= 1e-6:
                if abs(self._target_position - self.stowed_position) <= 1e-6:
                    self._state = GripperState.STOWED
                else:
                    self._state = GripperState.OPEN
            else:
                self._state = GripperState.OPENING if diff < 0.0 else GripperState.CLOSING

        return self.status()

    def status(self) -> GripperStatus:
        """Return immutable snapshot of current gripper state."""
        return GripperStatus(
            state=self._state,
            proximal_position=self._position,
            distal_position=self.distal_angle(self._position),
            aperture_m=self.aperture_diameter(self._position),
            effort_nm=self._effort_nm,
            object_detected=(self._state == GripperState.HOLDING),
        )
