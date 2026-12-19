"""Pure-Python Tripod/Ripple/Wave gait scheduler & holonomic foot trajectory generator.

Supports online smooth transitions between statically stable hexapod gaits,
scale-invariant stride limiting derived from ``HexapodKinematics``, cycloidal
zero-impact swing arcs, and automatic Wave gait safety enforcement under heavy
cargo or steep slopes.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Mapping

from terra_locomotion.kinematics import LEG_ORDER, HexapodKinematics

# Gait IDs matching terra_interfaces/srv/SetGait.srv and msg/GaitCmd.msg
GAIT_TRIPOD: int = 0
GAIT_RIPPLE: int = 1
GAIT_WAVE: int = 2
GAIT_STANCE: int = 3

GAIT_NAMES: dict[int, str] = {
    GAIT_TRIPOD: "TRIPOD",
    GAIT_RIPPLE: "RIPPLE",
    GAIT_WAVE: "WAVE",
    GAIT_STANCE: "STANCE",
}

GAIT_NAME_TO_ID: dict[str, int] = {v: k for k, v in GAIT_NAMES.items()}

# Canonical duty factors (stance fraction of cycle)
DEFAULT_DUTY_FACTORS: dict[int, float] = {
    GAIT_TRIPOD: 0.50,
    GAIT_RIPPLE: 2.0 / 3.0,
    GAIT_WAVE: 5.0 / 6.0,
    GAIT_STANCE: 1.0,
}

# Scale cycle frequency per gait so swing duration stays within actuator velocity limits
# (Wave has 1/6 swing fraction vs 1/2 for Tripod, so running Wave slower prevents swing spikes)
GAIT_FREQUENCY_SCALE: dict[int, float] = {
    GAIT_TRIPOD: 1.00,
    GAIT_RIPPLE: 0.70,
    GAIT_WAVE: 0.45,
    GAIT_STANCE: 1.00,
}

# Phase offsets per leg in [0, 1) ensuring symmetric support polygons at all phases:
# - Tripod: alternating triangles {fl, mr, rl} and {fr, ml, rr}
# - Ripple: 6-phase staggered pairs always swinging 1 left + 1 right leg simultaneously
# - Wave: single-leg rear-to-front alternating sweep (5 legs always on ground)
GAIT_PHASE_OFFSETS: dict[int, dict[str, float]] = {
    GAIT_TRIPOD: {
        "fl": 0.0,
        "mr": 0.0,
        "rl": 0.0,
        "fr": 0.5,
        "ml": 0.5,
        "rr": 0.5,
    },
    GAIT_RIPPLE: {
        "fl": 0.0 / 6.0,
        "rr": 1.0 / 6.0,
        "ml": 2.0 / 6.0,
        "fr": 3.0 / 6.0,
        "rl": 4.0 / 6.0,
        "mr": 5.0 / 6.0,
    },
    GAIT_WAVE: {
        "rl": 0.0 / 6.0,
        "ml": 1.0 / 6.0,
        "fl": 2.0 / 6.0,
        "rr": 3.0 / 6.0,
        "mr": 4.0 / 6.0,
        "fr": 5.0 / 6.0,
    },
    GAIT_STANCE: {leg: 0.0 for leg in LEG_ORDER},
}


@dataclass
class GaitParams:
    """Scale-invariant gait tuning parameters."""

    gait_type: int = GAIT_TRIPOD
    duty_factor: float | None = None
    step_height_ratio: float = 0.30     # Fraction of l2_femur
    step_height_override: float | None = None
    step_frequency: float = 1.0         # Cycles per second (Hz)
    body_height: float | None = None    # Defaults to kinematics.base_link_z
    max_stride_ratio: float = 0.42      # Max half-stride as fraction of l2_femur
    velocity_deadband: float = 1e-4
    idle_settle_rate: float = 4.0       # Exponential settle rate (1/s) when stationary
    auto_wave_payload_kg: float = 0.50
    auto_wave_slope_rad: float = 0.2618 # 15 deg


@dataclass(frozen=True)
class GaitCommand:
    """Holonomic body velocity command expressed in ``base_link``."""

    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0


@dataclass(frozen=True)
class GaitStepOutput:
    """Output of a single gait scheduler tick."""

    foot_positions: dict[str, tuple[float, float, float]]
    in_stance: dict[str, bool]
    cycle_phase: float
    active_gait: int
    duty_factor: float
    stride_scale: float


def _cycloid_progress(u: float) -> float:
    """Smooth [0, 1] -> [0, 1] cycloid with zero derivative at u=0 and u=1."""
    return u - math.sin(2.0 * math.pi * u) / (2.0 * math.pi)


def _raised_cosine_lift(u: float) -> float:
    """Smooth [0, 1] -> [0, 1] bell with zero velocity at liftoff and touchdown."""
    return 0.5 * (1.0 - math.cos(2.0 * math.pi * u))


class GaitGenerator:
    """Holonomic hexapod gait phase scheduler and foot trajectory generator."""

    def __init__(
        self,
        kinematics: HexapodKinematics,
        params: GaitParams | None = None,
    ) -> None:
        self._kin = kinematics
        self._params = params if params is not None else GaitParams()
        if self._params.gait_type not in GAIT_NAMES:
            raise ValueError(f"Unsupported gait_type: {self._params.gait_type}")

        self._phase: float = 0.0
        self._body_height: float = (
            self._kin.base_link_z
            if self._params.body_height is None
            else float(self._params.body_height)
        )
        self._current_feet: dict[str, tuple[float, float, float]] = (
            self._kin.nominal_foot_positions(self._body_height)
        )
        self._in_stance: dict[str, bool] = {leg: True for leg in LEG_ORDER}

        # Smooth transition blending state
        self._transition_duration: float = 0.0
        self._transition_elapsed: float = 0.0
        self._transition_start_feet: dict[str, tuple[float, float, float]] = dict(
            self._current_feet
        )

    @property
    def active_gait(self) -> int:
        return self._params.gait_type

    @property
    def active_gait_name(self) -> str:
        return GAIT_NAMES[self._params.gait_type]

    @property
    def duty_factor(self) -> float:
        if self._params.duty_factor is not None:
            return max(0.5, min(1.0, float(self._params.duty_factor)))
        return DEFAULT_DUTY_FACTORS[self._params.gait_type]

    @property
    def step_height(self) -> float:
        if self._params.step_height_override is not None:
            return max(0.0, float(self._params.step_height_override))
        return max(0.0, self._params.step_height_ratio * self._kin.l2_femur)

    @property
    def body_height(self) -> float:
        return self._body_height

    @property
    def effective_frequency(self) -> float:
        """Gait-adjusted cycle frequency (Hz) keeping swing velocity actuator-safe."""
        scale = GAIT_FREQUENCY_SCALE.get(self._params.gait_type, 1.0)
        return max(1e-3, float(self._params.step_frequency) * scale)

    @property
    def cycle_phase(self) -> float:
        return self._phase

    def reset(self, phase: float = 0.0) -> None:
        """Reset gait phase and place all feet at nominal stance."""
        self._phase = phase % 1.0
        self._current_feet = self._kin.nominal_foot_positions(self._body_height)
        self._in_stance = {leg: True for leg in LEG_ORDER}
        self._transition_duration = 0.0
        self._transition_elapsed = 0.0

    def set_gait(self, gait_type: int, transition_duration_s: float = 0.4) -> tuple[bool, str]:
        """Request an online transition to a new gait mode."""
        if gait_type not in GAIT_NAMES:
            return False, f"Unknown gait_type {gait_type}; valid IDs: {sorted(GAIT_NAMES)}"

        if gait_type == self._params.gait_type and self._params.duty_factor is None:
            return True, f"Already in {GAIT_NAMES[gait_type]} gait"

        self._transition_start_feet = dict(self._current_feet)
        self._transition_duration = max(0.0, float(transition_duration_s))
        self._transition_elapsed = 0.0
        self._params.gait_type = gait_type
        self._params.duty_factor = None
        return True, f"Transitioning to {GAIT_NAMES[gait_type]} gait over {self._transition_duration:.2f} s"

    def update_parameters(
        self,
        *,
        gait_type: int | None = None,
        duty_factor: float | None = None,
        step_height: float | None = None,
        step_frequency: float | None = None,
        body_height: float | None = None,
        transition_duration_s: float = 0.35,
    ) -> None:
        """Update runtime gait parameters (e.g., from ``terra_interfaces/msg/GaitCmd``)."""
        if gait_type is not None and gait_type in GAIT_NAMES and gait_type != self._params.gait_type:
            self.set_gait(gait_type, transition_duration_s=transition_duration_s)
        if duty_factor is not None and 0.5 <= duty_factor <= 1.0:
            self._params.duty_factor = float(duty_factor)
        if step_height is not None and step_height >= 0.0:
            self._params.step_height_override = float(step_height)
        if step_frequency is not None and step_frequency > 0.0:
            self._params.step_frequency = float(step_frequency)
        if body_height is not None and body_height > 0.0:
            self._body_height = float(body_height)

    def enforce_safety_gait(
        self,
        payload_mass_kg: float,
        roll_rad: float = 0.0,
        pitch_rad: float = 0.0,
        transition_duration_s: float = 0.4,
    ) -> tuple[bool, str]:
        """Enforce WAVE gait under heavy payload (>0.5 kg) or steep terrain (>15 deg)."""
        tilt_mag = math.hypot(roll_rad, pitch_rad)
        heavy_cargo = payload_mass_kg > self._params.auto_wave_payload_kg
        steep_slope = tilt_mag > self._params.auto_wave_slope_rad

        if (heavy_cargo or steep_slope) and self._params.gait_type in (GAIT_TRIPOD, GAIT_RIPPLE):
            reasons: list[str] = []
            if heavy_cargo:
                reasons.append(f"payload {payload_mass_kg:.2f} kg > {self._params.auto_wave_payload_kg:.2f} kg")
            if steep_slope:
                reasons.append(
                    f"tilt {math.degrees(tilt_mag):.1f} deg > {math.degrees(self._params.auto_wave_slope_rad):.1f} deg"
                )
            self.set_gait(GAIT_WAVE, transition_duration_s=transition_duration_s)
            return True, f"Auto-enforced WAVE gait ({', '.join(reasons)})"

        return False, ""

    def compute_foot_targets(
        self,
        cmd: GaitCommand,
        phase: float | None = None,
    ) -> tuple[dict[str, tuple[float, float, float]], dict[str, bool], float]:
        """Pure stateless evaluation of foot targets at a given cycle phase."""
        eval_phase = self._phase if phase is None else (phase % 1.0)
        nominal = self._kin.nominal_foot_positions(self._body_height)
        gait_type = self._params.gait_type
        beta = self.duty_factor
        offsets = GAIT_PHASE_OFFSETS[gait_type]

        is_stationary = (
            gait_type == GAIT_STANCE
            or (
                math.hypot(cmd.vx, cmd.vy) < self._params.velocity_deadband
                and abs(cmd.wz) < self._params.velocity_deadband
            )
        )
        if is_stationary:
            return nominal, {leg: True for leg in LEG_ORDER}, 1.0

        cycle_period = 1.0 / self.effective_frequency
        t_stance = beta * cycle_period

        # Rigid-body half-stride per leg in base_link frame
        # Stance foot moves opposite to body velocity: from +half_stride to -half_stride
        raw_half_strides: dict[str, tuple[float, float]] = {}
        max_half_norm = 0.0
        for leg in LEG_ORDER:
            x0, y0, _ = nominal[leg]
            # Body point velocity at foot: v_body + omega x r = (vx - wz*y0, vy + wz*x0)
            hx = 0.5 * (cmd.vx - cmd.wz * y0) * t_stance
            hy = 0.5 * (cmd.vy + cmd.wz * x0) * t_stance
            raw_half_strides[leg] = (hx, hy)
            max_half_norm = max(max_half_norm, math.hypot(hx, hy))

        # Scale-invariant uniform stride clamping so all 6 legs preserve rigid-body consistency
        max_allowed = self._params.max_stride_ratio * self._kin.l2_femur
        stride_scale = 1.0
        if max_half_norm > max_allowed and max_half_norm > 1e-12:
            stride_scale = max_allowed / max_half_norm

        h_step = self.step_height
        feet: dict[str, tuple[float, float, float]] = {}
        in_stance: dict[str, bool] = {}

        for leg in LEG_ORDER:
            x0, y0, z0 = nominal[leg]
            hx = raw_half_strides[leg][0] * stride_scale
            hy = raw_half_strides[leg][1] * stride_scale

            leg_phase = (eval_phase + offsets[leg]) % 1.0
            if leg_phase < beta or beta >= 1.0 - 1e-9:
                # Stance phase: foot sweeps linearly from +half_stride to -half_stride on ground
                u_stance = leg_phase / max(1e-9, beta)
                factor = 1.0 - 2.0 * u_stance
                feet[leg] = (x0 + factor * hx, y0 + factor * hy, z0)
                in_stance[leg] = True
            else:
                # Swing phase: smooth cycloid forward with raised-cosine vertical lift
                u_swing = (leg_phase - beta) / max(1e-9, 1.0 - beta)
                s = _cycloid_progress(u_swing)
                factor = -1.0 + 2.0 * s
                z_lift = h_step * _raised_cosine_lift(u_swing)
                feet[leg] = (x0 + factor * hx, y0 + factor * hy, z0 + z_lift)
                in_stance[leg] = False

        return feet, in_stance, stride_scale

    def step(self, dt: float, cmd: GaitCommand) -> GaitStepOutput:
        """Advance gait scheduler by ``dt`` seconds and return foot targets in ``base_link``."""
        dt = max(0.0, float(dt))
        gait_type = self._params.gait_type
        is_stationary = (
            gait_type == GAIT_STANCE
            or (
                math.hypot(cmd.vx, cmd.vy) < self._params.velocity_deadband
                and abs(cmd.wz) < self._params.velocity_deadband
            )
        )

        if not is_stationary:
            self._phase = (self._phase + dt * self.effective_frequency) % 1.0

        target_feet, in_stance, stride_scale = self.compute_foot_targets(cmd)

        if is_stationary and dt > 0.0 and self._transition_duration <= 0.0:
            # Smoothly settle feet back to nominal stance without abrupt jumps
            alpha = 1.0 - math.exp(-self._params.idle_settle_rate * dt)
            blended: dict[str, tuple[float, float, float]] = {}
            for leg in LEG_ORDER:
                cx, cy, cz = self._current_feet[leg]
                tx, ty, tz = target_feet[leg]
                blended[leg] = (
                    cx + alpha * (tx - cx),
                    cy + alpha * (ty - cy),
                    cz + alpha * (tz - cz),
                )
            output_feet = blended
        elif self._transition_duration > 0.0 and self._transition_elapsed < self._transition_duration:
            self._transition_elapsed = min(self._transition_duration, self._transition_elapsed + dt)
            ratio = self._transition_elapsed / self._transition_duration
            # Cosine ease-in-out guarantees continuous velocity across gait switches
            alpha = 0.5 * (1.0 - math.cos(math.pi * ratio))
            z_ground = -self._body_height
            blended = {}
            for leg in LEG_ORDER:
                sx, sy, sz = self._transition_start_feet[leg]
                tx, ty, tz = target_feet[leg]
                blended[leg] = (
                    sx + alpha * (tx - sx),
                    sy + alpha * (ty - sy),
                    max(z_ground, sz + alpha * (tz - sz)),
                )
            output_feet = blended
            if self._transition_elapsed >= self._transition_duration:
                self._transition_duration = 0.0
        else:
            output_feet = target_feet

        self._current_feet = output_feet
        self._in_stance = in_stance

        return GaitStepOutput(
            foot_positions=dict(output_feet),
            in_stance=dict(in_stance),
            cycle_phase=self._phase,
            active_gait=self._params.gait_type,
            duty_factor=self.duty_factor,
            stride_scale=stride_scale,
        )
