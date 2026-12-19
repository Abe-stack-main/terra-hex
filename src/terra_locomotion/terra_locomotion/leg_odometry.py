"""Pure-Python kinematic leg odometry estimator from stance-foot motion.

Uses closed-form 2D Kabsch/Procrustes rigid-body registration across all legs
remaining in ground contact across consecutive ticks to estimate body twist
``(vx, vy, wz)`` and integrate planar pose ``(x, y, yaw)`` in the ``odom`` frame.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Mapping, Sequence

from terra_locomotion.kinematics import LEG_ORDER, wrap_angle


@dataclass(frozen=True)
class OdometryState:
    """Estimated planar pose in ``odom`` and twist in ``base_footprint``."""

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    stance_leg_count: int = 6


class LegOdometry:
    """Estimates planar hexapod odometry from stance-leg foot positions in ``base_link``."""

    def __init__(self) -> None:
        self._x: float = 0.0
        self._y: float = 0.0
        self._yaw: float = 0.0
        self._vx: float = 0.0
        self._vy: float = 0.0
        self._wz: float = 0.0
        self._prev_feet: dict[str, tuple[float, float]] | None = None
        self._prev_stance: dict[str, bool] | None = None

    @property
    def state(self) -> OdometryState:
        stance_count = (
            sum(1 for v in self._prev_stance.values() if v)
            if self._prev_stance is not None
            else len(LEG_ORDER)
        )
        return OdometryState(
            x=self._x,
            y=self._y,
            yaw=self._yaw,
            vx=self._vx,
            vy=self._vy,
            wz=self._wz,
            stance_leg_count=stance_count,
        )

    def reset(self, x: float = 0.0, y: float = 0.0, yaw: float = 0.0) -> None:
        self._x = float(x)
        self._y = float(y)
        self._yaw = wrap_angle(float(yaw))
        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0
        self._prev_feet = None
        self._prev_stance = None

    def update(
        self,
        foot_positions: Mapping[str, Sequence[float]],
        in_stance: Mapping[str, bool],
        dt: float,
    ) -> OdometryState:
        """Update odometry from current foot ``(x, y, z)`` positions in ``base_link``."""
        curr_feet = {leg: (float(foot_positions[leg][0]), float(foot_positions[leg][1])) for leg in LEG_ORDER}
        curr_stance = {leg: bool(in_stance[leg]) for leg in LEG_ORDER}

        if self._prev_feet is None or self._prev_stance is None or dt <= 1e-9:
            self._prev_feet = curr_feet
            self._prev_stance = curr_stance
            return self.state

        # Use legs that remained grounded across both ticks to avoid swing-leg contamination
        common_legs = [
            leg for leg in LEG_ORDER if self._prev_stance[leg] and curr_stance[leg]
        ]

        dx_body = 0.0
        dy_body = 0.0
        d_yaw = 0.0

        if len(common_legs) >= 2:
            n = float(len(common_legs))
            ax_bar = sum(curr_feet[leg][0] for leg in common_legs) / n
            ay_bar = sum(curr_feet[leg][1] for leg in common_legs) / n
            bx_bar = sum(self._prev_feet[leg][0] for leg in common_legs) / n
            by_bar = sum(self._prev_feet[leg][1] for leg in common_legs) / n

            # Solve R(d_yaw) aligning curr_feet -> prev_feet (fixed ground points)
            cross_sum = 0.0
            dot_sum = 0.0
            for leg in common_legs:
                ax = curr_feet[leg][0] - ax_bar
                ay = curr_feet[leg][1] - ay_bar
                bx = self._prev_feet[leg][0] - bx_bar
                by = self._prev_feet[leg][1] - by_bar
                cross_sum += ax * by - ay * bx
                dot_sum += ax * bx + ay * by

            if math.hypot(cross_sum, dot_sum) > 1e-12:
                d_yaw = math.atan2(cross_sum, dot_sum)

            cy, sy = math.cos(d_yaw), math.sin(d_yaw)
            dx_body = bx_bar - (cy * ax_bar - sy * ay_bar)
            dy_body = by_bar - (sy * ax_bar + cy * ay_bar)
        elif len(common_legs) == 1:
            leg = common_legs[0]
            dx_body = self._prev_feet[leg][0] - curr_feet[leg][0]
            dy_body = self._prev_feet[leg][1] - curr_feet[leg][1]
        else:
            # Instantaneous 50%-duty Tripod swap tick: coast 1 tick with prior body twist
            dx_body = self._vx * dt
            dy_body = self._vy * dt
            d_yaw = self._wz * dt

        # Midpoint SE(2) integration into odom frame
        yaw_mid = self._yaw + 0.5 * d_yaw
        c_mid, s_mid = math.cos(yaw_mid), math.sin(yaw_mid)
        self._x += dx_body * c_mid - dy_body * s_mid
        self._y += dx_body * s_mid + dy_body * c_mid
        self._yaw = wrap_angle(self._yaw + d_yaw)

        self._vx = dx_body / dt
        self._vy = dy_body / dt
        self._wz = d_yaw / dt

        self._prev_feet = curr_feet
        self._prev_stance = curr_stance
        return self.state
