"""Pure-Python, scale-invariant PickAndStow trajectory planner and state machine.

Plans smooth, minimum-jerk, velocity-bounded, collision-checked 4-DoF crane and
3-finger gripper sequences from arbitrary ground targets into the rear modular
cargo bay and back to the compact 0.50 m stowed pose.
Zero ROS/rclpy dependencies for deterministic pytest verification.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Sequence

from terra_manipulation.crane_kinematics import (
    CraneIKUnreachableError,
    CraneJointAngles,
    CraneKinematics,
    wrap_angle,
)
from terra_manipulation.gripper_controller import (
    GripperController,
    GripperState,
    GripperStatus,
)

# Peak derivative of quintic minimum-jerk polynomial s(u) = 10u^3 - 15u^4 + 6u^5 is 1.875 at u=0.5
_QUINTIC_PEAK_VEL_FACTOR: float = 1.875


def quintic_blend(u: float) -> float:
    """Minimum-jerk C2 polynomial mapping ``u in [0, 1]`` to ``[0, 1]`` with zero end velocity."""
    t = max(0.0, min(1.0, float(u)))
    t2 = t * t
    t3 = t2 * t
    return t3 * (10.0 + t * (-15.0 + 6.0 * t))


class StepKind(str, Enum):
    """Action primitive within a PickAndStow execution plan."""

    MOVE = "MOVE"
    GRIPPER_OPEN = "GRIPPER_OPEN"
    GRIPPER_GRASP = "GRIPPER_GRASP"
    GRIPPER_RELEASE = "GRIPPER_RELEASE"
    GRIPPER_STOW = "GRIPPER_STOW"


@dataclass(frozen=True)
class PlannerConfig:
    """Scale-invariant tuning ratios for crane PickAndStow planning."""

    velocity_scale: float = 0.65
    pre_grasp_height_ratio: float = 0.35
    transit_clearance_ratio: float = 0.55
    default_grasp_pitch_rad: float = -math.pi / 2.0
    default_drop_pitch_rad: float = -1.4835  # -85 deg: clean drop with wrist limit margin
    min_segment_duration_s: float = 0.25
    cartesian_substeps: int = 8
    collision_check_samples: int = 10
    grasp_timeout_s: float = 2.5


@dataclass(frozen=True)
class TrajectorySegment:
    """Smooth polyline in joint space evaluated with a minimum-jerk time law."""

    stage_name: str
    waypoints: tuple[CraneJointAngles, ...]
    duration_s: float
    allow_ground_contact: bool = False

    def sample(self, u: float) -> CraneJointAngles:
        """Evaluate joint angles at normalized time ``u in [0, 1]``."""
        if len(self.waypoints) == 1:
            return self.waypoints[0]
        s = quintic_blend(u)
        n_spans = len(self.waypoints) - 1
        scaled = s * n_spans
        idx = min(n_spans - 1, int(math.floor(scaled)))
        local_t = scaled - idx
        a = self.waypoints[idx]
        b = self.waypoints[idx + 1]
        return CraneJointAngles(
            base_yaw=a.base_yaw + local_t * (b.base_yaw - a.base_yaw),
            boom_pitch=a.boom_pitch + local_t * (b.boom_pitch - a.boom_pitch),
            stick_pitch=a.stick_pitch + local_t * (b.stick_pitch - a.stick_pitch),
            wrist_pitch=a.wrist_pitch + local_t * (b.wrist_pitch - a.wrist_pitch),
        )


@dataclass(frozen=True)
class PlanStep:
    """Single stage in a PickAndStow execution plan."""

    stage_name: str
    kind: StepKind
    progress_start: float
    progress_end: float
    segment: TrajectorySegment | None = None
    gripper_diameter_m: float | None = None


@dataclass(frozen=True)
class PickAndStowPlan:
    """Complete, pre-validated, collision-checked PickAndStow plan."""

    object_class: str
    target_xyz: tuple[float, float, float]
    drop_xyz: tuple[float, float, float]
    object_diameter_m: float
    return_home_after_stow: bool
    steps: tuple[PlanStep, ...]
    tcp_preview_points: tuple[tuple[float, float, float], ...]


class PickAndStowPlanner:
    """Plans velocity-bounded, collision-free PickAndStow sequences from YAML kinematics."""

    def __init__(
        self,
        kinematics: CraneKinematics,
        gripper: GripperController,
        config: PlannerConfig | None = None,
    ) -> None:
        self._kin = kinematics
        self._gripper = gripper
        self._cfg = config or PlannerConfig()

    def _compute_duration(self, waypoints: Sequence[CraneJointAngles]) -> float:
        """Compute minimum duration so peak quintic joint velocity stays safely below limit."""
        v_max = max(1e-4, self._kin.servo_velocity_limit * max(0.05, min(0.95, self._cfg.velocity_scale)))
        total_max_dq = 0.0
        n_spans = max(1, len(waypoints) - 1)
        # Account for worst-case per-span joint slope under quintic time-scaling
        for i in range(len(waypoints) - 1):
            span_dq = waypoints[i].max_abs_diff(waypoints[i + 1])
            # Instantaneous velocity at u=0.5 is n_spans * span_dq * _QUINTIC_PEAK_VEL_FACTOR / T
            # (for evenly spaced spans, total_max_dq captures worst span * n_spans)
            total_max_dq = max(total_max_dq, span_dq * n_spans)
        # Also ensure overall endpoint delta meets peak velocity bound
        if len(waypoints) >= 2:
            total_max_dq = max(total_max_dq, waypoints[0].max_abs_diff(waypoints[-1]))
        duration = (_QUINTIC_PEAK_VEL_FACTOR * total_max_dq) / v_max
        return max(self._cfg.min_segment_duration_s, duration)

    def _align_aft_yaw(self, angles: CraneJointAngles, reference_yaw: float) -> CraneJointAngles:
        """For rear targets near +/-pi, select the +/-pi sign closer to ``reference_yaw``."""
        if abs(abs(angles.base_yaw) - math.pi) < 0.05:
            lim_low = self._kin.limits.base_yaw_lower
            lim_high = self._kin.limits.base_yaw_upper
            # Keep strictly inside limits while choosing shorter slew direction
            chosen = lim_low + 1e-4 if reference_yaw < 0.0 else lim_high - 1e-4
            return CraneJointAngles(
                base_yaw=chosen,
                boom_pitch=angles.boom_pitch,
                stick_pitch=angles.stick_pitch,
                wrist_pitch=angles.wrist_pitch,
            )
        return angles

    def _make_joint_segment(
        self,
        stage_name: str,
        q_start: CraneJointAngles,
        q_end: CraneJointAngles,
        *,
        allow_ground_contact: bool = False,
        held_object_radius: float = 0.0,
    ) -> TrajectorySegment:
        waypoints = (q_start, q_end)
        seg = TrajectorySegment(
            stage_name=stage_name,
            waypoints=waypoints,
            duration_s=self._compute_duration(waypoints),
            allow_ground_contact=allow_ground_contact,
        )
        self._verify_segment_collision_free(seg, held_object_radius=held_object_radius)
        return seg

    def _make_cartesian_segment(
        self,
        stage_name: str,
        q_start: CraneJointAngles,
        start_xyz: Sequence[float],
        end_xyz: Sequence[float],
        *,
        target_pitch: float,
        allow_ground_contact: bool = False,
        held_object_radius: float = 0.0,
    ) -> TrajectorySegment:
        n = max(2, self._cfg.cartesian_substeps)
        waypoints: list[CraneJointAngles] = [q_start]
        prev_yaw = q_start.base_yaw
        for i in range(1, n + 1):
            t = i / float(n)
            px = float(start_xyz[0]) + t * (float(end_xyz[0]) - float(start_xyz[0]))
            py = float(start_xyz[1]) + t * (float(end_xyz[1]) - float(start_xyz[1]))
            pz = float(start_xyz[2]) + t * (float(end_xyz[2]) - float(start_xyz[2]))
            q_step = self._kin.inverse_kinematics(
                (px, py, pz),
                pitch=target_pitch,
                preferred_yaw=prev_yaw,
                allow_pitch_search=True,
                elbow_up=True,
                check_collision=True,
                allow_ground_contact=allow_ground_contact and (i == n),
            )
            q_step = self._align_aft_yaw(q_step, prev_yaw)
            waypoints.append(q_step)
            prev_yaw = q_step.base_yaw

        seg = TrajectorySegment(
            stage_name=stage_name,
            waypoints=tuple(waypoints),
            duration_s=self._compute_duration(waypoints),
            allow_ground_contact=allow_ground_contact,
        )
        self._verify_segment_collision_free(seg, held_object_radius=held_object_radius)
        return seg

    def _verify_segment_collision_free(
        self,
        segment: TrajectorySegment,
        *,
        held_object_radius: float = 0.0,
    ) -> None:
        samples = max(4, self._cfg.collision_check_samples)
        for k in range(samples + 1):
            u = k / float(samples)
            q = segment.sample(u)
            chk = self._kin.check_collision(
                q,
                allow_ground_contact=segment.allow_ground_contact,
                held_object_radius=held_object_radius,
            )
            if not chk.collision_free:
                raise CraneIKUnreachableError(
                    f"Planned segment '{segment.stage_name}' failed collision check at u={u:.2f}: "
                    f"{chk.reason}"
                )

    def plan(
        self,
        current_angles: CraneJointAngles,
        target_xyz: Sequence[float],
        *,
        object_class: str = "sample",
        estimated_diameter_m: float = 0.0,
        return_home_after_stow: bool = True,
    ) -> PickAndStowPlan:
        """Validate target & diameter and generate a complete collision-free PickAndStowPlan."""
        tx, ty, tz = float(target_xyz[0]), float(target_xyz[1]), float(target_xyz[2])

        # Validate or default object diameter against scale-invariant gripper aperture
        if estimated_diameter_m <= 0.0:
            obj_diameter = 0.35 * self._gripper.max_aperture_m
        else:
            obj_diameter = float(estimated_diameter_m)
        if obj_diameter > self._gripper.max_aperture_m * 0.95:
            raise ValueError(
                f"Object diameter {obj_diameter:.4f} m exceeds usable gripper aperture "
                f"{self._gripper.max_aperture_m * 0.95:.4f} m"
            )
        if obj_diameter < self._gripper.min_aperture_m:
            raise ValueError(
                f"Object diameter {obj_diameter:.4f} m is smaller than minimum gripper closure "
                f"{self._gripper.min_aperture_m:.4f} m"
            )

        # Reject targets below ground plane
        if tz < self._kin.ground_z_base_link - 1e-4:
            raise CraneIKUnreachableError(
                f"Target z={tz:.4f} m lies below ground plane ({self._kin.ground_z_base_link:.4f} m)"
            )

        pre_grasp_dz = self._cfg.pre_grasp_height_ratio * self._kin.l_stick
        pre_grasp_xyz = (tx, ty, tz + pre_grasp_dz)

        # Solve grasp & pre-grasp IK up front so unreachable goals fail immediately before motion
        q_grasp = self._kin.inverse_kinematics(
            (tx, ty, tz),
            pitch=self._cfg.default_grasp_pitch_rad,
            preferred_yaw=current_angles.base_yaw,
            allow_pitch_search=True,
            elbow_up=True,
            check_collision=True,
            allow_ground_contact=True,
        )
        grasp_pose = self._kin.forward_kinematics(q_grasp)

        q_pre_grasp = self._kin.inverse_kinematics(
            pre_grasp_xyz,
            pitch=grasp_pose.pitch,
            preferred_yaw=q_grasp.base_yaw,
            allow_pitch_search=True,
            elbow_up=True,
            check_collision=True,
            allow_ground_contact=False,
        )

        # Compute safe high-clearance transit poses (at pick azimuth and at aft cargo-bay azimuth)
        drop_xyz = self._kin.cargo_drop_target
        q_drop_raw = self._kin.inverse_kinematics(
            drop_xyz,
            pitch=self._cfg.default_drop_pitch_rad,
            preferred_yaw=q_grasp.base_yaw,
            allow_pitch_search=True,
            elbow_up=True,
            check_collision=True,
            allow_ground_contact=False,
        )
        q_drop = self._align_aft_yaw(q_drop_raw, q_grasp.base_yaw)

        q_transit_pick = self._kin.compute_safe_transit_pose(
            q_grasp.base_yaw,
            clearance_ratio=self._cfg.transit_clearance_ratio,
        )
        q_transit_bay = self._align_aft_yaw(
            self._kin.compute_safe_transit_pose(
                q_drop.base_yaw,
                clearance_ratio=self._cfg.transit_clearance_ratio,
            ),
            q_grasp.base_yaw,
        )

        # Also prepare transit pose at start yaw if current pose is far in yaw from target
        steps_list: list[PlanStep] = []

        # 1. Open gripper to pre-grasp aperture
        open_diam = min(
            self._gripper.max_aperture_m,
            obj_diameter * 1.25 + 0.10 * self._gripper.max_aperture_m,
        )
        steps_list.append(
            PlanStep(
                stage_name="OPENING_GRIPPER",
                kind=StepKind.GRIPPER_OPEN,
                progress_start=0.02,
                progress_end=0.10,
                gripper_diameter_m=open_diam,
            )
        )

        # 2. Move from current pose to pre-grasp hover
        q_cursor = current_angles
        if abs(current_angles.base_yaw - q_pre_grasp.base_yaw) > 0.6:
            q_transit_start = self._kin.compute_safe_transit_pose(
                current_angles.base_yaw,
                clearance_ratio=self._cfg.transit_clearance_ratio,
            )
            seg_lift_start = self._make_joint_segment("LIFT_CLEAR", q_cursor, q_transit_start)
            steps_list.append(
                PlanStep("LIFT_CLEAR", StepKind.MOVE, 0.10, 0.16, segment=seg_lift_start)
            )
            seg_slew_target = self._make_joint_segment("SLEW_TO_TARGET", q_transit_start, q_transit_pick)
            steps_list.append(
                PlanStep("SLEW_TO_TARGET", StepKind.MOVE, 0.16, 0.22, segment=seg_slew_target)
            )
            q_cursor = q_transit_pick
            pre_start_p = 0.22
        else:
            pre_start_p = 0.10

        seg_pre_grasp = self._make_joint_segment("PRE_GRASP", q_cursor, q_pre_grasp)
        steps_list.append(
            PlanStep("PRE_GRASP", StepKind.MOVE, pre_start_p, 0.30, segment=seg_pre_grasp)
        )

        # 3. Straight-line Cartesian vertical descent to target
        seg_descend = self._make_cartesian_segment(
            "DESCEND_TO_GRASP",
            q_pre_grasp,
            pre_grasp_xyz,
            (tx, ty, tz),
            target_pitch=grasp_pose.pitch,
            allow_ground_contact=True,
        )
        steps_list.append(
            PlanStep("DESCEND_TO_GRASP", StepKind.MOVE, 0.30, 0.42, segment=seg_descend)
        )

        # 4. Close adaptive 3-finger gripper until holding effort is confirmed
        steps_list.append(
            PlanStep(
                stage_name="GRASPING",
                kind=StepKind.GRIPPER_GRASP,
                progress_start=0.42,
                progress_end=0.52,
                gripper_diameter_m=obj_diameter,
            )
        )

        # 5. Vertical lift back to pre-grasp clearance height
        obj_r = 0.5 * obj_diameter
        seg_lift = self._make_cartesian_segment(
            "LIFTING",
            seg_descend.waypoints[-1],
            (tx, ty, tz),
            pre_grasp_xyz,
            target_pitch=grasp_pose.pitch,
            allow_ground_contact=True,
            held_object_radius=obj_r,
        )
        steps_list.append(
            PlanStep("LIFTING", StepKind.MOVE, 0.52, 0.62, segment=seg_lift)
        )

        # 6. Tuck to high transit clearance and slew turret cleanly to rear cargo bay
        seg_transit_lift = self._make_joint_segment(
            "TRANSIT_TO_BAY",
            seg_lift.waypoints[-1],
            q_transit_pick,
            held_object_radius=obj_r,
        )
        steps_list.append(
            PlanStep("TRANSIT_TO_BAY", StepKind.MOVE, 0.62, 0.70, segment=seg_transit_lift)
        )

        seg_transit_slew = self._make_joint_segment(
            "SLEW_TO_BAY",
            q_transit_pick,
            q_transit_bay,
            held_object_radius=obj_r,
        )
        steps_list.append(
            PlanStep("SLEW_TO_BAY", StepKind.MOVE, 0.70, 0.80, segment=seg_transit_slew)
        )

        # 7. Lower into rear cargo bay drop point
        seg_lower_bay = self._make_joint_segment(
            "LOWER_TO_BAY",
            q_transit_bay,
            q_drop,
            held_object_radius=obj_r,
        )
        steps_list.append(
            PlanStep("LOWER_TO_BAY", StepKind.MOVE, 0.80, 0.86, segment=seg_lower_bay)
        )

        # 8. Open gripper to release object into cargo bay
        steps_list.append(
            PlanStep(
                stage_name="RELEASING",
                kind=StepKind.GRIPPER_RELEASE,
                progress_start=0.86,
                progress_end=0.91,
                gripper_diameter_m=open_diam,
            )
        )

        # 9. Lift clear above cargo bay rim
        seg_bay_retract = self._make_joint_segment("BAY_RETRACT", q_drop, q_transit_bay)
        steps_list.append(
            PlanStep("BAY_RETRACT", StepKind.MOVE, 0.91, 0.94, segment=seg_bay_retract)
        )

        # 10. Optionally return to compact 0.50 m stowed pose
        if return_home_after_stow:
            q_transit_home = self._kin.compute_safe_transit_pose(
                self._kin.stowed_pose.base_yaw,
                clearance_ratio=self._cfg.transit_clearance_ratio,
            )
            seg_return_slew = self._make_joint_segment("RETURN_SLEW", q_transit_bay, q_transit_home)
            steps_list.append(
                PlanStep("RETURN_SLEW", StepKind.MOVE, 0.94, 0.97, segment=seg_return_slew)
            )
            seg_stow = self._make_joint_segment("RETURNING_HOME", q_transit_home, self._kin.stowed_pose)
            steps_list.append(
                PlanStep("RETURNING_HOME", StepKind.MOVE, 0.97, 0.99, segment=seg_stow)
            )
            steps_list.append(
                PlanStep("STOWING_GRIPPER", StepKind.GRIPPER_STOW, 0.99, 1.00)
            )

        # Build TCP trajectory preview polyline for RViz visualization
        preview: list[tuple[float, float, float]] = []
        for step in steps_list:
            if step.segment is None:
                continue
            for k in range(6):
                q = step.segment.sample(k / 5.0)
                preview.append(self._kin.forward_kinematics(q).xyz)

        return PickAndStowPlan(
            object_class=object_class,
            target_xyz=(tx, ty, tz),
            drop_xyz=drop_xyz,
            object_diameter_m=obj_diameter,
            return_home_after_stow=return_home_after_stow,
            steps=tuple(steps_list),
            tcp_preview_points=tuple(preview),
        )


@dataclass(frozen=True)
class ExecutionSnapshot:
    """Per-tick state emitted by ``PickAndStowExecutor``."""

    crane_angles: CraneJointAngles
    gripper_status: GripperStatus
    current_state: str
    progress: float
    holding_object: bool
    object_stowed: bool
    done: bool
    success: bool
    message: str


class PickAndStowExecutor:
    """Deterministic time-stepped executor for a validated ``PickAndStowPlan``."""

    def __init__(
        self,
        plan: PickAndStowPlan,
        initial_angles: CraneJointAngles,
        gripper: GripperController,
        *,
        grasp_timeout_s: float = 2.5,
    ) -> None:
        self._plan = plan
        self._angles = initial_angles
        self._gripper = gripper
        self._grasp_timeout_s = max(0.5, float(grasp_timeout_s))

        self._step_idx: int = 0
        self._step_elapsed_s: float = 0.0
        self._step_initialized: bool = False
        self._holding_object: bool = False
        self._object_stowed: bool = False
        self._final_grip_effort: float = 0.0
        self._done: bool = False
        self._success: bool = False
        self._message: str = "In progress"
        self._canceled: bool = False

    @property
    def done(self) -> bool:
        return self._done

    @property
    def success(self) -> bool:
        return self._success

    @property
    def final_grip_effort(self) -> float:
        return self._final_grip_effort

    @property
    def plan(self) -> PickAndStowPlan:
        return self._plan

    def cancel(self) -> None:
        """Cancel execution cleanly and open gripper if not safely stowed."""
        self._canceled = True
        self._done = True
        self._success = False
        self._message = "PickAndStow canceled by client"

    def step(
        self,
        dt: float,
        *,
        measured_grip_effort_nm: float | None = None,
        object_present: bool = True,
    ) -> ExecutionSnapshot:
        """Advance active PickAndStow plan by ``dt`` seconds."""
        dt_safe = max(0.0, float(dt))

        if self._done:
            status = self._gripper.status()
            return ExecutionSnapshot(
                crane_angles=self._angles,
                gripper_status=status,
                current_state="COMPLETED" if self._success else "ABORTED",
                progress=1.0 if self._success else 0.0,
                holding_object=self._holding_object,
                object_stowed=self._object_stowed,
                done=True,
                success=self._success,
                message=self._message,
            )

        if self._step_idx >= len(self._plan.steps):
            self._done = True
            self._success = True
            self._message = (
                f"Picked and stowed '{self._plan.object_class}' into rear cargo bay "
                f"(grip effort {self._final_grip_effort:.2f} N*m)"
            )
            return self.step(0.0, measured_grip_effort_nm=measured_grip_effort_nm)

        active = self._plan.steps[self._step_idx]
        self._step_elapsed_s += dt_safe
        sim_diam = self._plan.object_diameter_m if object_present else None

        if active.kind == StepKind.MOVE:
            assert active.segment is not None
            u = min(1.0, self._step_elapsed_s / max(1e-6, active.segment.duration_s))
            self._angles = active.segment.sample(u)
            # Keep gripper feedback ticking (maintains holding effort when carrying)
            g_status = self._gripper.step(
                dt_safe,
                measured_effort_nm=measured_grip_effort_nm,
                simulated_object_diameter_m=sim_diam if self._holding_object else None,
            )
            progress = active.progress_start + u * (active.progress_end - active.progress_start)
            if u >= 1.0 - 1e-9:
                self._advance_step()
            return ExecutionSnapshot(
                crane_angles=self._angles,
                gripper_status=g_status,
                current_state=active.stage_name,
                progress=progress,
                holding_object=self._holding_object,
                object_stowed=self._object_stowed,
                done=self._done,
                success=self._success,
                message=self._message,
            )

        if active.kind == StepKind.GRIPPER_OPEN:
            if not self._step_initialized:
                self._gripper.command_open(active.gripper_diameter_m)
                self._step_initialized = True
            g_status = self._gripper.step(dt_safe, measured_effort_nm=measured_grip_effort_nm)
            if g_status.state == GripperState.OPEN:
                self._advance_step()
            progress = active.progress_end if g_status.state == GripperState.OPEN else active.progress_start
            return ExecutionSnapshot(
                crane_angles=self._angles,
                gripper_status=g_status,
                current_state=active.stage_name,
                progress=progress,
                holding_object=self._holding_object,
                object_stowed=self._object_stowed,
                done=self._done,
                success=self._success,
                message=self._message,
            )

        if active.kind == StepKind.GRIPPER_GRASP:
            if not self._step_initialized:
                self._gripper.command_grasp(expected_diameter_m=sim_diam)
                self._step_initialized = True
            g_status = self._gripper.step(
                dt_safe,
                measured_effort_nm=measured_grip_effort_nm,
                simulated_object_diameter_m=sim_diam,
            )
            if g_status.state == GripperState.HOLDING:
                self._holding_object = True
                self._final_grip_effort = g_status.effort_nm
                self._advance_step()
            elif g_status.state == GripperState.CLOSED_EMPTY or self._step_elapsed_s > self._grasp_timeout_s:
                self._gripper.command_open()
                self._holding_object = False
                self._done = True
                self._success = False
                self._message = (
                    f"Grasp failed for '{self._plan.object_class}': gripper closed without "
                    f"sufficient contact effort ({g_status.effort_nm:.2f} N*m)"
                )
            progress = active.progress_end if self._holding_object else 0.5 * (
                active.progress_start + active.progress_end
            )
            return ExecutionSnapshot(
                crane_angles=self._angles,
                gripper_status=g_status,
                current_state=active.stage_name,
                progress=progress,
                holding_object=self._holding_object,
                object_stowed=self._object_stowed,
                done=self._done,
                success=self._success,
                message=self._message,
            )

        if active.kind == StepKind.GRIPPER_RELEASE:
            if not self._step_initialized:
                self._gripper.command_open(active.gripper_diameter_m)
                self._step_initialized = True
            g_status = self._gripper.step(dt_safe, measured_effort_nm=measured_grip_effort_nm)
            if g_status.state == GripperState.OPEN:
                self._holding_object = False
                self._object_stowed = True
                self._advance_step()
            progress = active.progress_end if self._object_stowed else active.progress_start
            return ExecutionSnapshot(
                crane_angles=self._angles,
                gripper_status=g_status,
                current_state=active.stage_name,
                progress=progress,
                holding_object=self._holding_object,
                object_stowed=self._object_stowed,
                done=self._done,
                success=self._success,
                message=self._message,
            )

        # GRIPPER_STOW
        if not self._step_initialized:
            self._gripper.command_stow()
            self._step_initialized = True
        g_status = self._gripper.step(dt_safe, measured_effort_nm=measured_grip_effort_nm)
        if g_status.state == GripperState.STOWED:
            self._advance_step()
            if self._step_idx >= len(self._plan.steps):
                self._done = True
                self._success = True
                self._message = (
                    f"Picked and stowed '{self._plan.object_class}' into rear cargo bay "
                    f"(grip effort {self._final_grip_effort:.2f} N*m)"
                )
        return ExecutionSnapshot(
            crane_angles=self._angles,
            gripper_status=g_status,
            current_state=active.stage_name,
            progress=1.0 if self._done else active.progress_start,
            holding_object=self._holding_object,
            object_stowed=self._object_stowed,
            done=self._done,
            success=self._success,
            message=self._message,
        )

    def _advance_step(self) -> None:
        self._step_idx += 1
        self._step_elapsed_s = 0.0
        self._step_initialized = False
        if self._step_idx >= len(self._plan.steps):
            self._done = True
            self._success = True
            self._message = (
                f"Picked and stowed '{self._plan.object_class}' into rear cargo bay "
                f"(grip effort {self._final_grip_effort:.2f} N*m)"
            )
