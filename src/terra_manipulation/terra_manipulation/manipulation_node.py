"""ROS 2 manipulation controller & PickAndStow action server for TERRA-HEX.

Bridges pure-Python 4-DoF crane kinematics, 3-finger adaptive gripper control,
and PickAndStow planning to the mandatory ROS 2 interfaces in AGENTS.md:
  - Action Server: /manipulation/pick_and_stow (terra_interfaces/action/PickAndStow)
  - Publishers:    /terra/crane_joint_commands (std_msgs/msg/Float64MultiArray)
                   /payload/state              (terra_interfaces/msg/PayloadState)
                   /joint_states               (sensor_msgs/msg/JointState, configurable)
                   /manipulation/markers       (visualization_msgs/msg/MarkerArray)
"""

from __future__ import annotations

import math
from pathlib import Path
import threading
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PoseStamped
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA, Float64MultiArray
import tf2_geometry_msgs  # noqa: F401 - registers PoseStamped transform support
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from terra_interfaces.action import PickAndStow
from terra_interfaces.msg import PayloadState
from terra_manipulation.crane_kinematics import (
    CRANE_JOINT_NAMES,
    CraneIKUnreachableError,
    CraneJointAngles,
    CraneKinematics,
)
from terra_manipulation.gripper_controller import (
    GRIPPER_JOINT_NAMES,
    GripperController,
)
from terra_manipulation.pick_and_stow_planner import (
    ExecutionSnapshot,
    PickAndStowExecutor,
    PickAndStowPlanner,
    PlannerConfig,
)


class TerraManipulationNode(Node):
    """50 Hz ROS 2 crane manipulation node and PickAndStow action server."""

    def __init__(self) -> None:
        super().__init__("terra_manipulation_node")

        default_cfg = str(
            Path(get_package_share_directory("terra_description"))
            / "config"
            / "dimensions_05m.yaml"
        )
        self.declare_parameter("config_file", default_cfg)
        self.declare_parameter("control_rate_hz", 50.0)
        self.declare_parameter("velocity_scale", 0.65)
        self.declare_parameter("gripper_velocity_scale", 0.70)
        self.declare_parameter("pre_grasp_height_ratio", 0.35)
        self.declare_parameter("transit_clearance_ratio", 0.55)
        self.declare_parameter("default_grasp_pitch_rad", -1.5708)
        self.declare_parameter("default_drop_pitch_rad", -1.4835)
        self.declare_parameter("grasp_effort_ratio", 0.45)
        self.declare_parameter("min_contact_effort_ratio", 0.15)
        self.declare_parameter("default_item_mass_kg", 0.18)
        self.declare_parameter("publish_joint_states", True)
        self.declare_parameter("publish_leg_joint_states", True)
        self.declare_parameter("publish_markers", True)
        self.declare_parameter("simulate_contact", True)

        cfg_path = Path(self.get_parameter("config_file").value)
        self._kin = CraneKinematics.from_yaml(cfg_path)
        self._gripper = GripperController.from_yaml(
            cfg_path,
            velocity_scale=float(self.get_parameter("gripper_velocity_scale").value),
            target_effort_ratio=float(self.get_parameter("grasp_effort_ratio").value),
            min_contact_effort_ratio=float(self.get_parameter("min_contact_effort_ratio").value),
        )
        planner_cfg = PlannerConfig(
            velocity_scale=float(self.get_parameter("velocity_scale").value),
            pre_grasp_height_ratio=float(self.get_parameter("pre_grasp_height_ratio").value),
            transit_clearance_ratio=float(self.get_parameter("transit_clearance_ratio").value),
            default_grasp_pitch_rad=float(self.get_parameter("default_grasp_pitch_rad").value),
            default_drop_pitch_rad=float(self.get_parameter("default_drop_pitch_rad").value),
        )
        self._planner = PickAndStowPlanner(self._kin, self._gripper, planner_cfg)

        self._control_rate_hz = max(10.0, float(self.get_parameter("control_rate_hz").value))
        self._default_item_mass_kg = max(0.01, float(self.get_parameter("default_item_mass_kg").value))
        self._enable_joint_states = bool(self.get_parameter("publish_joint_states").value)
        self._enable_leg_joint_states = bool(self.get_parameter("publish_leg_joint_states").value)
        self._enable_markers = bool(self.get_parameter("publish_markers").value)
        self._simulate_contact = bool(self.get_parameter("simulate_contact").value)

        # Shared state protected by lock between action server thread and 50 Hz control timer
        self._lock = threading.Lock()
        self._current_angles: CraneJointAngles = self._kin.stowed_pose
        self._manual_target_angles: CraneJointAngles = self._kin.stowed_pose
        self._velocity_scale: float = max(0.1, min(1.0, float(self.get_parameter("velocity_scale").value)))
        self._default_grasp_pitch_rad: float = float(self.get_parameter("default_grasp_pitch_rad").value)
        self._default_drop_pitch_rad: float = float(self.get_parameter("default_drop_pitch_rad").value)
        self._executor: PickAndStowExecutor | None = None
        self._last_snapshot: ExecutionSnapshot | None = None
        self._active_goal_busy: bool = False
        self._stowed_classes: list[str] = []
        self._stowed_mass_kg: float = 0.0
        self._measured_grip_effort_nm: float | None = None
        self._last_tick_ns = self.get_clock().now().nanoseconds

        self._cb_group = ReentrantCallbackGroup()

        # TF2 for transforming incoming PoseStamped goals into base_link
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # Publishers
        self._crane_cmd_pub = self.create_publisher(
            Float64MultiArray, "/terra/crane_joint_commands", 10
        )
        self._tcp_pose_pub = self.create_publisher(
            Float64MultiArray, "/manipulation/tcp_pose", 10
        )
        self._payload_pub = self.create_publisher(PayloadState, "/payload/state", 10)
        self._joint_state_pub = (
            self.create_publisher(JointState, "/joint_states", 10)
            if self._enable_joint_states
            else None
        )
        self._marker_pub = (
            self.create_publisher(MarkerArray, "/manipulation/markers", 10)
            if self._enable_markers
            else None
        )

        # Subscribers: manual Cartesian/preset crane teleop
        self.create_subscription(
            Float64MultiArray,
            "/manipulation/teleop_cmd",
            self._on_teleop_cmd,
            10,
            callback_group=self._cb_group,
        )

        # Action Server: mandatory interface contract from AGENTS.md
        self._action_server = ActionServer(
            self,
            PickAndStow,
            "/manipulation/pick_and_stow",
            execute_callback=self._execute_pick_and_stow,
            goal_callback=self._on_goal_request,
            cancel_callback=self._on_cancel_request,
            callback_group=self._cb_group,
        )

        self._timer = self.create_timer(
            1.0 / self._control_rate_hz,
            self._control_loop,
            callback_group=self._cb_group,
        )
        self._payload_timer = self.create_timer(
            0.5,
            self._publish_payload_state,
            callback_group=self._cb_group,
        )
        self._tcp_timer = self.create_timer(
            0.1,
            self._publish_tcp_pose,
            callback_group=self._cb_group,
        )

        self.get_logger().info(
            f"TERRA-HEX manipulation node started ({self._control_rate_hz:.0f} Hz, "
            f"action=/manipulation/pick_and_stow, config={cfg_path.name})"
        )

    def _ready_hover_angles(self) -> CraneJointAngles:
        """Scale-invariant forward ready hover pose over ground ahead of nose."""
        reach = self._kin.l_boom + self._kin.l_stick
        target = (
            self._kin.mount_x + 0.72 * reach,
            self._kin.mount_y,
            -0.55 * self._kin.base_link_z,
        )
        return self._kin.inverse_kinematics(
            target,
            pitch=self._default_grasp_pitch_rad,
            allow_pitch_search=True,
            check_collision=True,
            allow_ground_contact=True,
        )

    def _on_teleop_cmd(self, msg: Float64MultiArray) -> None:
        """Handle manual Cartesian TCP jog or preset command when no action is running.

        Payload formats:
          - Mode 0 (Cartesian): [0.0, x, y, z, pitch_rad, gripper_pos]
          - Mode 1 (Preset):    [1.0, preset_id, gripper_pos]
              preset_id: 0=STOW, 1=READY, 2=CARGO_DROP
        """
        data = list(msg.data)
        if not data or any(not math.isfinite(float(v)) for v in data):
            return

        mode = int(round(float(data[0])))
        with self._lock:
            if self._executor is not None and not self._executor.done:
                return

        try:
            if mode == 0 and len(data) >= 6:
                target_xyz = (float(data[1]), float(data[2]), float(data[3]))
                pitch_rad = float(data[4])
                grip_pos = float(data[5])
                angles = self._kin.inverse_kinematics(
                    target_xyz,
                    pitch=pitch_rad,
                    allow_pitch_search=True,
                    check_collision=True,
                    allow_ground_contact=True,
                )
                with self._lock:
                    self._manual_target_angles = angles
                    self._gripper.command_position(grip_pos)
            elif mode == 1 and len(data) >= 3:
                preset = int(round(float(data[1])))
                grip_pos = float(data[2])
                if preset == 0:
                    angles = self._kin.stowed_pose
                elif preset == 1:
                    angles = self._ready_hover_angles()
                elif preset == 2:
                    angles = self._kin.inverse_kinematics(
                        self._kin.cargo_drop_target,
                        pitch=self._default_drop_pitch_rad,
                        allow_pitch_search=True,
                        check_collision=True,
                    )
                else:
                    return
                with self._lock:
                    self._manual_target_angles = angles
                    self._gripper.command_position(grip_pos)
        except CraneIKUnreachableError as exc:
            self.get_logger().warn(f"Manual teleop target unreachable: {exc}")

    def _slew_towards(self, current: CraneJointAngles, target: CraneJointAngles, dt: float) -> CraneJointAngles:
        max_step = self._kin.servo_velocity_limit * self._velocity_scale * max(1e-4, dt)
        vals: list[float] = []
        for c, t in zip(current.as_tuple(), target.as_tuple()):
            diff = t - c
            if abs(diff) <= max_step:
                vals.append(t)
            else:
                vals.append(c + math.copysign(max_step, diff))
        return CraneJointAngles(vals[0], vals[1], vals[2], vals[3])

    def _publish_tcp_pose(self) -> None:
        with self._lock:
            fk = self._kin.forward_kinematics(self._current_angles)
            grip_pos = float(self._gripper.position)
            busy = 1.0 if (self._executor is not None and not self._executor.done) else 0.0
        msg = Float64MultiArray()
        msg.data = [fk.x, fk.y, fk.z, fk.pitch, grip_pos, busy]
        self._tcp_pose_pub.publish(msg)

    def _transform_target_to_base_link(self, pose_stamped: PoseStamped) -> tuple[float, float, float]:
        frame = (pose_stamped.header.frame_id or "base_link").strip().lstrip("/")
        p = pose_stamped.pose.position
        if frame in ("", "base_link"):
            return (float(p.x), float(p.y), float(p.z))
        if frame == "base_footprint":
            return (float(p.x), float(p.y), float(p.z) - self._kin.base_link_z)

        try:
            transformed = self._tf_buffer.transform(
                pose_stamped,
                "base_link",
                timeout=Duration(seconds=0.25),
            )
            tp = transformed.pose.position
            return (float(tp.x), float(tp.y), float(tp.z))
        except TransformException as exc:
            raise CraneIKUnreachableError(
                f"Unable to transform target_pose from frame '{frame}' to 'base_link': {exc}"
            ) from exc

    def _on_goal_request(self, goal_request: PickAndStow.Goal) -> GoalResponse:
        with self._lock:
            if self._active_goal_busy:
                self.get_logger().warn("Rejecting PickAndStow goal: another pick is already active.")
                return GoalResponse.REJECT
            self._active_goal_busy = True
        self.get_logger().info(
            f"Accepted PickAndStow goal for '{goal_request.object_class}' "
            f"(frame='{goal_request.target_pose.header.frame_id or 'base_link'}')"
        )
        return GoalResponse.ACCEPT

    def _on_cancel_request(self, _goal_handle) -> CancelResponse:
        self.get_logger().info("Cancel requested for active PickAndStow goal.")
        return CancelResponse.ACCEPT

    def _execute_pick_and_stow(self, goal_handle) -> PickAndStow.Result:
        goal: PickAndStow.Goal = goal_handle.request
        result = PickAndStow.Result()

        try:
            target_xyz = self._transform_target_to_base_link(goal.target_pose)
            with self._lock:
                start_angles = self._current_angles
                plan = self._planner.plan(
                    start_angles,
                    target_xyz,
                    object_class=goal.object_class or "sample",
                    estimated_diameter_m=float(goal.estimated_diameter_m),
                    return_home_after_stow=bool(goal.return_home_after_stow),
                )
                self._executor = PickAndStowExecutor(plan, start_angles, self._gripper)
                self._last_snapshot = None
        except (CraneIKUnreachableError, ValueError) as exc:
            self.get_logger().error(f"PickAndStow planning failed: {exc}")
            with self._lock:
                self._active_goal_busy = False
                stowed_count = len(self._stowed_classes)
            goal_handle.abort()
            result.success = False
            result.message = str(exc)
            result.final_grip_effort = 0.0
            result.stowed_item_count = min(255, stowed_count)
            return result

        feedback_msg = PickAndStow.Feedback()
        last_reported_state = ""

        try:
            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    with self._lock:
                        if self._executor is not None:
                            self._executor.cancel()
                        self._executor = None
                        self._active_goal_busy = False
                        stowed_count = len(self._stowed_classes)
                    goal_handle.canceled()
                    result.success = False
                    result.message = "PickAndStow canceled by client"
                    result.final_grip_effort = 0.0
                    result.stowed_item_count = min(255, stowed_count)
                    return result

                with self._lock:
                    snap = self._last_snapshot
                    exec_ref = self._executor

                if snap is not None:
                    feedback_msg.current_state = snap.current_state
                    feedback_msg.progress = float(snap.progress)
                    feedback_msg.grip_effort = float(snap.gripper_status.effort_nm)
                    goal_handle.publish_feedback(feedback_msg)
                    if snap.current_state != last_reported_state:
                        self.get_logger().info(
                            f"PickAndStow [{snap.current_state}] progress={snap.progress * 100.0:.0f}% "
                            f"effort={snap.gripper_status.effort_nm:.2f} N*m"
                        )
                        last_reported_state = snap.current_state

                    if snap.done:
                        final_effort = exec_ref.final_grip_effort if exec_ref is not None else 0.0
                        with self._lock:
                            if snap.success:
                                obj_name = goal.object_class or "sample"
                                self._stowed_classes.append(obj_name)
                                self._stowed_mass_kg = min(
                                    self._kin.cargo_max_payload_mass,
                                    self._stowed_mass_kg + self._default_item_mass_kg,
                                )
                            stowed_count = len(self._stowed_classes)
                            self._executor = None
                            self._active_goal_busy = False

                        self._publish_payload_state()
                        if snap.success:
                            goal_handle.succeed()
                        else:
                            goal_handle.abort()

                        result.success = bool(snap.success)
                        result.message = snap.message
                        result.final_grip_effort = float(final_effort)
                        result.stowed_item_count = min(255, stowed_count)
                        return result

                time.sleep(0.05)
        finally:
            with self._lock:
                self._active_goal_busy = False

        goal_handle.abort()
        result.success = False
        result.message = "ROS context shut down during PickAndStow execution"
        return result

    def _control_loop(self) -> None:
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        dt = max(1e-4, min(0.1, (now_ns - self._last_tick_ns) * 1e-9))
        self._last_tick_ns = now_ns

        with self._lock:
            if self._executor is not None and not self._executor.done:
                snap = self._executor.step(
                    dt,
                    measured_grip_effort_nm=(
                        None if self._simulate_contact else self._measured_grip_effort_nm
                    ),
                    object_present=True,
                )
                self._current_angles = snap.crane_angles
                self._manual_target_angles = snap.crane_angles
                self._last_snapshot = snap
            else:
                self._current_angles = self._slew_towards(
                    self._current_angles, self._manual_target_angles, dt
                )
                self._gripper.step(dt)

            angles = self._current_angles
            grip_joints = self._gripper.all_joint_positions()
            grip_master = self._gripper.position
            snap_copy = self._last_snapshot
            plan_copy = self._executor.plan if self._executor is not None else None
            stowed_count = len(self._stowed_classes)

        stamp = now.to_msg()
        self._publish_crane_commands(angles, grip_master)
        if self._joint_state_pub is not None:
            self._publish_joint_state(stamp, angles, grip_joints)
        if self._marker_pub is not None:
            self._publish_markers(stamp, angles, plan_copy, snap_copy, stowed_count)

    def _publish_crane_commands(self, angles: CraneJointAngles, grip_master: float) -> None:
        msg = Float64MultiArray()
        msg.data = [
            angles.base_yaw,
            angles.boom_pitch,
            angles.stick_pitch,
            angles.wrist_pitch,
            grip_master,
        ]
        self._crane_cmd_pub.publish(msg)

    def _publish_joint_state(
        self,
        stamp,
        angles: CraneJointAngles,
        grip_joints: dict[str, float],
    ) -> None:
        js = JointState()
        js.header.stamp = stamp
        names: list[str] = []
        positions: list[float] = []

        if self._enable_leg_joint_states:
            for name, pos in self._kin.nominal_leg_joints.items():
                names.append(name)
                positions.append(pos)

        crane_map = angles.as_dict()
        for name in CRANE_JOINT_NAMES:
            names.append(name)
            positions.append(crane_map[name])
        for name in GRIPPER_JOINT_NAMES:
            names.append(name)
            positions.append(grip_joints[name])

        js.name = names
        js.position = positions
        self._joint_state_pub.publish(js)

    def _publish_payload_state(self) -> None:
        with self._lock:
            classes = list(self._stowed_classes)
            mass_kg = float(self._stowed_mass_kg)

        msg = PayloadState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "cargo_bay_link"
        msg.cargo_present = len(classes) > 0
        msg.item_count = len(classes)
        msg.estimated_mass_kg = mass_kg
        msg.max_capacity_kg = float(self._kin.cargo_max_payload_mass)
        msg.stowed_classes = classes
        self._payload_pub.publish(msg)

    def _publish_markers(
        self,
        stamp,
        angles: CraneJointAngles,
        plan,
        snap: ExecutionSnapshot | None,
        stowed_count: int,
    ) -> None:
        arr = MarkerArray()

        # 1. Planned TCP trajectory polyline
        traj = Marker()
        traj.header.stamp = stamp
        traj.header.frame_id = "base_link"
        traj.ns = "crane_trajectory"
        traj.id = 0
        traj.type = Marker.LINE_STRIP
        if plan is not None and len(plan.tcp_preview_points) >= 2:
            traj.action = Marker.ADD
            traj.scale.x = max(0.004, 0.25 * self._kin.link_thickness)
            traj.color = ColorRGBA(r=0.15, g=0.80, b=1.0, a=0.85)
            for px, py, pz in plan.tcp_preview_points:
                traj.points.append(Point(x=px, y=py, z=pz))
        else:
            traj.action = Marker.DELETE
        arr.markers.append(traj)

        # 2. Active target object sphere (on ground -> follows TCP -> lands in bay)
        obj = Marker()
        obj.header.stamp = stamp
        obj.header.frame_id = "base_link"
        obj.ns = "active_object"
        obj.id = 1
        obj.type = Marker.SPHERE
        if plan is not None and snap is not None and not snap.object_stowed:
            obj.action = Marker.ADD
            d = plan.object_diameter_m
            obj.scale.x = d
            obj.scale.y = d
            obj.scale.z = d
            if snap.holding_object:
                tcp = self._kin.forward_kinematics(angles).xyz
                obj.pose.position.x, obj.pose.position.y, obj.pose.position.z = tcp
                obj.color = ColorRGBA(r=1.0, g=0.65, b=0.10, a=0.95)
            else:
                obj.pose.position.x, obj.pose.position.y, obj.pose.position.z = plan.target_xyz
                obj.color = ColorRGBA(r=0.20, g=0.95, b=0.35, a=0.95)
            obj.pose.orientation.w = 1.0
        else:
            obj.action = Marker.DELETE
        arr.markers.append(obj)

        # 3. Visual indicators for stowed cargo items resting in the rear bay
        for idx in range(min(stowed_count, 6)):
            item = Marker()
            item.header.stamp = stamp
            item.header.frame_id = "base_link"
            item.ns = "stowed_cargo"
            item.id = 10 + idx
            item.type = Marker.SPHERE
            item.action = Marker.ADD
            r_vis = 0.14 * min(self._kin.cargo_length, self._kin.cargo_width)
            col = idx % 3 - 1
            row = idx // 3
            item.pose.position.x = self._kin.cargo_mount_x + (row - 0.5) * 1.4 * r_vis
            item.pose.position.y = self._kin.cargo_mount_y + col * 1.4 * r_vis
            item.pose.position.z = self._kin.cargo_mount_z + self._kin.cargo_wall_thickness + r_vis
            item.pose.orientation.w = 1.0
            item.scale.x = 2.0 * r_vis
            item.scale.y = 2.0 * r_vis
            item.scale.z = 2.0 * r_vis
            item.color = ColorRGBA(r=0.95, g=0.55, b=0.15, a=0.95)
            arr.markers.append(item)

        self._marker_pub.publish(arr)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = TerraManipulationNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
