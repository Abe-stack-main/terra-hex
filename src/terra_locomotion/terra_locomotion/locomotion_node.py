"""ROS 2 locomotion controller node for TERRA-HEX.

Bridges pure-Python kinematics, gait generation, IMU/CoM stabilization, and
kinematic leg odometry to the mandatory ROS 2 interfaces declared in AGENTS.md.
"""

from __future__ import annotations

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import ColorRGBA, Float64MultiArray
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from terra_interfaces.msg import GaitCmd, PayloadState
from terra_interfaces.srv import SetGait
from terra_locomotion.body_stabilizer import (
    BodyStabilizer,
    StabilizerConfig,
    quat_to_rpy,
    rpy_to_quat,
)
from terra_locomotion.gait_generator import (
    GAIT_NAME_TO_ID,
    GAIT_TRIPOD,
    GaitCommand,
    GaitGenerator,
    GaitParams,
)
from terra_locomotion.kinematics import (
    LEG_ORDER,
    HexapodKinematics,
    compute_support_polygon_2d,
    support_polygon_margin,
)
from terra_locomotion.leg_odometry import LegOdometry


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class TerraLocomotionNode(Node):
    """50 Hz ROS 2 hexapod locomotion node (scale-invariant via YAML config)."""

    def __init__(self) -> None:
        super().__init__("terra_locomotion_node")

        default_cfg = str(
            Path(get_package_share_directory("terra_description"))
            / "config"
            / "dimensions_05m.yaml"
        )
        self.declare_parameter("config_file", default_cfg)
        self.declare_parameter("control_rate_hz", 50.0)
        self.declare_parameter("cmd_vel_timeout_s", 0.5)
        self.declare_parameter("default_gait", "TRIPOD")
        self.declare_parameter("step_height_ratio", 0.30)
        self.declare_parameter("step_frequency_hz", 1.0)
        self.declare_parameter("max_stride_ratio", 0.42)
        self.declare_parameter("max_linear_vel_mps", 0.16)
        self.declare_parameter("max_angular_vel_rps", 0.80)
        self.declare_parameter("enable_stabilizer", True)
        self.declare_parameter("stabilizer_kp_roll", 0.85)
        self.declare_parameter("stabilizer_kp_pitch", 0.85)
        self.declare_parameter("stabilizer_kd_roll", 0.08)
        self.declare_parameter("stabilizer_kd_pitch", 0.08)
        self.declare_parameter("stabilizer_max_tilt_rad", 0.2618)
        self.declare_parameter("enable_com_shift", True)
        self.declare_parameter("auto_wave_payload_kg", 0.50)
        self.declare_parameter("auto_wave_slope_rad", 0.2618)
        self.declare_parameter("publish_joint_states", True)
        self.declare_parameter("publish_odom_tf", True)
        self.declare_parameter("publish_support_markers", True)

        cfg_path = Path(self.get_parameter("config_file").value)
        self._kin = HexapodKinematics.from_yaml(cfg_path)

        default_gait_name = str(self.get_parameter("default_gait").value).upper()
        default_gait_id = GAIT_NAME_TO_ID.get(default_gait_name, GAIT_TRIPOD)

        gait_params = GaitParams(
            gait_type=default_gait_id,
            step_height_ratio=float(self.get_parameter("step_height_ratio").value),
            step_frequency=float(self.get_parameter("step_frequency_hz").value),
            max_stride_ratio=float(self.get_parameter("max_stride_ratio").value),
            auto_wave_payload_kg=float(self.get_parameter("auto_wave_payload_kg").value),
            auto_wave_slope_rad=float(self.get_parameter("auto_wave_slope_rad").value),
        )
        self._gait = GaitGenerator(self._kin, gait_params)

        stab_cfg = StabilizerConfig(
            enabled=bool(self.get_parameter("enable_stabilizer").value),
            kp_roll=float(self.get_parameter("stabilizer_kp_roll").value),
            kp_pitch=float(self.get_parameter("stabilizer_kp_pitch").value),
            kd_roll=float(self.get_parameter("stabilizer_kd_roll").value),
            kd_pitch=float(self.get_parameter("stabilizer_kd_pitch").value),
            max_tilt_rad=float(self.get_parameter("stabilizer_max_tilt_rad").value),
            enable_com_shift=bool(self.get_parameter("enable_com_shift").value),
        )
        self._stabilizer = BodyStabilizer(self._kin, stab_cfg)
        self._odometry = LegOdometry()

        self._control_rate_hz = max(10.0, float(self.get_parameter("control_rate_hz").value))
        self._cmd_timeout_s = max(0.05, float(self.get_parameter("cmd_vel_timeout_s").value))
        self._max_lin_vel = float(self.get_parameter("max_linear_vel_mps").value)
        self._max_ang_vel = float(self.get_parameter("max_angular_vel_rps").value)
        self._publish_joint_states = bool(self.get_parameter("publish_joint_states").value)
        self._publish_odom_tf = bool(self.get_parameter("publish_odom_tf").value)
        self._publish_support_markers = bool(self.get_parameter("publish_support_markers").value)

        # Runtime command & sensor state
        self._cmd_vel = GaitCommand()
        self._last_cmd_time_ns: int | None = None
        self._measured_roll: float = 0.0
        self._measured_pitch: float = 0.0
        self._roll_rate: float = 0.0
        self._pitch_rate: float = 0.0
        self._payload_mass_kg: float = 0.0
        self._leg_joint_names = self._kin.leg_joint_names()
        self._last_tick_ns = self.get_clock().now().nanoseconds

        # Publishers
        self._leg_cmd_pub = self.create_publisher(
            Float64MultiArray, "/terra/leg_joint_commands", 10
        )
        self._odom_pub = self.create_publisher(Odometry, "/odom/legs", 10)
        self._joint_state_pub = (
            self.create_publisher(JointState, "/joint_states", 10)
            if self._publish_joint_states
            else None
        )
        self._marker_pub = (
            self.create_publisher(MarkerArray, "/terra/support_polygon", 10)
            if self._publish_support_markers
            else None
        )
        self._tf_broadcaster = TransformBroadcaster(self) if self._publish_odom_tf else None

        # Subscribers
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(Imu, "/imu/data", self._on_imu, 10)
        self.create_subscription(PayloadState, "/payload/state", self._on_payload, 10)
        self.create_subscription(GaitCmd, "/locomotion/gait_cmd", self._on_gait_cmd, 10)

        # Services
        self.create_service(SetGait, "/locomotion/gait_mode", self._on_set_gait)

        self._timer = self.create_timer(1.0 / self._control_rate_hz, self._control_loop)
        self.get_logger().info(
            f"TERRA-HEX locomotion node started ({self._control_rate_hz:.0f} Hz, "
            f"gait={self._gait.active_gait_name}, config={cfg_path.name})"
        )

    def _on_cmd_vel(self, msg: Twist) -> None:
        vx = _clamp(float(msg.linear.x), -self._max_lin_vel, self._max_lin_vel)
        vy = _clamp(float(msg.linear.y), -self._max_lin_vel, self._max_lin_vel)
        wz = _clamp(float(msg.angular.z), -self._max_ang_vel, self._max_ang_vel)
        self._cmd_vel = GaitCommand(vx=vx, vy=vy, wz=wz)
        self._last_cmd_time_ns = self.get_clock().now().nanoseconds

    def _on_imu(self, msg: Imu) -> None:
        roll, pitch, _ = quat_to_rpy(
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        )
        self._measured_roll = roll
        self._measured_pitch = pitch
        self._roll_rate = float(msg.angular_velocity.x)
        self._pitch_rate = float(msg.angular_velocity.y)

    def _on_payload(self, msg: PayloadState) -> None:
        self._payload_mass_kg = max(0.0, float(msg.estimated_mass_kg)) if msg.cargo_present else 0.0

    def _on_gait_cmd(self, msg: GaitCmd) -> None:
        self._gait.update_parameters(
            gait_type=int(msg.gait_type),
            duty_factor=float(msg.duty_factor) if msg.duty_factor > 0.0 else None,
            step_height=float(msg.step_height) if msg.step_height > 0.0 else None,
            step_frequency=float(msg.step_frequency) if msg.step_frequency > 0.0 else None,
            body_height=float(msg.body_height) if msg.body_height > 0.0 else None,
        )

    def _on_set_gait(self, request: SetGait.Request, response: SetGait.Response) -> SetGait.Response:
        duration = float(request.transition_duration_s) if request.transition_duration_s > 0.0 else 0.4
        ok, message = self._gait.set_gait(int(request.gait_type), transition_duration_s=duration)
        response.success = ok
        response.message = message
        response.active_gait = int(self._gait.active_gait)
        self.get_logger().info(f"/locomotion/gait_mode: {message}")
        return response

    def _control_loop(self) -> None:
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        dt = max(1e-4, min(0.1, (now_ns - self._last_tick_ns) * 1e-9))
        self._last_tick_ns = now_ns

        # Command watchdog stops walking cleanly if /cmd_vel stream stalls
        if (
            self._last_cmd_time_ns is None
            or (now_ns - self._last_cmd_time_ns) * 1e-9 > self._cmd_timeout_s
        ):
            active_cmd = GaitCommand(0.0, 0.0, 0.0)
        else:
            active_cmd = self._cmd_vel

        # Enforce WAVE gait automatically on heavy cargo or steep slope
        switched, reason = self._gait.enforce_safety_gait(
            payload_mass_kg=self._payload_mass_kg,
            roll_rad=self._measured_roll,
            pitch_rad=self._measured_pitch,
        )
        if switched:
            self.get_logger().warn(reason)

        gait_out = self._gait.step(dt, active_cmd)

        pose_offset = self._stabilizer.compute_pose_offset(
            measured_roll=self._measured_roll,
            measured_pitch=self._measured_pitch,
            roll_rate=self._roll_rate,
            pitch_rate=self._pitch_rate,
            payload_mass_kg=self._payload_mass_kg,
        )
        stabilized_feet = self._stabilizer.apply(gait_out.foot_positions, pose_offset)
        leg_angles = self._kin.solve_all_legs(stabilized_feet, clamp=True)

        # Compute achieved foot positions via FK for accurate leg odometry
        achieved_feet = {
            leg: self._kin.forward_kinematics(
                leg, leg_angles[leg].coxa, leg_angles[leg].femur, leg_angles[leg].tibia
            )
            for leg in LEG_ORDER
        }
        odom_state = self._odometry.update(achieved_feet, gait_out.in_stance, dt)

        stamp = now.to_msg()
        self._publish_leg_commands(leg_angles)
        self._publish_odometry(stamp, odom_state)
        if self._joint_state_pub is not None:
            self._publish_full_joint_state(stamp, leg_angles)
        if self._marker_pub is not None:
            self._publish_support_polygon(stamp, achieved_feet, gait_out.in_stance)

    def _publish_leg_commands(self, leg_angles: dict) -> None:
        cmd_msg = Float64MultiArray()
        data: list[float] = []
        for leg in LEG_ORDER:
            ang = leg_angles[leg]
            data.extend((ang.coxa, ang.femur, ang.tibia))
        cmd_msg.data = data
        self._leg_cmd_pub.publish(cmd_msg)

    def _publish_full_joint_state(self, stamp, leg_angles: dict) -> None:
        js = JointState()
        js.header.stamp = stamp
        names: list[str] = list(self._leg_joint_names)
        positions: list[float] = []
        for leg in LEG_ORDER:
            ang = leg_angles[leg]
            positions.extend((ang.coxa, ang.femur, ang.tibia))

        for name, pos in self._kin.stowed_crane_joints.items():
            names.append(name)
            positions.append(pos)
        for name, pos in self._kin.stowed_gripper_joints.items():
            names.append(name)
            positions.append(pos)

        js.name = names
        js.position = positions
        self._joint_state_pub.publish(js)

    def _publish_odometry(self, stamp, odom_state) -> None:
        qx, qy, qz, qw = rpy_to_quat(0.0, 0.0, odom_state.yaw)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_footprint"
        odom.pose.pose.position.x = odom_state.x
        odom.pose.pose.position.y = odom_state.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = odom_state.vx
        odom.twist.twist.linear.y = odom_state.vy
        odom.twist.twist.angular.z = odom_state.wz
        # Diagonal covariance estimates for downstream robot_localization EKF
        odom.pose.covariance[0] = 0.02
        odom.pose.covariance[7] = 0.02
        odom.pose.covariance[35] = 0.04
        odom.twist.covariance[0] = 0.01
        odom.twist.covariance[7] = 0.01
        odom.twist.covariance[35] = 0.02
        self._odom_pub.publish(odom)

        if self._tf_broadcaster is not None:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = "odom"
            tf_msg.child_frame_id = "base_footprint"
            tf_msg.transform.translation.x = odom_state.x
            tf_msg.transform.translation.y = odom_state.y
            tf_msg.transform.translation.z = 0.0
            tf_msg.transform.rotation.x = qx
            tf_msg.transform.rotation.y = qy
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self._tf_broadcaster.sendTransform(tf_msg)

    def _publish_support_polygon(self, stamp, feet_base_link: dict, in_stance: dict) -> None:
        stance_xy = [(feet_base_link[leg][0], feet_base_link[leg][1]) for leg in LEG_ORDER if in_stance[leg]]
        hull = compute_support_polygon_2d(stance_xy)
        com_xy = self._stabilizer.compute_com_xy(self._payload_mass_kg)
        margin = support_polygon_margin(stance_xy, com_xy)

        arr = MarkerArray()

        poly = Marker()
        poly.header.stamp = stamp
        poly.header.frame_id = "base_footprint"
        poly.ns = "support_polygon"
        poly.id = 0
        poly.type = Marker.LINE_STRIP
        poly.action = Marker.ADD
        poly.scale.x = 0.006
        poly.color = (
            ColorRGBA(r=0.15, g=0.90, b=0.35, a=0.95)
            if margin > 0.01
            else ColorRGBA(r=0.95, g=0.25, b=0.20, a=0.95)
        )
        if len(hull) >= 3:
            for px, py in hull + [hull[0]]:
                poly.points.append(Point(x=px, y=py, z=0.003))
        arr.markers.append(poly)

        com_marker = Marker()
        com_marker.header.stamp = stamp
        com_marker.header.frame_id = "base_footprint"
        com_marker.ns = "support_polygon"
        com_marker.id = 1
        com_marker.type = Marker.SPHERE
        com_marker.action = Marker.ADD
        com_marker.pose.position.x = com_xy[0]
        com_marker.pose.position.y = com_xy[1]
        com_marker.pose.position.z = 0.008
        com_marker.pose.orientation.w = 1.0
        com_marker.scale.x = 0.022
        com_marker.scale.y = 0.022
        com_marker.scale.z = 0.022
        com_marker.color = ColorRGBA(r=1.0, g=0.75, b=0.1, a=0.95)
        arr.markers.append(com_marker)

        self._marker_pub.publish(arr)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = TerraLocomotionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
