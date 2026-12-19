"""Webots `webots_ros2_driver` Python plugin for TERRA-HEX.

Bridges the simulated Webots physics robot (`TerraHex.proto`) to the mandatory
ROS 2 interfaces declared in `AGENTS.md`:
  - Subscribes: /terra/leg_joint_commands   (std_msgs/msg/Float64MultiArray, 18)
                /terra/crane_joint_commands (std_msgs/msg/Float64MultiArray, 5)
  - Publishes:  /joint_states               (sensor_msgs/msg/JointState, 28)
                /imu/data                   (sensor_msgs/msg/Imu)
                /scan                       (sensor_msgs/msg/LaserScan)
                /camera/color/image_raw     (sensor_msgs/msg/Image)
                /camera/color/camera_info   (sensor_msgs/msg/CameraInfo)
                /camera/depth/image_rect_raw(sensor_msgs/msg/Image, 32FC1)
                /sim/foot_contacts          (std_msgs/msg/Float64MultiArray, 6)
                /sim/ground_truth_odom      (nav_msgs/msg/Odometry)
"""

from __future__ import annotations

import array
import math
from pathlib import Path
from typing import Any

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from std_msgs.msg import Float64MultiArray
import yaml

from terra_interfaces.msg import PickTarget
from terra_sim_webots.bridge_core import (
    FOOT_SENSOR_NAMES,
    WebotsJointBridge,
    compute_camera_intrinsics,
    evaluate_foot_contacts,
    rpy_to_quaternion,
    sanitize_lidar_ranges,
    select_nearest_sample,
)


def _resolve_default_paths() -> tuple[Path, Path]:
    desc_share = Path(get_package_share_directory("terra_description"))
    sim_share = Path(get_package_share_directory("terra_sim_webots"))
    return (
        desc_share / "config" / "dimensions_05m.yaml",
        sim_share / "config" / "webots_params.yaml",
    )


class TerraWebotsDriver:
    """`webots_ros2_driver` plugin for TERRA-HEX physics simulation."""

    def init(self, webots_node: Any, properties: dict[str, Any]) -> None:
        self._robot = webots_node.robot
        self._timestep_ms = max(1, int(round(float(self._robot.getBasicTimeStep()))))
        self._dt_s = self._timestep_ms * 1e-3

        default_dims, default_sim = _resolve_default_paths()
        dims_path = Path(properties.get("config_file", str(default_dims)))
        sim_path = Path(properties.get("sim_params_file", str(default_sim)))

        self._bridge = WebotsJointBridge.from_yaml(dims_path)
        dims_cfg = yaml.safe_load(dims_path.read_text(encoding="utf-8"))
        sim_all = yaml.safe_load(sim_path.read_text(encoding="utf-8"))
        sim_cfg = sim_all["webots_sim"]
        pg_cfg = sim_all.get("proving_ground", {})

        crane_cfg = dims_cfg["crane"]
        chassis_cfg = dims_cfg["chassis"]
        grip_cfg = dims_cfg["gripper"]
        crane_reach = float(crane_cfg["l_boom"]) + float(crane_cfg["l_stick"])
        self._turret_mount_xy = (float(crane_cfg["mount_x"]), float(crane_cfg["mount_y"]))
        self._pick_min_r = 0.42 * crane_reach
        self._pick_max_r = 0.94 * crane_reach
        # Offset TCP slightly above sphere center so 3 curved fingertips cradle beneath the equator
        self._grasp_z_lift = 0.50 * (float(grip_cfg["proximal_length"]) + float(grip_cfg["distal_length"])) * 0.72
        self._sample_diameter_m = float(pg_cfg.get("sample_diameter_ratio", 0.19)) * float(chassis_cfg["length"])
        self._sample_mass_kg = max(0.05, float(pg_cfg.get("sample_mass_ratio", 0.04)) * float(chassis_cfg["mass"]))

        self._lidar_period_ms = max(self._timestep_ms, int(sim_cfg.get("lidar_update_period_ms", 100)))
        self._camera_period_ms = max(self._timestep_ms, int(sim_cfg.get("camera_update_period_ms", 100)))
        self._imu_period_ms = max(self._timestep_ms, int(sim_cfg.get("imu_update_period_ms", self._timestep_ms)))
        self._publish_lidar = bool(sim_cfg.get("publish_lidar", True))
        self._publish_camera = bool(sim_cfg.get("publish_camera", True))
        self._publish_depth = bool(sim_cfg.get("publish_depth", True))
        self._publish_gt = bool(sim_cfg.get("publish_ground_truth", True))
        self._publish_contacts = bool(sim_cfg.get("publish_foot_contacts", True))

        # Bind all 28 motors and position sensors, initializing motors to YAML stance/stowed
        self._motors: dict[str, Any] = {}
        self._pos_sensors: dict[str, Any] = {}
        init_targets = self._bridge.targets
        for spec in self._bridge.joint_specs:
            motor = self._get_device_optional(spec.name)
            if motor is not None:
                motor.setVelocity(spec.max_velocity)
                motor.setPosition(init_targets[spec.name])
                if hasattr(motor, "enableTorqueFeedback"):
                    motor.enableTorqueFeedback(self._timestep_ms)
                self._motors[spec.name] = motor

            sensor = self._get_device_optional(spec.sensor_name)
            if sensor is not None:
                sensor.enable(self._timestep_ms)
                self._pos_sensors[spec.name] = sensor

        # Onboard sensors
        self._imu_orient = self._get_device_optional("imu_orientation")
        self._imu_gyro = self._get_device_optional("imu_gyro")
        self._imu_accel = self._get_device_optional("imu_accel")
        for dev in (self._imu_orient, self._imu_gyro, self._imu_accel):
            if dev is not None:
                dev.enable(self._imu_period_ms)

        self._gps = self._get_device_optional("gps_ground_truth")
        if self._gps is not None and self._publish_gt:
            self._gps.enable(self._timestep_ms)

        self._lidar = self._get_device_optional("lidar_2d")
        if self._lidar is not None and self._publish_lidar:
            self._lidar.enable(self._lidar_period_ms)
            if hasattr(self._lidar, "enablePointCloud"):
                self._lidar.enablePointCloud()

        # Optional Supervisor handles for live proving-ground sample tracking (1-button auto-pick)
        self._self_node = None
        self._sample_nodes: list[tuple[str, Any]] = []
        if hasattr(self._robot, "getFromDef") and hasattr(self._robot, "getSelf"):
            try:
                self._self_node = self._robot.getSelf()
                for def_name, label in (
                    ("SAMPLE_ROCK_NEAR", "sample_rock_near"),
                    ("SAMPLE_ORE_FIELD_1", "sample_ore_field_1"),
                    ("SAMPLE_CORE_FIELD_2", "sample_core_field_2"),
                ):
                    snode = self._robot.getFromDef(def_name)
                    if snode is not None:
                        self._sample_nodes.append((label, snode))
            except Exception:
                self._self_node = None
                self._sample_nodes = []

        self._camera = self._get_device_optional("camera_rgb")
        if self._camera is not None and self._publish_camera:
            self._camera.enable(self._camera_period_ms)

        self._depth_cam = self._get_device_optional("camera_depth")
        if self._depth_cam is not None and self._publish_depth:
            self._depth_cam.enable(self._camera_period_ms)

        self._foot_sensors: dict[str, Any] = {}
        if self._publish_contacts:
            for sname in FOOT_SENSOR_NAMES:
                dev = self._get_device_optional(sname)
                if dev is not None:
                    dev.enable(self._timestep_ms)
                    self._foot_sensors[sname] = dev

        # ROS 2 node setup
        if not rclpy.ok():
            rclpy.init(args=None)
        use_sim_time_raw = properties.get("use_sim_time", "true")
        use_sim_time = (
            use_sim_time_raw
            if isinstance(use_sim_time_raw, bool)
            else str(use_sim_time_raw).strip().lower() not in ("false", "0", "no")
        )
        self._node = rclpy.create_node(
            "terra_webots_driver",
            parameter_overrides=[Parameter("use_sim_time", value=use_sim_time)],
        )
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)

        self._node.create_subscription(
            Float64MultiArray, "/terra/leg_joint_commands", self._on_leg_cmd, 10
        )
        self._node.create_subscription(
            Float64MultiArray, "/terra/crane_joint_commands", self._on_crane_cmd, 10
        )

        self._js_pub = self._node.create_publisher(JointState, "/joint_states", 10)
        self._imu_pub = self._node.create_publisher(Imu, "/imu/data", 10)
        self._scan_pub = (
            self._node.create_publisher(LaserScan, "/scan", 10)
            if self._lidar is not None and self._publish_lidar
            else None
        )
        self._rgb_pub = (
            self._node.create_publisher(Image, "/camera/color/image_raw", 10)
            if self._camera is not None and self._publish_camera
            else None
        )
        self._cam_info_pub = (
            self._node.create_publisher(CameraInfo, "/camera/color/camera_info", 10)
            if self._camera is not None and self._publish_camera
            else None
        )
        self._depth_pub = (
            self._node.create_publisher(Image, "/camera/depth/image_rect_raw", 10)
            if self._depth_cam is not None and self._publish_depth
            else None
        )
        self._contact_pub = (
            self._node.create_publisher(Float64MultiArray, "/sim/foot_contacts", 10)
            if self._publish_contacts
            else None
        )
        self._gt_odom_pub = (
            self._node.create_publisher(Odometry, "/sim/ground_truth_odom", 10)
            if self._gps is not None and self._publish_gt
            else None
        )
        self._pick_target_pub = (
            self._node.create_publisher(PickTarget, "/sim/nearest_pick_target", 10)
            if self._self_node is not None and self._sample_nodes
            else None
        )

        self._step_count = 0
        self._lidar_stride = max(1, self._lidar_period_ms // self._timestep_ms)
        self._camera_stride = max(1, self._camera_period_ms // self._timestep_ms)

        self._node.get_logger().info(
            f"TERRA-HEX Webots driver initialized: {len(self._motors)}/28 motors, "
            f"{len(self._pos_sensors)}/28 position sensors, "
            f"{len(self._foot_sensors)}/6 foot bumpers, step={self._timestep_ms} ms"
        )

    def _get_device_optional(self, name: str) -> Any | None:
        try:
            return self._robot.getDevice(name)
        except Exception:
            return None

    def _on_leg_cmd(self, msg: Float64MultiArray) -> None:
        if not self._bridge.apply_leg_command(msg.data):
            self._node.get_logger().warn(
                f"Ignoring invalid /terra/leg_joint_commands (len={len(msg.data)})"
            )

    def _on_crane_cmd(self, msg: Float64MultiArray) -> None:
        if not self._bridge.apply_crane_command(msg.data):
            self._node.get_logger().warn(
                f"Ignoring invalid /terra/crane_joint_commands (len={len(msg.data)})"
            )

    def _current_stamp(self):
        return self._node.get_clock().now().to_msg()

    def step(self) -> None:
        # Drain all immediately queued ROS callbacks so leg and crane topics never starve each other
        for _ in range(8):
            self._executor.spin_once(timeout_sec=0.0)

        # 1. Command all motors with clamped targets
        targets = self._bridge.targets
        for name, motor in self._motors.items():
            motor.setPosition(targets[name])

        stamp = self._current_stamp()

        # 2. Read joint positions & torques -> /joint_states
        measured_pos = {
            name: float(sensor.getValue()) for name, sensor in self._pos_sensors.items()
        }
        measured_eff: dict[str, float] = {}
        for name, motor in self._motors.items():
            if hasattr(motor, "getTorqueFeedback"):
                measured_eff[name] = float(motor.getTorqueFeedback())

        snap = self._bridge.build_joint_state_snapshot(
            measured_pos, measured_eff, dt_s=self._dt_s
        )
        js = JointState()
        js.header.stamp = stamp
        js.name = list(snap.names)
        js.position = list(snap.positions)
        js.velocity = list(snap.velocities)
        js.effort = list(snap.efforts)
        self._js_pub.publish(js)

        # 3. Publish IMU -> /imu/data
        self._publish_imu_msg(stamp)

        # 4. Publish foot contacts -> /sim/foot_contacts
        if self._contact_pub is not None:
            raw_contacts = {
                name: float(dev.getValue()) for name, dev in self._foot_sensors.items()
            }
            cmsg = Float64MultiArray()
            cmsg.data = evaluate_foot_contacts(raw_contacts)
            self._contact_pub.publish(cmsg)

        # 5. Publish ground truth pose -> /sim/ground_truth_odom
        if self._gt_odom_pub is not None and self._gps is not None:
            self._publish_ground_truth(stamp)

        self._step_count += 1

        # 6. Publish 2D LiDAR at configured stride -> /scan (skip tick 0 before first sample)
        if (
            self._scan_pub is not None
            and self._lidar is not None
            and (self._step_count % self._lidar_stride == 0)
        ):
            self._publish_lidar_scan(stamp)

        # 7. Publish RGB-D camera & nearest pick target at configured stride
        if self._step_count % self._camera_stride == 0:
            if self._rgb_pub is not None and self._camera is not None:
                self._publish_rgb_and_info(stamp)
            if self._depth_pub is not None and self._depth_cam is not None:
                self._publish_depth_image(stamp)
            if self._pick_target_pub is not None:
                self._publish_nearest_pick_target(stamp)

    def _publish_imu_msg(self, stamp) -> None:
        if self._imu_orient is None and self._imu_gyro is None and self._imu_accel is None:
            return
        msg = Imu()
        msg.header.stamp = stamp
        msg.header.frame_id = "imu_link"
        if self._imu_orient is not None:
            roll, pitch, yaw = self._imu_orient.getRollPitchYaw()
            qx, qy, qz, qw = rpy_to_quaternion(float(roll), float(pitch), float(yaw))
            msg.orientation.x = qx
            msg.orientation.y = qy
            msg.orientation.z = qz
            msg.orientation.w = qw
            msg.orientation_covariance[0] = 0.002
            msg.orientation_covariance[4] = 0.002
            msg.orientation_covariance[8] = 0.005
        else:
            msg.orientation.w = 1.0
            msg.orientation_covariance[0] = -1.0

        if self._imu_gyro is not None:
            gx, gy, gz = self._imu_gyro.getValues()
            msg.angular_velocity.x = float(gx)
            msg.angular_velocity.y = float(gy)
            msg.angular_velocity.z = float(gz)
            msg.angular_velocity_covariance[0] = 0.001
            msg.angular_velocity_covariance[4] = 0.001
            msg.angular_velocity_covariance[8] = 0.001

        if self._imu_accel is not None:
            ax, ay, az = self._imu_accel.getValues()
            msg.linear_acceleration.x = float(ax)
            msg.linear_acceleration.y = float(ay)
            msg.linear_acceleration.z = float(az)
            msg.linear_acceleration_covariance[0] = 0.02
            msg.linear_acceleration_covariance[4] = 0.02
            msg.linear_acceleration_covariance[8] = 0.02

        self._imu_pub.publish(msg)

    def _publish_ground_truth(self, stamp) -> None:
        pos = self._gps.getValues()
        if any(not math.isfinite(float(v)) for v in pos):
            return
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = float(pos[0])
        odom.pose.pose.position.y = float(pos[1])
        odom.pose.pose.position.z = float(pos[2])

        if self._imu_orient is not None:
            roll, pitch, yaw = self._imu_orient.getRollPitchYaw()
            qx, qy, qz, qw = rpy_to_quaternion(float(roll), float(pitch), float(yaw))
            odom.pose.pose.orientation.x = qx
            odom.pose.pose.orientation.y = qy
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
        else:
            odom.pose.pose.orientation.w = 1.0

        self._gt_odom_pub.publish(odom)

    def _publish_lidar_scan(self, stamp) -> None:
        try:
            if hasattr(self._lidar, "range_image") and not bool(self._lidar.range_image):
                return
            raw = self._lidar.getRangeImage()
            if not raw:
                return
            ranges_list = list(raw)
        except (ValueError, TypeError, BufferError, SystemError):
            # Webots returns a NULL ctypes pointer before the first scan frame or in --no-rendering
            return
        n = len(ranges_list)
        if n == 0:
            return
        fov = float(self._lidar.getFov())
        min_r = float(self._lidar.getMinRange())
        max_r = float(self._lidar.getMaxRange())
        angle_inc = fov / float(n)

        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = "lidar_link"
        scan.angle_min = -0.5 * fov
        scan.angle_max = 0.5 * fov - angle_inc
        scan.angle_increment = angle_inc
        scan.scan_time = self._lidar_period_ms * 1e-3
        scan.range_min = min_r
        scan.range_max = max_r
        scan.ranges = sanitize_lidar_ranges(ranges_list, min_r, max_r, reverse_for_ccw=True)
        self._scan_pub.publish(scan)

    def _publish_rgb_and_info(self, stamp) -> None:
        try:
            raw_bytes = self._camera.getImage()
            if not raw_bytes:
                return
            data = bytes(raw_bytes)
        except (ValueError, TypeError, BufferError, SystemError):
            return
        width = int(self._camera.getWidth())
        height = int(self._camera.getHeight())
        fov = float(self._camera.getFov())

        img = Image()
        img.header.stamp = stamp
        img.header.frame_id = "camera_optical_frame"
        img.height = height
        img.width = width
        img.encoding = "bgra8"
        img.is_bigendian = 0
        img.step = width * 4
        img.data = data
        self._rgb_pub.publish(img)

        fx, fy, cx, cy = compute_camera_intrinsics(width, height, fov)
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = "camera_optical_frame"
        info.width = width
        info.height = height
        info.distortion_model = "plumb_bob"
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self._cam_info_pub.publish(info)

    def _publish_depth_image(self, stamp) -> None:
        try:
            if hasattr(self._depth_cam, "range_image") and not bool(self._depth_cam.range_image):
                return
            raw_depth = self._depth_cam.getRangeImage()
            if not raw_depth:
                return
            buf = array.array("f", (float(v) for v in raw_depth))
        except (ValueError, TypeError, BufferError, SystemError):
            return
        width = int(self._depth_cam.getWidth())
        height = int(self._depth_cam.getHeight())

        img = Image()
        img.header.stamp = stamp
        img.header.frame_id = "camera_optical_frame"
        img.height = height
        img.width = width
        img.encoding = "32FC1"
        img.is_bigendian = 0
        img.step = width * 4
        img.data = buf.tobytes()
        self._depth_pub.publish(img)

    def _publish_nearest_pick_target(self, stamp) -> None:
        try:
            robot_pos = self._self_node.getPosition()
            robot_rot = self._self_node.getOrientation()
            samples_world = [
                (label, node.getPosition(), self._sample_diameter_m, self._sample_mass_kg)
                for label, node in self._sample_nodes
            ]
        except Exception:
            return

        cand = select_nearest_sample(
            robot_pos,
            robot_rot,
            samples_world,
            turret_mount_xy=self._turret_mount_xy,
            min_turret_radius_m=self._pick_min_r,
            max_turret_radius_m=self._pick_max_r,
        )
        if cand is None:
            return

        msg = PickTarget()
        msg.header.stamp = stamp
        msg.header.frame_id = "base_link"
        msg.target_pose = PoseStamped()
        msg.target_pose.header.stamp = stamp
        msg.target_pose.header.frame_id = "base_link"
        msg.target_pose.pose.position.x = cand.xyz_base_link[0]
        msg.target_pose.pose.position.y = cand.xyz_base_link[1]
        msg.target_pose.pose.position.z = cand.xyz_base_link[2] + self._grasp_z_lift
        msg.target_pose.pose.orientation.w = 1.0
        msg.object_class = cand.name
        msg.confidence = 1.0 if cand.in_range else 0.0
        msg.estimated_diameter_m = float(cand.diameter_m)
        msg.estimated_mass_kg = float(cand.mass_kg)
        self._pick_target_pub.publish(msg)
