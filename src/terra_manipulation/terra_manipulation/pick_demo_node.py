"""Scripted demo action client for TERRA-HEX PickAndStow in RViz 2.

Sends scale-invariant ground sample targets to ``/manipulation/pick_and_stow``
and logs live state feedback, grip effort, and cargo stow count.
"""

from __future__ import annotations

from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from terra_interfaces.action import PickAndStow
from terra_manipulation.crane_kinematics import CraneKinematics
from terra_manipulation.gripper_controller import GripperController


class TerraPickDemoNode(Node):
    """Action client showcasing autonomous multi-item pick-and-stow cycles."""

    def __init__(self) -> None:
        super().__init__("terra_pick_demo")

        default_cfg = str(
            Path(get_package_share_directory("terra_description"))
            / "config"
            / "dimensions_05m.yaml"
        )
        self.declare_parameter("config_file", default_cfg)
        self.declare_parameter("loop", False)
        self.declare_parameter("single_shot", False)
        self.declare_parameter("pause_between_picks_s", 1.5)
        self.declare_parameter("startup_delay_s", 1.5)

        cfg_path = Path(self.get_parameter("config_file").value)
        self._kin = CraneKinematics.from_yaml(cfg_path)
        self._gripper = GripperController.from_yaml(cfg_path)
        self._loop = bool(self.get_parameter("loop").value)
        self._single_shot = bool(self.get_parameter("single_shot").value)
        self._pause_s = max(0.2, float(self.get_parameter("pause_between_picks_s").value))
        self._startup_delay_s = max(0.0, float(self.get_parameter("startup_delay_s").value))

        self._client = ActionClient(self, PickAndStow, "/manipulation/pick_and_stow")

    def _build_demo_targets(self) -> list[tuple[str, float, float, float, float]]:
        """Generate scale-invariant (class, x, y, z_footprint, diameter) ground targets."""
        mx = self._kin.mount_x
        r_mid = 1.35 * self._kin.l_boom
        r_far = 1.50 * self._kin.l_boom
        y_off = 0.55 * self._kin.l_boom
        d_med = 0.32 * self._gripper.max_aperture_m
        d_small = 0.28 * self._gripper.max_aperture_m
        d_large = 0.38 * self._gripper.max_aperture_m

        targets = [
            ("rock_sample", mx + r_mid, y_off, 0.5 * d_med, d_med),
            ("timber_dowel", mx + r_far, -y_off, 0.5 * d_small, d_small),
            ("mineral_core", mx + 1.25 * self._kin.l_boom, 0.0, 0.5 * d_large, d_large),
        ]
        return targets[:1] if self._single_shot else targets

    def run(self) -> int:
        if self._startup_delay_s > 0.0:
            time.sleep(self._startup_delay_s)

        self.get_logger().info("Waiting for /manipulation/pick_and_stow action server...")
        if not self._client.wait_for_server(timeout_sec=15.0):
            self.get_logger().error("Action server /manipulation/pick_and_stow not available.")
            return 1

        targets = self._build_demo_targets()
        cycle = 0
        while rclpy.ok():
            cycle += 1
            for idx, (obj_cls, tx, ty, tz_fp, diam) in enumerate(targets):
                if not rclpy.ok():
                    return 0
                is_last = (idx == len(targets) - 1)
                goal = PickAndStow.Goal()
                goal.target_pose = PoseStamped()
                goal.target_pose.header.frame_id = "base_footprint"
                goal.target_pose.header.stamp = self.get_clock().now().to_msg()
                goal.target_pose.pose.position.x = tx
                goal.target_pose.pose.position.y = ty
                goal.target_pose.pose.position.z = tz_fp
                goal.target_pose.pose.orientation.w = 1.0
                goal.object_class = obj_cls
                goal.estimated_diameter_m = float(diam)
                goal.return_home_after_stow = is_last or self._single_shot

                self.get_logger().info(
                    f"[Cycle {cycle} | Target {idx + 1}/{len(targets)}] Sending PickAndStow for "
                    f"'{obj_cls}' at base_footprint=({tx:.3f}, {ty:.3f}, {tz_fp:.3f}) m, d={diam:.3f} m"
                )
                send_future = self._client.send_goal_async(goal, feedback_callback=self._on_feedback)
                rclpy.spin_until_future_complete(self, send_future)
                goal_handle = send_future.result()
                if goal_handle is None or not goal_handle.accepted:
                    self.get_logger().error(f"Goal rejected for '{obj_cls}'")
                    return 1

                result_future = goal_handle.get_result_async()
                rclpy.spin_until_future_complete(self, result_future)
                wrapped = result_future.result()
                res = wrapped.result
                if not res.success:
                    self.get_logger().error(f"PickAndStow failed for '{obj_cls}': {res.message}")
                    return 1
                self.get_logger().info(
                    f"SUCCESS: {res.message} | stowed_item_count={res.stowed_item_count}"
                )
                time.sleep(self._pause_s)

            if not self._loop:
                break
        return 0

    def _on_feedback(self, feedback_msg) -> None:
        fb = feedback_msg.feedback
        self.get_logger().debug(
            f"Feedback: state={fb.current_state} progress={fb.progress:.2f} effort={fb.grip_effort:.2f}"
        )


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = TerraPickDemoNode()
    exit_code = 0
    try:
        exit_code = node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if exit_code != 0:
        raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
