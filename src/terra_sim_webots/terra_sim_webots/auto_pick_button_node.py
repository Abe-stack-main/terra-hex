"""One-button proximity Pick & Stow trigger for TERRA-HEX Webots demo videos.

Listens to `/sim/nearest_pick_target` (published by `TerraWebotsDriver`) and
displays live range feedback. When any sample enters crane reach, press
ENTER or SPACE (or enable `auto_trigger:=true`) to execute the full automated
pick-and-stow into the rear cargo bay via `/manipulation/pick_and_stow`.

Usage:
  ros2 run terra_sim_webots auto_pick_button
  ros2 run terra_sim_webots auto_pick_button --ros-args -p auto_trigger:=true
"""

from __future__ import annotations

import math
import select
import sys
import termios
import tty

from geometry_msgs.msg import Twist
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from terra_interfaces.action import PickAndStow
from terra_interfaces.msg import PickTarget

BANNER = """
================================================================
  TERRA-HEX 1-Button Automated Pick & Stow (Webots Demo Mode)
================================================================
  Drive up to any sample object (orange sphere, green cube,
  gold cylinder). Once IN RANGE:
    [ENTER] or [SPACE] : Auto Pick & Stow into rear cargo bay
    [Ctrl+C]           : Quit
================================================================
"""


class AutoPickButtonNode(Node):
    """Proximity rangefinder and 1-button `/manipulation/pick_and_stow` trigger."""

    def __init__(self) -> None:
        super().__init__("terra_auto_pick_button")
        self.declare_parameter("auto_trigger", False)
        self._auto_trigger = bool(self.get_parameter("auto_trigger").value)

        self._latest_target: PickTarget | None = None
        self._busy = False
        self._last_status = ""

        self._cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._pick_client = ActionClient(self, PickAndStow, "/manipulation/pick_and_stow")
        self.create_subscription(PickTarget, "/sim/nearest_pick_target", self._on_target, 10)
        self.create_timer(0.15, self._render_status)

    def _on_target(self, msg: PickTarget) -> None:
        self._latest_target = msg
        if self._auto_trigger and not self._busy and msg.confidence >= 0.5:
            self.trigger_pick()

    def _render_status(self) -> None:
        if self._busy:
            return
        if self._latest_target is None:
            line = "\rWaiting for /sim/nearest_pick_target from Webots...                              "
        else:
            p = self._latest_target.target_pose.pose.position
            dist = math.hypot(p.x, p.y)
            in_range = self._latest_target.confidence >= 0.5
            if in_range:
                line = (
                    f"\r>>> IN RANGE: {self._latest_target.object_class} "
                    f"({p.x:+.3f},{p.y:+.3f},{p.z:+.3f})m — PRESS [ENTER/SPACE] TO PICK & STOW! <<<   "
                )
            else:
                line = (
                    f"\rNearest: {self._latest_target.object_class} at ({p.x:+.2f},{p.y:+.2f})m "
                    f"(dist={dist:.2f}m) — drive closer to pick...                                      "
                )
        if line != self._last_status:
            sys.stdout.write(line)
            sys.stdout.flush()
            self._last_status = line

    def trigger_pick(self) -> bool:
        if self._busy:
            return False
        if self._latest_target is None or self._latest_target.confidence < 0.5:
            sys.stdout.write("\n[Not in range] Drive closer to a sample object before pressing pick.\n")
            sys.stdout.flush()
            self._last_status = ""
            return False
        if not self._pick_client.server_is_ready():
            sys.stdout.write("\n[Waiting] /manipulation/pick_and_stow action server not ready.\n")
            sys.stdout.flush()
            self._last_status = ""
            return False

        # Halt base cleanly before picking
        self._cmd_vel_pub.publish(Twist())
        target = self._latest_target
        goal = PickAndStow.Goal()
        goal.target_pose = target.target_pose
        goal.object_class = target.object_class or "sample"
        goal.estimated_diameter_m = float(target.estimated_diameter_m)
        goal.return_home_after_stow = True

        self._busy = True
        p = target.target_pose.pose.position
        sys.stdout.write(
            f"\n>>> Starting automated Pick & Stow for '{goal.object_class}' "
            f"at ({p.x:+.3f}, {p.y:+.3f}, {p.z:+.3f}) m...\n"
        )
        sys.stdout.flush()

        send_future = self._pick_client.send_goal_async(goal, feedback_callback=self._on_feedback)
        send_future.add_done_callback(self._on_goal_response)
        return True

    def _on_feedback(self, feedback_msg) -> None:
        fb = feedback_msg.feedback
        sys.stdout.write(
            f"\r  [{fb.current_state:<22}] {fb.progress * 100.0:5.1f}%  grip={fb.grip_effort:.2f} N*m      "
        )
        sys.stdout.flush()

    def _on_goal_response(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle or not goal_handle.accepted:
            sys.stdout.write("\n[Rejected] PickAndStow goal rejected.\n")
            sys.stdout.flush()
            self._busy = False
            self._last_status = ""
            return
        res_future = goal_handle.get_result_async()
        res_future.add_done_callback(self._on_result)

    def _on_result(self, future) -> None:
        result = future.result().result
        status = "SUCCESS" if result.success else "FAILED"
        sys.stdout.write(
            f"\n<<< Pick & Stow {status}: {result.message} "
            f"(stowed items: {result.stowed_item_count})\n"
        )
        sys.stdout.flush()
        self._busy = False
        self._last_status = ""


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = AutoPickButtonNode()
    try:
        print(BANNER, flush=True)
        if not sys.stdin.isatty():
            rclpy.spin(node)
        else:
            fd = sys.stdin.fileno()
            old = termios.tcgetattr(fd)
            try:
                tty.setcbreak(fd)
                while rclpy.ok():
                    rclpy.spin_once(node, timeout_sec=0.05)
                    ready, _, _ = select.select([sys.stdin], [], [], 0.0)
                    if ready:
                        ch = sys.stdin.read(1)
                        if ch == "\x03":
                            break
                        if ch in ("\n", "\r", " ", "p", "P"):
                            node.trigger_pick()
            finally:
                termios.tcsetattr(fd, termios.TCSADRAIN, old)
                sys.stdout.write("\n")
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
