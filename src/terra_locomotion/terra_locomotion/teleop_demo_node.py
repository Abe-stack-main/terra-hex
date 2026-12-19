"""Interactive keyboard teleop and scripted holonomic gait demo for TERRA-HEX.

Usage:
  # Interactive keyboard teleop (W/S, A/D, Q/E, 1/2/3/4 gaits, Space stop)
  ros2 run terra_locomotion gait_teleop

  # Scripted looping RViz showcase (Tripod forward -> Ripple strafe -> Yaw -> Wave)
  ros2 run terra_locomotion gait_teleop --ros-args -p demo_mode:=true
"""

from __future__ import annotations

import select
import sys
import termios
import tty

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node

from terra_interfaces.srv import SetGait
from terra_locomotion.gait_generator import (
    GAIT_NAMES,
    GAIT_RIPPLE,
    GAIT_STANCE,
    GAIT_TRIPOD,
    GAIT_WAVE,
)

HELP_BANNER = """
TERRA-HEX Holonomic Gait Teleop
-------------------------------
  W / S : Forward / Reverse  (vx)
  A / D : Strafe Left / Right (vy)
  Q / E : Rotate CCW / CW     (wz)
  Space : Stop (zero velocity)
  1     : TRIPOD gait
  2     : RIPPLE gait
  3     : WAVE gait
  4     : STANCE (hold)
  Ctrl+C: Quit
"""

# Scripted RViz showcase: (duration_s, gait_id, vx, vy, wz, label)
DEMO_SEGMENTS: tuple[tuple[float, int, float, float, float, str], ...] = (
    (4.0, GAIT_TRIPOD, 0.12, 0.0, 0.0, "Tripod: Forward cruise"),
    (4.0, GAIT_RIPPLE, 0.0, 0.08, 0.0, "Ripple: Lateral strafe left"),
    (4.0, GAIT_TRIPOD, 0.0, 0.0, 0.55, "Tripod: In-place CCW rotation"),
    (4.5, GAIT_WAVE, 0.06, 0.0, 0.0, "Wave: Heavy-load slow forward crawl"),
    (2.0, GAIT_STANCE, 0.0, 0.0, 0.0, "Stance: Hold position"),
)


class GaitTeleopNode(Node):
    """Publishes /cmd_vel and calls /locomotion/gait_mode in demo or keyboard mode."""

    def __init__(self) -> None:
        super().__init__("terra_gait_teleop")
        self.declare_parameter("demo_mode", False)
        self.declare_parameter("linear_speed", 0.10)
        self.declare_parameter("angular_speed", 0.55)

        self._demo_mode = bool(self.get_parameter("demo_mode").value)
        self._lin_speed = float(self.get_parameter("linear_speed").value)
        self._ang_speed = float(self.get_parameter("angular_speed").value)

        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._gait_client = self.create_client(SetGait, "/locomotion/gait_mode")

        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0

        # Demo state
        self._seg_idx = 0
        self._seg_elapsed = 0.0
        self._last_gait_sent: int | None = None

        if self._demo_mode:
            self.get_logger().info("Starting scripted TERRA-HEX RViz gait showcase loop.")
            self.create_timer(0.05, self._demo_tick)
        else:
            self.create_timer(0.05, self._publish_twist)

    def request_gait(self, gait_id: int, transition_s: float = 0.4) -> None:
        if not self._gait_client.service_is_ready():
            return
        req = SetGait.Request()
        req.gait_type = int(gait_id)
        req.transition_duration_s = float(transition_s)
        self._gait_client.call_async(req)
        self.get_logger().info(f"Requested {GAIT_NAMES.get(gait_id, str(gait_id))} gait")

    def _publish_twist(self) -> None:
        msg = Twist()
        msg.linear.x = self._vx
        msg.linear.y = self._vy
        msg.angular.z = self._wz
        self._cmd_pub.publish(msg)

    def _demo_tick(self) -> None:
        dur, gait_id, vx, vy, wz, label = DEMO_SEGMENTS[self._seg_idx]
        if self._last_gait_sent != gait_id:
            self._last_gait_sent = gait_id
            self.get_logger().info(f"[Demo] {label}")
            self.request_gait(gait_id)

        self._vx, self._vy, self._wz = vx, vy, wz
        self._publish_twist()

        self._seg_elapsed += 0.05
        if self._seg_elapsed >= dur:
            self._seg_elapsed = 0.0
            self._seg_idx = (self._seg_idx + 1) % len(DEMO_SEGMENTS)

    def handle_key(self, key: str) -> bool:
        k = key.lower()
        if k == "\x03":  # Ctrl+C
            return False
        if k == "w":
            self._vx, self._vy, self._wz = self._lin_speed, 0.0, 0.0
        elif k == "s":
            self._vx, self._vy, self._wz = -self._lin_speed, 0.0, 0.0
        elif k == "a":
            self._vx, self._vy, self._wz = 0.0, self._lin_speed, 0.0
        elif k == "d":
            self._vx, self._vy, self._wz = 0.0, -self._lin_speed, 0.0
        elif k == "q":
            self._vx, self._vy, self._wz = 0.0, 0.0, self._ang_speed
        elif k == "e":
            self._vx, self._vy, self._wz = 0.0, 0.0, -self._ang_speed
        elif k == " ":
            self._vx, self._vy, self._wz = 0.0, 0.0, 0.0
        elif k == "1":
            self.request_gait(GAIT_TRIPOD)
        elif k == "2":
            self.request_gait(GAIT_RIPPLE)
        elif k == "3":
            self.request_gait(GAIT_WAVE)
        elif k == "4":
            self.request_gait(GAIT_STANCE)
        self._publish_twist()
        return True


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = GaitTeleopNode()

    try:
        if node._demo_mode:
            rclpy.spin(node)
        else:
            print(HELP_BANNER, flush=True)
            if not sys.stdin.isatty():
                node.get_logger().warn("No interactive TTY detected; spinning idle.")
                rclpy.spin(node)
            else:
                fd = sys.stdin.fileno()
                old_settings = termios.tcgetattr(fd)
                try:
                    tty.setcbreak(fd)
                    while rclpy.ok():
                        rclpy.spin_once(node, timeout_sec=0.05)
                        ready, _, _ = select.select([sys.stdin], [], [], 0.0)
                        if ready:
                            ch = sys.stdin.read(1)
                            if not node.handle_key(ch):
                                break
                finally:
                    termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    except KeyboardInterrupt:
        pass
    finally:
        node._vx = node._vy = node._wz = 0.0
        node._publish_twist()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
