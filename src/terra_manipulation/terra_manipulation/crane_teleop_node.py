"""Unified interactive keyboard teleop for TERRA-HEX base drive + 4-DoF crane & gripper.

Communicates strictly over ROS 2 topics, services, and actions (`AGENTS.md` §2):
  - Base drive:  /cmd_vel (Twist), /locomotion/gait_mode (SetGait)
  - Crane jog:   /manipulation/teleop_cmd (Float64MultiArray)
  - Auto pick:   /manipulation/pick_and_stow (PickAndStow action)

Usage:
  ros2 run terra_manipulation crane_teleop
"""

from __future__ import annotations

import math
from pathlib import Path
import select
import sys
import termios
import tty

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from terra_interfaces.action import PickAndStow
from terra_interfaces.msg import PickTarget
from terra_interfaces.srv import SetGait
from terra_manipulation.crane_kinematics import CraneIKUnreachableError, CraneKinematics
from terra_manipulation.gripper_controller import GripperController

HELP_BANNER = """
============================================================
  TERRA-HEX Unified Base + Crane & Gripper Teleop
============================================================
  BASE DRIVE:
    W / S   : Forward / Reverse        A / D : Strafe Left / Right
    Q / E   : Turn CCW / CW            Space : Stop base
    1/2/3/4 : Gait (1=Tripod, 2=Ripple, 3=Wave, 4=Stance)

  CRANE ARM (Cartesian TCP in base_link):
    I / K   : Reach Forward / Back (+X / -X)
    J / L   : Sweep Left / Right   (+Y / -Y)
    R / F   : Lift UP / Lower DOWN (+Z / -Z)
    U / O   : Wrist Pitch Up / Down

  3-FINGER GRIPPER & PRESETS:
    G / H   : Grab (close claw) / Release (open claw wide)
    [ / ]   : Fine Open / Fine Close gripper nudge
    T       : Ready Hover (unfold forward over ground & open)
    B       : Move over Rear Cargo Bay (keeps current grip!)
    X       : Stow arm compactly
    P       : Auto Pick & Stow at current TCP (X, Y, Z)
    Ctrl+C  : Quit
============================================================
Tip: Drive up to an object -> press T -> align with I/K/J/L/R/F
     -> press G to grab -> press R to lift -> press B -> press H to drop!
"""

GAIT_LABELS: dict[int, str] = {
    0: "TRIPOD",
    1: "RIPPLE",
    2: "WAVE",
    3: "STANCE",
}


class CraneTeleopNode(Node):
    """Interactive one-terminal driver for hexapod locomotion + crane manipulation."""

    def __init__(self) -> None:
        super().__init__("terra_crane_teleop")

        default_cfg = str(
            Path(get_package_share_directory("terra_description"))
            / "config"
            / "dimensions_05m.yaml"
        )
        self.declare_parameter("config_file", default_cfg)
        self.declare_parameter("linear_speed", 0.10)
        self.declare_parameter("angular_speed", 0.55)
        self.declare_parameter("jog_step_ratio", 0.055)
        self.declare_parameter("pitch_step_rad", 0.12)

        cfg_path = Path(self.get_parameter("config_file").value)
        self._kin = CraneKinematics.from_yaml(cfg_path)
        self._gripper = GripperController.from_yaml(cfg_path)

        self._lin_speed = float(self.get_parameter("linear_speed").value)
        self._ang_speed = float(self.get_parameter("angular_speed").value)
        reach = self._kin.l_boom + self._kin.l_stick
        self._step_xyz = float(self.get_parameter("jog_step_ratio").value) * reach
        self._step_pitch = float(self.get_parameter("pitch_step_rad").value)

        # Base velocity state
        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0

        # Crane Cartesian cursor (initialized to stowed pose FK)
        stowed_fk = self._kin.forward_kinematics(self._kin.stowed_pose)
        self._tcp_x = stowed_fk.x
        self._tcp_y = stowed_fk.y
        self._tcp_z = stowed_fk.z
        self._tcp_pitch = stowed_fk.pitch
        self._grip_pos = self._gripper.stowed_position

        # Publishers & clients (strictly standard ROS 2 interfaces)
        self._cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._teleop_pub = self.create_publisher(Float64MultiArray, "/manipulation/teleop_cmd", 10)
        self._gait_client = self.create_client(SetGait, "/locomotion/gait_mode")
        self._pick_client = ActionClient(self, PickAndStow, "/manipulation/pick_and_stow")

        # Optional live proximity target from Webots (or Phase 5 perception)
        self._nearest_target: PickTarget | None = None
        self.create_subscription(PickTarget, "/sim/nearest_pick_target", self._on_nearest_target, 10)

        self.create_timer(0.05, self._publish_base_twist)

    def _on_nearest_target(self, msg: PickTarget) -> None:
        was_in_range = self._nearest_target is not None and self._nearest_target.confidence >= 0.5
        now_in_range = msg.confidence >= 0.5
        self._nearest_target = msg
        if now_in_range and not was_in_range:
            self._print_status(f"IN RANGE: {msg.object_class} -> press P!")

    def _publish_base_twist(self) -> None:
        msg = Twist()
        msg.linear.x = self._vx
        msg.linear.y = self._vy
        msg.angular.z = self._wz
        self._cmd_vel_pub.publish(msg)

    def _send_cartesian(self) -> None:
        msg = Float64MultiArray()
        msg.data = [0.0, self._tcp_x, self._tcp_y, self._tcp_z, self._tcp_pitch, self._grip_pos]
        self._teleop_pub.publish(msg)

    def _send_preset(self, preset_id: int) -> None:
        msg = Float64MultiArray()
        msg.data = [1.0, float(preset_id), self._grip_pos]
        self._teleop_pub.publish(msg)

    def _request_gait(self, gait_id: int) -> None:
        if self._gait_client.service_is_ready():
            req = SetGait.Request()
            req.gait_type = int(gait_id)
            req.transition_duration_s = 0.4
            self._gait_client.call_async(req)
        self._print_status(f"Gait -> {GAIT_LABELS.get(gait_id, str(gait_id))}")

    def _try_jog(self, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0, dpitch: float = 0.0) -> None:
        nx = self._tcp_x + dx
        ny = self._tcp_y + dy
        nz = self._tcp_z + dz
        npitch = max(-math.pi, min(math.pi / 2.0, self._tcp_pitch + dpitch))

        try:
            angles = self._kin.inverse_kinematics(
                (nx, ny, nz),
                pitch=npitch,
                allow_pitch_search=(dpitch == 0.0),
                check_collision=True,
                allow_ground_contact=True,
            )
        except CraneIKUnreachableError:
            self._print_status("[Limit] Cannot reach further (press T first if stowed)")
            return

        fk = self._kin.forward_kinematics(angles)
        self._tcp_x, self._tcp_y, self._tcp_z, self._tcp_pitch = fk.x, fk.y, fk.z, fk.pitch
        self._send_cartesian()
        self._print_status("Jog")

    def _apply_ready_hover(self) -> None:
        reach = self._kin.l_boom + self._kin.l_stick
        target = (
            self._kin.mount_x + 0.72 * reach,
            self._kin.mount_y,
            -0.55 * self._kin.base_link_z,
        )
        angles = self._kin.inverse_kinematics(
            target,
            pitch=-math.pi / 2.0,
            allow_pitch_search=True,
            check_collision=True,
            allow_ground_contact=True,
        )
        fk = self._kin.forward_kinematics(angles)
        self._tcp_x, self._tcp_y, self._tcp_z, self._tcp_pitch = fk.x, fk.y, fk.z, fk.pitch
        self._grip_pos = self._gripper.proximal_lower
        self._send_preset(1)
        self._print_status("Preset -> READY HOVER (claw open)")

    def _apply_cargo_bay(self) -> None:
        angles = self._kin.inverse_kinematics(
            self._kin.cargo_drop_target,
            pitch=-1.4835,
            allow_pitch_search=True,
            check_collision=True,
        )
        fk = self._kin.forward_kinematics(angles)
        self._tcp_x, self._tcp_y, self._tcp_z, self._tcp_pitch = fk.x, fk.y, fk.z, fk.pitch
        self._send_preset(2)
        self._print_status("Preset -> OVER CARGO BAY (press H to drop)")

    def _apply_stow(self) -> None:
        fk = self._kin.forward_kinematics(self._kin.stowed_pose)
        self._tcp_x, self._tcp_y, self._tcp_z, self._tcp_pitch = fk.x, fk.y, fk.z, fk.pitch
        self._grip_pos = self._gripper.stowed_position
        self._send_preset(0)
        self._print_status("Preset -> STOWED")

    def _trigger_auto_pick(self) -> None:
        if not self._pick_client.server_is_ready():
            self._print_status("[PickAndStow] Action server not ready")
            return
        # Stop base before autonomous pick
        self._vx = self._vy = self._wz = 0.0
        self._publish_base_twist()

        goal = PickAndStow.Goal()
        if self._nearest_target is not None and self._nearest_target.confidence >= 0.5:
            goal.target_pose = self._nearest_target.target_pose
            goal.object_class = self._nearest_target.object_class or "sample"
            goal.estimated_diameter_m = float(self._nearest_target.estimated_diameter_m)
            p = goal.target_pose.pose.position
            label = f"Auto-locked {goal.object_class} ({p.x:+.3f},{p.y:+.3f},{p.z:+.3f})"
        else:
            goal.target_pose = PoseStamped()
            goal.target_pose.header.frame_id = "base_link"
            goal.target_pose.pose.position.x = self._tcp_x
            goal.target_pose.pose.position.y = self._tcp_y
            goal.target_pose.pose.position.z = self._tcp_z
            goal.target_pose.pose.orientation.w = 1.0
            goal.object_class = "sample"
            goal.estimated_diameter_m = 0.045
            label = f"Pick at TCP ({self._tcp_x:+.3f},{self._tcp_y:+.3f},{self._tcp_z:+.3f})"
        goal.return_home_after_stow = True

        self._pick_client.send_goal_async(goal)
        self._print_status(label)

    def _print_status(self, note: str = "") -> None:
        ap_mm = self._gripper.aperture_diameter(self._grip_pos) * 1000.0
        line = (
            f"\rTCP=({self._tcp_x:+.3f},{self._tcp_y:+.3f},{self._tcp_z:+.3f})m "
            f"pitch={math.degrees(self._tcp_pitch):+5.1f}deg "
            f"jaw={ap_mm:4.0f}mm | "
            f"Base=({self._vx:+.2f},{self._vy:+.2f},{self._wz:+.2f}) | {note:<38}"
        )
        sys.stdout.write(line)
        sys.stdout.flush()

    def handle_key(self, key: str) -> bool:
        if key == "\x03":
            return False
        k = key.lower()

        # Base drive
        if k == "w":
            self._vx, self._vy, self._wz = self._lin_speed, 0.0, 0.0
            self._publish_base_twist()
            self._print_status("Drive FWD")
        elif k == "s":
            self._vx, self._vy, self._wz = -self._lin_speed, 0.0, 0.0
            self._publish_base_twist()
            self._print_status("Drive REV")
        elif k == "a":
            self._vx, self._vy, self._wz = 0.0, self._lin_speed, 0.0
            self._publish_base_twist()
            self._print_status("Strafe LEFT")
        elif k == "d":
            self._vx, self._vy, self._wz = 0.0, -self._lin_speed, 0.0
            self._publish_base_twist()
            self._print_status("Strafe RIGHT")
        elif k == "q":
            self._vx, self._vy, self._wz = 0.0, 0.0, self._ang_speed
            self._publish_base_twist()
            self._print_status("Turn CCW")
        elif k == "e":
            self._vx, self._vy, self._wz = 0.0, 0.0, -self._ang_speed
            self._publish_base_twist()
            self._print_status("Turn CW")
        elif k == " ":
            self._vx = self._vy = self._wz = 0.0
            self._publish_base_twist()
            self._print_status("Base STOP")
        elif k in ("1", "2", "3", "4"):
            self._request_gait(int(k) - 1)

        # Crane Cartesian jog
        elif k == "i":
            self._try_jog(dx=+self._step_xyz)
        elif k == "k":
            self._try_jog(dx=-self._step_xyz)
        elif k == "j":
            self._try_jog(dy=+self._step_xyz)
        elif k == "l":
            self._try_jog(dy=-self._step_xyz)
        elif k == "r":
            self._try_jog(dz=+self._step_xyz)
        elif k == "f":
            self._try_jog(dz=-self._step_xyz)
        elif k == "u":
            self._try_jog(dpitch=+self._step_pitch)
        elif k == "o":
            self._try_jog(dpitch=-self._step_pitch)

        # Gripper controls
        elif k == "g":
            self._grip_pos = self._gripper.proximal_upper
            self._send_cartesian()
            self._print_status("Gripper -> GRAB (closed)")
        elif k == "h":
            self._grip_pos = self._gripper.proximal_lower
            self._send_cartesian()
            self._print_status("Gripper -> RELEASE (open wide)")
        elif k == "[":
            self._grip_pos = max(self._gripper.proximal_lower, self._grip_pos - 0.10)
            self._send_cartesian()
            self._print_status("Gripper -> nudge open")
        elif k == "]":
            self._grip_pos = min(self._gripper.proximal_upper, self._grip_pos + 0.10)
            self._send_cartesian()
            self._print_status("Gripper -> nudge close")

        # Presets & auto PickAndStow
        elif k == "t":
            self._apply_ready_hover()
        elif k == "b":
            self._apply_cargo_bay()
        elif k == "x":
            self._apply_stow()
        elif k == "p":
            self._trigger_auto_pick()

        return True


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = CraneTeleopNode()

    try:
        print(HELP_BANNER, flush=True)
        if not sys.stdin.isatty():
            node.get_logger().warn("No interactive TTY detected; spinning idle.")
            rclpy.spin(node)
        else:
            fd = sys.stdin.fileno()
            old_settings = termios.tcgetattr(fd)
            try:
                tty.setcbreak(fd)
                node._print_status("Ready")
                while rclpy.ok():
                    rclpy.spin_once(node, timeout_sec=0.04)
                    ready, _, _ = select.select([sys.stdin], [], [], 0.0)
                    if ready:
                        ch = sys.stdin.read(1)
                        if not node.handle_key(ch):
                            break
            finally:
                termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
                sys.stdout.write("\n")
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        node._vx = node._vy = node._wz = 0.0
        node._publish_base_twist()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
