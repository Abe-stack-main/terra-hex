"""End-to-end ROS 2 test for unified CraneTeleopNode + TerraManipulationNode manual control."""

from __future__ import annotations

import pytest
import rclpy
from std_msgs.msg import Float64MultiArray

from terra_manipulation.crane_teleop_node import CraneTeleopNode
from terra_manipulation.manipulation_node import TerraManipulationNode


def test_crane_teleop_keys_drive_manipulation_node_without_error() -> None:
    if not rclpy.ok():
        rclpy.init(args=None)

    manip = TerraManipulationNode()
    teleop = CraneTeleopNode()
    crane_cmds: list[list[float]] = []
    probe = rclpy.create_node("crane_teleop_e2e_probe")
    probe.create_subscription(
        Float64MultiArray,
        "/terra/crane_joint_commands",
        lambda m: crane_cmds.append(list(m.data)),
        10,
    )

    def spin_all(iters: int = 12) -> None:
        for _ in range(iters):
            rclpy.spin_once(teleop, timeout_sec=0.01)
            rclpy.spin_once(manip, timeout_sec=0.01)
            rclpy.spin_once(probe, timeout_sec=0.01)

    try:
        spin_all(8)
        initial_cmd = crane_cmds[-1]
        assert len(initial_cmd) == 5

        # Unfold to READY hover (T), jog all axes (I/K/J/L/R/F/U/O), grab/release (G/H/[/]),
        # swing to rear cargo bay (B), stow (X), and test base keys (W/S/A/D/Q/E/Space/1-4)
        for key in ("t", "i", "j", "f", "g", "r", "k", "l", "u", "o", "[", "]", "b", "h", "x",
                    "w", "a", "s", "d", "q", "e", " ", "1", "2", "3", "4"):
            assert teleop.handle_key(key) is True
            spin_all(5)

        # Verify READY hover + GRAB genuinely moves crane and gripper joints in manipulation_node
        teleop.handle_key("t")
        for _ in range(40):
            manip._control_loop()
            spin_all(1)
        ready_cmd = crane_cmds[-1]
        assert ready_cmd[1] != pytest.approx(initial_cmd[1], abs=0.05)  # boom moved from stowed
        assert ready_cmd[4] == pytest.approx(teleop._gripper.proximal_lower, abs=0.05)  # claw opened

        teleop.handle_key("g")
        for _ in range(40):
            manip._control_loop()
            spin_all(1)
        grab_cmd = crane_cmds[-1]
        assert grab_cmd[4] == pytest.approx(teleop._gripper.proximal_upper, abs=0.05)  # claw closed

        teleop.handle_key("b")
        for _ in range(140):
            manip._control_loop()
            spin_all(1)
        bay_cmd = crane_cmds[-1]
        assert abs(bay_cmd[0]) > 2.9  # turret swung aft over rear cargo bay
    finally:
        probe.destroy_node()
        teleop.destroy_node()
        manip.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
