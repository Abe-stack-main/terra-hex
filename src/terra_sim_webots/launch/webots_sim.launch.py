"""Launch TERRA-HEX in the Webots R2025a outdoor proving ground with ROS 2 Jazzy."""

from __future__ import annotations

import os
import subprocess

from ament_index_python.packages import get_package_share_directory
import launch
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _detect_wsl_windows_host_ip() -> str:
    """Return the Windows host gateway IP from `ip route` (avoids WSL2 dnsTunneling 10.255.255.254)."""
    override = os.environ.get("WEBOTS_HOST_IP", "").strip()
    if override:
        return override
    try:
        out = subprocess.check_output(["ip", "route"], text=True)
        for line in out.splitlines():
            parts = line.split()
            if len(parts) >= 3 and parts[0] == "default" and parts[1] == "via":
                return parts[2]
    except Exception:
        pass
    return "127.0.0.1"


def generate_launch_description() -> LaunchDescription:
    try:
        from webots_ros2_driver import utils as webots_utils
        from webots_ros2_driver.webots_controller import WebotsController
        from webots_ros2_driver.webots_launcher import WebotsLauncher
    except ImportError as exc:
        raise ImportError(
            "webots_ros2_driver is not installed. Run "
            "'sudo apt update && sudo apt install -y ros-jazzy-webots-ros2' in Ubuntu 24.04."
        ) from exc

    # Work around upstream webots_ros2 WSL2 bug where /etc/resolv.conf reports
    # WSL2's internal DNS proxy (10.255.255.254 / 127.0.0.53) instead of the Windows host IP.
    if webots_utils.is_wsl():
        detected = webots_utils.get_wsl_ip_address()
        if os.environ.get("WEBOTS_HOST_IP") or detected in (None, "", "10.255.255.254", "127.0.0.53"):
            host_ip = _detect_wsl_windows_host_ip()
            print(
                f"[terra_sim_webots] WSL2 TCP bridge: overriding resolv.conf IP '{detected}' -> '{host_ip}'",
                flush=True,
            )
            webots_utils.get_wsl_ip_address = lambda _ip=host_ip: _ip

    sim_share = get_package_share_directory("terra_sim_webots")
    desc_share = get_package_share_directory("terra_description")
    loco_share = get_package_share_directory("terra_locomotion")
    manip_share = get_package_share_directory("terra_manipulation")

    world_arg = DeclareLaunchArgument(
        "world",
        default_value="terra_proving_ground.wbt",
        description="Webots world file inside terra_sim_webots/worlds/",
    )
    mode_arg = DeclareLaunchArgument(
        "mode",
        default_value="realtime",
        description="Webots simulation speed mode: realtime or fast",
    )
    gui_arg = DeclareLaunchArgument(
        "gui",
        default_value="true",
        description="Render Webots 3D GUI (set false for headless automated verification)",
    )
    launch_controllers_arg = DeclareLaunchArgument(
        "launch_controllers",
        default_value="true",
        description="Launch terra_locomotion and terra_manipulation nodes alongside Webots",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="false",
        description="Launch RViz 2 alongside Webots to visualize TF, LiDAR, and markers",
    )
    config_file_arg = DeclareLaunchArgument(
        "config_file",
        default_value=os.path.join(desc_share, "config", "dimensions_05m.yaml"),
        description="Path to scale-invariant TERRA-HEX dimensions YAML",
    )

    world = LaunchConfiguration("world")
    mode = LaunchConfiguration("mode")
    gui = LaunchConfiguration("gui")
    launch_controllers = LaunchConfiguration("launch_controllers")
    use_rviz = LaunchConfiguration("use_rviz")
    config_file = LaunchConfiguration("config_file")

    # 1. Webots simulator + ROS 2 Supervisor (publishes /clock for use_sim_time)
    webots = WebotsLauncher(
        world=PathJoinSubstitution([sim_share, "worlds", world]),
        mode=mode,
        gui=gui,
        ros2_supervisor=True,
    )

    # 2. External Webots controller node loading TerraWebotsDriver plugin
    webots_urdf = os.path.join(sim_share, "resource", "terra_hex_webots.urdf")
    terra_driver = WebotsController(
        robot_name="terra_hex",
        parameters=[
            {"robot_description": webots_urdf},
            {"use_sim_time": True},
        ],
        respawn=True,
    )

    # 3. Robot State Publisher (uses the full parameterized URDF/Xacro model)
    xacro_path = os.path.join(desc_share, "urdf", "terra_hex.urdf.xacro")
    robot_description = ParameterValue(
        Command(["xacro ", xacro_path, " config_file:=", config_file]),
        value_type=str,
    )
    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": True,
            }
        ],
    )

    # 4. Decoupled Locomotion Controller (joint states owned exclusively by Webots driver)
    loco_params = os.path.join(loco_share, "config", "locomotion_params.yaml")
    locomotion_node = Node(
        package="terra_locomotion",
        executable="locomotion_node",
        name="terra_locomotion_node",
        output="screen",
        condition=IfCondition(launch_controllers),
        parameters=[
            loco_params,
            {
                "config_file": config_file,
                "use_sim_time": True,
                "publish_joint_states": False,
                "publish_odom_tf": True,
            },
        ],
    )

    # 5. Decoupled Manipulation Controller (joint states owned exclusively by Webots driver)
    manip_params = os.path.join(manip_share, "config", "manipulation_params.yaml")
    manipulation_node = Node(
        package="terra_manipulation",
        executable="manipulation_node",
        name="terra_manipulation_node",
        output="screen",
        condition=IfCondition(launch_controllers),
        parameters=[
            manip_params,
            {
                "config_file": config_file,
                "use_sim_time": True,
                "publish_joint_states": False,
                "publish_leg_joint_states": False,
                "simulate_contact": True,
            },
        ],
    )

    # 6. Optional RViz 2 mirror for LiDAR, TF tree, support polygon & crane markers
    rviz_cfg = os.path.join(sim_share, "rviz", "webots_sim.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(use_rviz),
        arguments=["-d", rviz_cfg],
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription(
        [
            world_arg,
            mode_arg,
            gui_arg,
            launch_controllers_arg,
            use_rviz_arg,
            config_file_arg,
            webots,
            webots._supervisor,
            terra_driver,
            rsp_node,
            locomotion_node,
            manipulation_node,
            rviz_node,
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=webots,
                    on_exit=[launch.actions.EmitEvent(event=launch.events.Shutdown())],
                )
            ),
        ]
    )
