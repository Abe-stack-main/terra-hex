"""Launch TERRA-HEX in RViz 2 with joint_state_publisher_gui and 0.50 m envelope markers."""

from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _load_default_joint_zeros(config_path: Path) -> dict[str, float]:
    """Read nominal stance and stowed crane pose from the YAML config (zero magic numbers)."""
    with config_path.open("r", encoding="utf-8") as fh:
        cfg = yaml.safe_load(fh)

    stance = cfg["legs"]["nominal_stance"]
    stowed = cfg["crane"]["stowed_pose"]
    zeros: dict[str, float] = {}
    for leg in ("fl", "ml", "rl", "fr", "mr", "rr"):
        zeros[f"{leg}_coxa_joint"] = float(stance["coxa"])
        zeros[f"{leg}_femur_joint"] = float(stance["femur"])
        zeros[f"{leg}_tibia_joint"] = float(stance["tibia"])

    zeros["crane_base_yaw_joint"] = float(stowed["base_yaw"])
    zeros["crane_boom_pitch_joint"] = float(stowed["boom_pitch"])
    zeros["crane_stick_pitch_joint"] = float(stowed["stick_pitch"])
    zeros["crane_wrist_pitch_joint"] = float(stowed["wrist_pitch"])
    zeros["gripper_finger_1_proximal_joint"] = float(cfg["gripper"]["stowed_position"])
    return zeros


def generate_launch_description() -> LaunchDescription:
    pkg_share = Path(get_package_share_directory("terra_description"))
    default_config = pkg_share / "config" / "dimensions_05m.yaml"
    default_rviz = pkg_share / "rviz" / "terra_hex.rviz"

    use_gui_arg = DeclareLaunchArgument(
        "use_gui",
        default_value="true",
        description="Launch joint_state_publisher_gui (false uses headless joint_state_publisher).",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Launch RViz 2 visualization window.",
    )
    config_file_arg = DeclareLaunchArgument(
        "config_file",
        default_value=str(default_config),
        description="Path to scale-invariant robot dimensions YAML file.",
    )

    xacro_file = PathJoinSubstitution(
        [FindPackageShare("terra_description"), "urdf", "terra_hex.urdf.xacro"]
    )
    robot_description = ParameterValue(
        Command([
            FindExecutable(name="xacro"),
            " ",
            xacro_file,
            " config_file:=",
            LaunchConfiguration("config_file"),
        ]),
        value_type=str,
    )

    default_zeros = _load_default_joint_zeros(default_config)

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )

    jsp_gui = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        condition=IfCondition(LaunchConfiguration("use_gui")),
        parameters=[{"zeros": default_zeros}],
    )

    jsp_headless = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        condition=UnlessCondition(LaunchConfiguration("use_gui")),
        parameters=[{"zeros": default_zeros}],
    )

    envelope_markers = Node(
        package="terra_description",
        executable="envelope_marker_node.py",
        output="screen",
        parameters=[{"config_file": LaunchConfiguration("config_file")}],
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        arguments=["-d", str(default_rviz)],
        output="screen",
    )

    return LaunchDescription([
        use_gui_arg,
        use_rviz_arg,
        config_file_arg,
        robot_state_publisher,
        jsp_gui,
        jsp_headless,
        envelope_markers,
        rviz2,
    ])
