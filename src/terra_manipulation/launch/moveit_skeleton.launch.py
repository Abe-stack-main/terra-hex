"""MoveIt 2 move_group launch skeleton for TERRA-HEX 4-DoF crane arm.

Requires ``ros-jazzy-moveit`` (``moveit_ros_move_group``) when launched on the
target robot or full simulation workstation. All SRDF and planning YAMLs live in
``terra_manipulation/config/moveit/`` and are validated by Gate 3 tests.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import yaml


def _load_yaml(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def generate_launch_description() -> LaunchDescription:
    desc_share = Path(get_package_share_directory("terra_description"))
    manip_share = Path(get_package_share_directory("terra_manipulation"))
    moveit_dir = manip_share / "config" / "moveit"

    config_file_arg = DeclareLaunchArgument(
        "config_file",
        default_value=str(desc_share / "config" / "dimensions_05m.yaml"),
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

    srdf_text = (moveit_dir / "terra_hex.srdf").read_text(encoding="utf-8")
    kinematics_yaml = _load_yaml(moveit_dir / "kinematics.yaml")
    joint_limits_yaml = _load_yaml(moveit_dir / "joint_limits.yaml")
    controllers_yaml = _load_yaml(moveit_dir / "moveit_controllers.yaml")
    ompl_yaml = _load_yaml(moveit_dir / "ompl_planning.yaml")

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            {"robot_description": robot_description},
            {"robot_description_semantic": srdf_text},
            {"robot_description_kinematics": kinematics_yaml},
            {"robot_description_planning": joint_limits_yaml},
            controllers_yaml,
            ompl_yaml,
            {
                "publish_planning_scene": True,
                "publish_geometry_updates": True,
                "publish_state_updates": True,
                "publish_transforms_updates": True,
            },
        ],
    )

    return LaunchDescription([
        config_file_arg,
        move_group_node,
    ])
