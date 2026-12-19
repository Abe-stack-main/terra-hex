"""Launch TERRA-HEX kinematic gait simulation in RViz 2.

Examples:
  # Interactive mode (drive via /cmd_vel or `ros2 run terra_locomotion gait_teleop`)
  ros2 launch terra_locomotion rviz_gait_sim.launch.py

  # Autonomous looping showcase (Tripod -> Ripple -> Yaw -> Wave)
  ros2 launch terra_locomotion rviz_gait_sim.launch.py demo_mode:=true
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    desc_share = Path(get_package_share_directory("terra_description"))
    loco_share = Path(get_package_share_directory("terra_locomotion"))

    default_config = desc_share / "config" / "dimensions_05m.yaml"
    default_params = loco_share / "config" / "locomotion_params.yaml"
    default_rviz = loco_share / "rviz" / "locomotion.rviz"

    config_file_arg = DeclareLaunchArgument(
        "config_file",
        default_value=str(default_config),
        description="Path to scale-invariant robot dimensions YAML file.",
    )
    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=str(default_params),
        description="Path to locomotion_node ROS 2 parameter YAML file.",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Launch RViz 2 visualization window.",
    )
    demo_mode_arg = DeclareLaunchArgument(
        "demo_mode",
        default_value="false",
        description="Run scripted holonomic gait showcase loop automatically.",
    )
    default_gait_arg = DeclareLaunchArgument(
        "default_gait",
        default_value="TRIPOD",
        description="Initial gait mode (TRIPOD, RIPPLE, WAVE, STANCE).",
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

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )

    locomotion_node = Node(
        package="terra_locomotion",
        executable="locomotion_node",
        name="terra_locomotion_node",
        output="screen",
        parameters=[
            LaunchConfiguration("params_file"),
            {
                "config_file": LaunchConfiguration("config_file"),
                "default_gait": LaunchConfiguration("default_gait"),
                "publish_joint_states": True,
                "publish_odom_tf": True,
                "publish_support_markers": True,
            },
        ],
    )

    envelope_markers = Node(
        package="terra_description",
        executable="envelope_marker_node.py",
        output="screen",
        parameters=[{"config_file": LaunchConfiguration("config_file")}],
    )

    demo_teleop = Node(
        package="terra_locomotion",
        executable="gait_teleop",
        name="terra_gait_teleop",
        condition=IfCondition(LaunchConfiguration("demo_mode")),
        output="screen",
        parameters=[{"demo_mode": True}],
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        arguments=["-d", str(default_rviz)],
        output="screen",
    )

    return LaunchDescription([
        config_file_arg,
        params_file_arg,
        use_rviz_arg,
        demo_mode_arg,
        default_gait_arg,
        robot_state_publisher,
        locomotion_node,
        envelope_markers,
        demo_teleop,
        rviz2,
    ])
