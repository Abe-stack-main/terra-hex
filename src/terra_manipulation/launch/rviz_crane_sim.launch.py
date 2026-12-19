"""Launch TERRA-HEX 4-DoF crane & 3-finger gripper manipulation simulation in RViz 2.

Examples:
  # Interactive mode (send goals via CLI or `ros2 run terra_manipulation pick_demo`)
  ros2 launch terra_manipulation rviz_crane_sim.launch.py

  # Autonomous 3-object pick-and-stow showcase in RViz 2
  ros2 launch terra_manipulation rviz_crane_sim.launch.py demo_mode:=true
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
    manip_share = Path(get_package_share_directory("terra_manipulation"))

    default_config = desc_share / "config" / "dimensions_05m.yaml"
    default_params = manip_share / "config" / "manipulation_params.yaml"
    default_rviz = manip_share / "rviz" / "manipulation.rviz"

    config_file_arg = DeclareLaunchArgument(
        "config_file",
        default_value=str(default_config),
        description="Path to scale-invariant robot dimensions YAML file.",
    )
    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=str(default_params),
        description="Path to manipulation_node ROS 2 parameter YAML file.",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Launch RViz 2 visualization window.",
    )
    demo_mode_arg = DeclareLaunchArgument(
        "demo_mode",
        default_value="false",
        description="Automatically run multi-object PickAndStow showcase.",
    )
    loop_demo_arg = DeclareLaunchArgument(
        "loop_demo",
        default_value="false",
        description="Repeat demo PickAndStow cycles continuously.",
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

    manipulation_node = Node(
        package="terra_manipulation",
        executable="manipulation_node",
        name="terra_manipulation_node",
        output="screen",
        parameters=[
            LaunchConfiguration("params_file"),
            {
                "config_file": LaunchConfiguration("config_file"),
                "publish_joint_states": True,
                "publish_leg_joint_states": True,
                "publish_markers": True,
            },
        ],
    )

    envelope_markers = Node(
        package="terra_description",
        executable="envelope_marker_node.py",
        output="screen",
        parameters=[{"config_file": LaunchConfiguration("config_file")}],
    )

    demo_client = Node(
        package="terra_manipulation",
        executable="pick_demo",
        name="terra_pick_demo",
        condition=IfCondition(LaunchConfiguration("demo_mode")),
        output="screen",
        parameters=[
            {
                "config_file": LaunchConfiguration("config_file"),
                "loop": LaunchConfiguration("loop_demo"),
            }
        ],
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
        loop_demo_arg,
        robot_state_publisher,
        manipulation_node,
        envelope_markers,
        demo_client,
        rviz2,
    ])
