import os
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _build_robot_state_publisher(context):
    pkg_share = get_package_share_directory("balancing_description")
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_xacro_arg = LaunchConfiguration("use_xacro").perform(context).lower()
    use_cad_mesh = LaunchConfiguration("use_cad_mesh").perform(context)
    use_sim = LaunchConfiguration("use_sim").perform(context)

    xacro_bin = shutil.which("xacro")
    if use_xacro_arg == "true":
        should_use_xacro = True
    elif use_xacro_arg == "false":
        should_use_xacro = False
    else:
        should_use_xacro = xacro_bin is not None

    if should_use_xacro:
        xacro_file = os.path.join(pkg_share, "urdf", "balancing.urdf.xacro")
        robot_description = ParameterValue(
            Command([
                xacro_bin or "xacro",
                " ",
                xacro_file,
                " use_cad_mesh:=",
                use_cad_mesh,
                " use_sim:=",
                use_sim,
            ]),
            value_type=str,
        )
    else:
        static_urdf = os.path.join(pkg_share, "urdf", "balancing_static.urdf")
        with open(static_urdf, "r", encoding="utf-8") as f:
            robot_description = f.read()

    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "robot_description": robot_description,
                }
            ],
        )
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory("balancing_description")
    rviz_config = os.path.join(pkg_share, "rviz", "view_robot.rviz")

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="Use simulation clock if true.",
        ),
        DeclareLaunchArgument(
            "use_xacro",
            default_value="auto",
            description="Expand xacro ('auto', 'true', or 'false' to use balancing_static.urdf).",
        ),
        DeclareLaunchArgument(
            "use_cad_mesh",
            default_value="false",
            description="Use SolidWorks CAD export (urdf/cad/balancing_cad.urdf.xacro).",
        ),
        DeclareLaunchArgument(
            "use_sim",
            default_value="true",
            description="Include Gazebo Harmonic sensor/drive plugins.",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="false",
            description="Start RViz2 alongside robot_state_publisher.",
        ),
        OpaqueFunction(function=_build_robot_state_publisher),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],
            parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
            condition=IfCondition(LaunchConfiguration("rviz")),
            output="screen",
        ),
    ])
