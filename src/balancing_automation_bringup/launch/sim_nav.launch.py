import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc_pkg = get_package_share_directory("balancing_description")
    sim_pkg = get_package_share_directory("balancing_sim")
    nav_pkg = get_package_share_directory("balancing_navigation")

    rviz_config = os.path.join(desc_pkg, "rviz", "view_robot.rviz")

    use_cad_mesh = LaunchConfiguration("use_cad_mesh")
    headless = LaunchConfiguration("headless")
    software_rendering = LaunchConfiguration("software_rendering")
    rviz = LaunchConfiguration("rviz")

    sim_launch = GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(sim_pkg, "launch", "sim.launch.py")
                ),
                launch_arguments={
                    "use_cad_mesh": use_cad_mesh,
                    "headless": headless,
                    "software_rendering": software_rendering,
                }.items(),
            )
        ],
    )

    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_pkg, "launch", "navigation.launch.py")
        ),
        launch_arguments={
            "use_sim_time": "true",
            "slam": "true",
            "cloud_topic": "/livox/lidar/points",
            "publish_stamped_cmd_vel": "false",
        }.items(),
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(rviz),
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_cad_mesh",
            default_value="false",
            description="Use SolidWorks CAD export in URDF.",
        ),
        DeclareLaunchArgument(
            "headless",
            default_value="false",
            description="Run Gazebo Harmonic without GUI (-s).",
        ),
        DeclareLaunchArgument(
            "software_rendering",
            default_value="true",
            description="Force Mesa llvmpipe software rendering for gpu_lidar (fixes VMware SVGA3D).",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="false",
            description="Launch RViz2 with view_robot.rviz.",
        ),
        sim_launch,
        nav_launch,
        rviz_node,
    ])
