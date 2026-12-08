import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_pkg = get_package_share_directory("balancing_navigation")
    nav2_bringup_pkg = get_package_share_directory("nav2_bringup")
    slam_toolbox_pkg = get_package_share_directory("slam_toolbox")

    p2l_params = os.path.join(nav_pkg, "config", "pointcloud_to_laserscan.yaml")
    slam_params = os.path.join(nav_pkg, "config", "slam_toolbox_params.yaml")
    nav2_params = os.path.join(nav_pkg, "config", "nav2_params.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    slam = LaunchConfiguration("slam")
    cloud_topic = LaunchConfiguration("cloud_topic")
    publish_stamped_cmd_vel = LaunchConfiguration("publish_stamped_cmd_vel")
    stamped_cmd_vel_topic = LaunchConfiguration("stamped_cmd_vel_topic")

    pointcloud_to_laserscan_node = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        parameters=[p2l_params, {"use_sim_time": use_sim_time}],
        remappings=[
            ("cloud_in", cloud_topic),
            ("scan", "/scan"),
        ],
        output="screen",
    )

    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_pkg, "launch", "online_async_launch.py")
        ),
        condition=IfCondition(slam),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "slam_params_file": slam_params,
        }.items(),
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_pkg, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "params_file": nav2_params,
        }.items(),
    )

    twist_stamper_node = Node(
        package="twist_stamper",
        executable="twist_stamper",
        name="autonomous_twist_stamper",
        condition=IfCondition(publish_stamped_cmd_vel),
        parameters=[
            {
                # balancing's ManualCommandGuard requires frame_id="base_link".
                "frame_id": "base_link",
                "use_sim_time": use_sim_time,
            }
        ],
        remappings=[
            ("cmd_vel_in", "/cmd_vel"),
            ("cmd_vel_out", stamped_cmd_vel_topic),
        ],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="Use simulation clock if true.",
        ),
        DeclareLaunchArgument(
            "slam",
            default_value="true",
            description="Run slam_toolbox online_async mapping.",
        ),
        DeclareLaunchArgument(
            "cloud_topic",
            default_value="/livox/lidar/points",
            description="Input PointCloud2 topic from Mid-360 (sim or real).",
        ),
        DeclareLaunchArgument(
            "publish_stamped_cmd_vel",
            default_value="false",
            description="Convert Nav2 /cmd_vel (Twist) to TwistStamped for balancing twist_mux.",
        ),
        DeclareLaunchArgument(
            "stamped_cmd_vel_topic",
            default_value="/autonomous/cmd_vel",
            description="Output TwistStamped topic name when publish_stamped_cmd_vel is true.",
        ),
        pointcloud_to_laserscan_node,
        slam_toolbox_launch,
        nav2_launch,
        twist_stamper_node,
    ])
