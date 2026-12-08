import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    desc_pkg = get_package_share_directory("balancing_description")
    nav_pkg = get_package_share_directory("balancing_navigation")
    bringup_pkg = get_package_share_directory("balancing_automation_bringup")

    mid360_config = os.path.join(bringup_pkg, "config", "mid360_real.yaml")

    use_cad_mesh = LaunchConfiguration("use_cad_mesh")
    cloud_topic = LaunchConfiguration("cloud_topic")
    stamped_cmd_vel_topic = LaunchConfiguration("stamped_cmd_vel_topic")

    description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_pkg, "launch", "description.launch.py")
        ),
        launch_arguments={
            "use_sim_time": "false",
            "use_cad_mesh": use_cad_mesh,
            "use_sim": "false",
            "rviz": "false",
        }.items(),
    )

    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_pkg, "launch", "navigation.launch.py")
        ),
        launch_arguments={
            "use_sim_time": "false",
            "slam": "true",
            "cloud_topic": cloud_topic,
            "publish_stamped_cmd_vel": "true",
            "stamped_cmd_vel_topic": stamped_cmd_vel_topic,
        }.items(),
    )

    # NOTE: Start livox_ros_driver2 (using config/mid360_real.yaml) and your chosen
    # 3D LIO/odometry node (e.g., FAST-LIO2 or Point-LIO publishing odom -> base_footprint)
    # alongside this launch file once installed on the robot/Pi.

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_cad_mesh",
            default_value="false",
            description="Use SolidWorks CAD export in URDF.",
        ),
        DeclareLaunchArgument(
            "cloud_topic",
            default_value="/livox/lidar",
            description="Input PointCloud2 topic from livox_ros_driver2.",
        ),
        DeclareLaunchArgument(
            "stamped_cmd_vel_topic",
            default_value="/autonomous/cmd_vel",
            description="TwistStamped output topic for balancing twist_mux.",
        ),
        LogInfo(
            msg=[
                "Starting balancing_automation real_bringup scaffold (Mid-360 config template: ",
                mid360_config,
                "). Ensure livox_ros_driver2, odometry (odom->base_footprint), and RMW_IMPLEMENTATION=rmw_zenoh_cpp are active.",
            ]
        ),
        description_launch,
        nav_launch,
    ])
