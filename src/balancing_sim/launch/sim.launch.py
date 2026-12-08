import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    desc_pkg = get_package_share_directory("balancing_description")
    sim_pkg = get_package_share_directory("balancing_sim")
    ros_gz_sim_pkg = get_package_share_directory("ros_gz_sim")

    default_world = os.path.join(sim_pkg, "worlds", "test_room.sdf")
    bridge_config = os.path.join(sim_pkg, "config", "gz_bridge.yaml")

    world = LaunchConfiguration("world")
    use_cad_mesh = LaunchConfiguration("use_cad_mesh")
    headless = LaunchConfiguration("headless")
    software_rendering = LaunchConfiguration("software_rendering")

    set_libgl_software = SetEnvironmentVariable(
        name="LIBGL_ALWAYS_SOFTWARE",
        value="1",
        condition=IfCondition(software_rendering),
    )
    set_gallium_llvmpipe = SetEnvironmentVariable(
        name="GALLIUM_DRIVER",
        value="llvmpipe",
        condition=IfCondition(software_rendering),
    )

    description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_pkg, "launch", "description.launch.py")
        ),
        launch_arguments={
            "use_sim_time": "true",
            "use_cad_mesh": use_cad_mesh,
            "use_sim": "true",
            "rviz": "false",
        }.items(),
    )

    gz_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_pkg, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": PythonExpression([
                "'-r -s ' + '", world, "' if '", headless, "'.lower() == 'true' else '-r ' + '", world, "'"
            ]),
        }.items(),
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name", "balancing",
            "-topic", "/robot_description",
            "-x", "0.0",
            "-y", "0.0",
            "-z", "0.05",
        ],
        output="screen",
    )

    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[
            {
                "config_file": bridge_config,
                "use_sim_time": True,
            }
        ],
        output="screen",
    )

    pointcloud_valid_filter = Node(
        package="balancing_sim",
        executable="pointcloud_valid_filter.py",
        name="pointcloud_valid_filter",
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "world",
            default_value=default_world,
            description="Path to Gazebo Harmonic SDF world file.",
        ),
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
        set_libgl_software,
        set_gallium_llvmpipe,
        description_launch,
        gz_sim_launch,
        spawn_robot,
        gz_bridge,
        pointcloud_valid_filter,
    ])
