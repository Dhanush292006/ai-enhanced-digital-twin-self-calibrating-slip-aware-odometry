"""Launch the wet mountain forest with a route overview startup camera."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    shared_launch = PathJoinSubstitution([
        FindPackageShare('research_bringup'), 'launch', 'sim.launch.py'
    ])
    defaults = {
        'headless': 'false',
        'dashboard': 'true',
        'dashboard_port': '8080',
        'start_camera': 'true',
        'camera_x': '-40.0',
        'camera_y': '-55.0',
        'camera_z': '40.0',
        'camera_qx': '-0.078545',
        'camera_qy': '0.201924',
        'camera_qz': '0.353912',
        'camera_qw': '0.909837',
        'spawn_x': '0.0',
        'spawn_y': '0.0',
        'spawn_z': '0.0',
        'speed_limit_kmh': '100',
        'left_friction': '1.0',
        'right_friction': '1.0',
        'left_slip': '0.02',
        'right_slip': '0.02',
        'use_ros2_control': 'false',
    }
    declared = [
        DeclareLaunchArgument(
            name, default_value=value,
            description=f'Override the {name} setting for the wet mountain forest.',
        )
        for name, value in defaults.items()
    ]
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(shared_launch),
        launch_arguments={
            'world': 'wet_mountain_forest.sdf',
            # A mountain-and-trail overview starts here; override camera_* for another view
            # or set start_camera:=false to keep Gazebo's default placement.
            **{name: LaunchConfiguration(name) for name in defaults},
        }.items(),
    )
    return LaunchDescription([*declared, simulation])
