"""Launch the complete rainy-road rover simulation with sensible defaults."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    common_launch = PathJoinSubstitution([
        FindPackageShare('research_bringup'), 'launch', 'sim.launch.py'
    ])
    configurable_arguments = {
        'headless': 'false',
        'dashboard': 'true',
        'dashboard_port': '8080',
        'speed_limit_kmh': '100',
        'left_friction': '1.0',
        'right_friction': '1.0',
        'left_slip': '0.02',
        'right_slip': '0.02',
        'use_ros2_control': 'false',
    }
    declared_arguments = [
        DeclareLaunchArgument(
            name, default_value=default,
            description=f'Override the {name} setting for the rainy-road simulation.',
        )
        for name, default in configurable_arguments.items()
    ]
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(common_launch),
        launch_arguments={
            'world': 'rainy_road.sdf',
            **{name: LaunchConfiguration(name)
               for name in configurable_arguments},
        }.items(),
    )
    return LaunchDescription([*declared_arguments, simulation])
