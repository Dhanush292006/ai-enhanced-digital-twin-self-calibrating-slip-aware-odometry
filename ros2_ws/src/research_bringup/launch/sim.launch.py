from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import (
    Command, EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_ros2_control = LaunchConfiguration('use_ros2_control')
    left_slip = LaunchConfiguration('left_slip')
    right_slip = LaunchConfiguration('right_slip')
    left_friction = LaunchConfiguration('left_friction')
    right_friction = LaunchConfiguration('right_friction')
    headless = LaunchConfiguration('headless')
    start_camera = LaunchConfiguration('start_camera')
    camera_x = LaunchConfiguration('camera_x')
    camera_y = LaunchConfiguration('camera_y')
    camera_z = LaunchConfiguration('camera_z')
    camera_qx = LaunchConfiguration('camera_qx')
    camera_qy = LaunchConfiguration('camera_qy')
    camera_qz = LaunchConfiguration('camera_qz')
    camera_qw = LaunchConfiguration('camera_qw')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_z = LaunchConfiguration('spawn_z')
    dashboard_enabled = LaunchConfiguration('dashboard')
    dashboard_port = LaunchConfiguration('dashboard_port')
    speed_limit_kmh = LaunchConfiguration('speed_limit_kmh')
    selected_world = LaunchConfiguration('world')
    world = PathJoinSubstitution([
        FindPackageShare('research_robot'), 'worlds', selected_world
    ])
    xacro_file = PathJoinSubstitution([
        FindPackageShare('research_robot'), 'urdf', 'research_rover.urdf.xacro'
    ])
    robot_description = Command([
        'xacro ', xacro_file,
        ' use_ros2_control:=', use_ros2_control,
        ' left_slip:=', left_slip,
        ' right_slip:=', right_slip,
        ' left_friction:=', left_friction,
        ' right_friction:=', right_friction,
    ])

    gz_resource_root = PathJoinSubstitution([
        FindPackageShare('research_robot'), '..'
    ])
    gz_resource_path = [
        gz_resource_root, ':',
        EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value=''),
    ]
    gz_headless = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-s', world],
        condition=IfCondition(headless), output='screen',
        additional_env={'GZ_SIM_RESOURCE_PATH': gz_resource_path},
    )
    gz_gui = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world],
        condition=UnlessCondition(headless), output='screen',
        additional_env={'GZ_SIM_RESOURCE_PATH': gz_resource_path},
    )
    camera_start_script = (
        'if [[ "$1" != "true" ]]; then exit 0; fi; '
        'camera_request="name: \\"user_camera\\", view_controller: \\"orbit\\", '
        'pose: {position: {x: $2, y: $3, z: $4}, '
        'orientation: {x: $5, y: $6, z: $7, w: $8}}, '
        'projection_type: \\"perspective\\""; '
        'for attempt in $(seq 1 30); do '
        'if gz service -l 2>/dev/null | grep -q "^/gui/move_to/pose$"; then '
        'sleep 4; '
        'gz topic -t /gui/track -m gz.msgs.CameraTrack -p "track_mode: NONE"; '
        f"gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera "
        '--reptype gz.msgs.Boolean --timeout 3000 --req "$camera_request"; '
        'exit $?; fi; sleep 1; done; exit 0'
    )
    camera_start_view = ExecuteProcess(
        cmd=['bash', '-lc', camera_start_script, 'bash', start_camera,
             camera_x, camera_y, camera_z,
             camera_qx, camera_qy, camera_qz, camera_qw],
        condition=UnlessCondition(headless), output='screen',
    )
    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )
    create = Node(
        package='ros_gz_sim', executable='create', name='spawn_research_rover',
        arguments=['-name', 'research_rover', '-topic', 'robot_description',
                   '-x', spawn_x, '-y', spawn_y, '-z', spawn_z],
        output='screen',
    )
    bridge_config = PathJoinSubstitution([
        FindPackageShare('research_bringup'), 'config', 'bridge.yaml'
    ])
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
        output='screen',
    )
    encoder_odometry = Node(
        package='research_estimation', executable='encoder_odometry', name='encoder_odometry',
        parameters=[{'wheel_radius': 0.05, 'wheel_separation': 0.30, 'use_sim_time': True}],
        output='screen',
    )
    fused_odometry = Node(
        package='research_estimation', executable='fused_odometry', name='fused_odometry',
        parameters=[{'wheel_radius': 0.05, 'wheel_separation': 0.30, 'use_sim_time': True}],
        output='screen',
    )
    ekf_odometry = Node(
        package='research_estimation', executable='ekf_odometry', name='ekf_odometry',
        parameters=[{'left_radius': 0.05, 'right_radius': 0.05,
                     'wheel_separation': 0.30, 'use_sim_time': True}],
        output='screen',
    )
    digital_twin = Node(
        package='research_estimation', executable='digital_twin', name='digital_twin',
        parameters=[{'left_radius': 0.05, 'right_radius': 0.05, 'wheel_separation': 0.30, 'use_sim_time': True}],
        output='screen',
    )
    calibration_decision_manager = Node(
        package='research_estimation', executable='calibration_decision_manager',
        name='calibration_decision_manager', parameters=[{'use_sim_time': True}],
        output='screen',
    )
    dashboard = Node(
        package='research_bringup', executable='experiment_dashboard',
        name='experiment_dashboard',
        parameters=[{'world': selected_world, 'port': dashboard_port,
                     'wheel_radius': 0.05,
                     'speed_limit_kmh': ParameterValue(speed_limit_kmh, value_type=float)}],
        condition=IfCondition(dashboard_enabled), output='screen',
    )
    visual_odometry = Node(
        package='research_estimation', executable='visual_odometry', name='visual_odometry',
        parameters=[{'max_depth_m': 15.0, 'min_inliers': 12,
                     'sync_tolerance_sec': 0.06, 'max_motion_speed_mps': 1.0,
                     'max_rotation_rate_radps': 2.5, 'translation_deadband_m': 0.002,
                     'rotation_deadband_rad': 0.001, 'use_sim_time': True}],
        output='screen',
    )
    motor_dynamics = Node(
        package='research_bringup', executable='motor_dynamics', name='motor_dynamics',
        parameters=[{'wheel_radius': 0.05, 'wheel_separation': 0.30,
                     'max_wheel_speed': 16.0, 'max_wheel_acceleration': 8.0,
                     'command_timeout': 0.5, 'use_sim_time': True}],
        condition=UnlessCondition(use_ros2_control), output='screen',
    )
    spawner_condition = IfCondition(use_ros2_control)
    joint_state_spawner = Node(
        package='controller_manager', executable='spawner', name='spawn_joint_state_broadcaster',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        condition=spawner_condition, output='screen',
    )
    diff_drive_spawner = Node(
        package='controller_manager', executable='spawner', name='spawn_diff_drive_controller',
        arguments=['diff_drive_controller', '--controller-manager', '/controller_manager'],
        condition=spawner_condition, output='screen',
    )
    return LaunchDescription([
        DeclareLaunchArgument('use_ros2_control', default_value='false', description='Requires ros-jazzy-gz-ros2-control and controller-manager.'),
        DeclareLaunchArgument('left_slip', default_value='0.0', description='Gazebo longitudinal slip compliance for the left wheel.'),
        DeclareLaunchArgument('right_slip', default_value='0.0', description='Gazebo longitudinal slip compliance for the right wheel.'),
        DeclareLaunchArgument('left_friction', default_value='10.0', description='Left wheel contact friction coefficient.'),
        DeclareLaunchArgument('right_friction', default_value='10.0', description='Right wheel contact friction coefficient.'),
        DeclareLaunchArgument('headless', default_value='false', description='Run Gazebo without its GUI when true.'),
        DeclareLaunchArgument('start_camera', default_value='true', description='Move the GUI camera to the configured startup pose after startup. Set false to keep Gazebo default camera placement.'),
        DeclareLaunchArgument('camera_x', default_value='-1.0', description='Startup GUI camera world x coordinate.'),
        DeclareLaunchArgument('camera_y', default_value='-1.5', description='Startup GUI camera world y coordinate.'),
        DeclareLaunchArgument('camera_z', default_value='0.9', description='Startup GUI camera world z coordinate.'),
        DeclareLaunchArgument('camera_qx', default_value='-0.096', description='Startup GUI camera orientation quaternion x.'),
        DeclareLaunchArgument('camera_qy', default_value='0.182', description='Startup GUI camera orientation quaternion y.'),
        DeclareLaunchArgument('camera_qz', default_value='0.463', description='Startup GUI camera orientation quaternion z.'),
        DeclareLaunchArgument('camera_qw', default_value='0.862', description='Startup GUI camera orientation quaternion w.'),
        DeclareLaunchArgument('spawn_x', default_value='0.0', description='Rover spawn x coordinate in the selected Gazebo world.'),
        DeclareLaunchArgument('spawn_y', default_value='0.0', description='Rover spawn y coordinate in the selected Gazebo world.'),
        DeclareLaunchArgument('spawn_z', default_value='0.0', description='Rover spawn z coordinate above the selected Gazebo world.'),
        DeclareLaunchArgument('dashboard', default_value='true', description='Start the local live web dashboard.'),
        DeclareLaunchArgument('dashboard_port', default_value='8080', description='Local dashboard HTTP port.'),
        DeclareLaunchArgument('speed_limit_kmh', default_value='100', description='Posted route speed limit shown on the dashboard, capped at 100 km/h; the rover stays within its model speed.'),
        DeclareLaunchArgument('world', default_value='mountain_terrain.sdf', description='World filename: mountain_terrain.sdf, wet_mountain_forest.sdf, rainy_road.sdf, smooth_terrain.sdf, terrain_comparison.sdf, research_lab.sdf, medium_friction.sdf, low_friction.sdf, or asymmetric_friction.sdf.'),
        gz_headless,
        gz_gui,
        camera_start_view,
        rsp,
        TimerAction(period=2.0, actions=[create, bridge, motor_dynamics]),
        TimerAction(period=4.0, actions=[encoder_odometry, fused_odometry, ekf_odometry, digital_twin, calibration_decision_manager, visual_odometry]),
        TimerAction(period=5.0, actions=[joint_state_spawner, diff_drive_spawner]),
        TimerAction(period=5.0, actions=[dashboard]),
    ])
