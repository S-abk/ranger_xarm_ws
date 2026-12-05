from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    can_device = LaunchConfiguration('can_device')
    update_rate = LaunchConfiguration('update_rate')
    use_xarm = LaunchConfiguration('use_xarm')
    enable_deadman = LaunchConfiguration('enable_deadman')
    deadman_timeout = LaunchConfiguration('deadman_timeout')
    max_linear_x = LaunchConfiguration('max_linear_x')
    max_linear_y = LaunchConfiguration('max_linear_y')
    max_angular_z = LaunchConfiguration('max_angular_z')

    xacro_file = PathJoinSubstitution([
        FindPackageShare('ranger_xarm_description'), 'urdf', 'ranger_xarm.urdf.xacro'
    ])
    # The driver below (or with publish_odom_tf:=false the filter) publishes
    # odom -> base_footprint, so the base is never welded to world here: the
    # description is rooted at base_footprint.
    # base_footprint -> base_link is a fixed joint of the description, published
    # by robot_state_publisher; there is no second publisher of it.
    # Base only. For arm and base together use ranger_xarm_sensors robot.launch.py:
    # running this beside real_execution.launch.py starts two robot_state_publishers.
    robot_description_content = Command([
        'xacro ', xacro_file,
        ' use_xarm:=', use_xarm,
        ' use_static_geometry:=true',
        ' use_static_collision:=true',
        ' use_laptop_collision:=true',
        ' laptop_open_angle_deg:=90.0',
        ' fix_base_to_world:=false',
    ])
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)
    }

    ranger_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('ranger_xarm_bringup'), 'launch', 'ranger_driver.launch.py'
        ])),
        launch_arguments={
            'can_device': can_device,
            'update_rate': update_rate,
            # false hands odom -> base_footprint to the filter
            # (ekf_odom_imu.launch.py), which must then be started.
            'publish_odom_tf': LaunchConfiguration('publish_odom_tf'),
            'arc_steering_inner_angle': LaunchConfiguration('arc_steering_inner_angle'),
            'odom_frame': 'odom',
            'base_frame': 'base_footprint',
            'odom_topic': 'odom',
        }.items(),
    )

    deadman = Node(
        package='ranger_xarm_bringup',
        executable='cmd_vel_deadman.py',
        name='ranger_cmd_vel_deadman',
        output='screen',
        condition=IfCondition(enable_deadman),
        parameters=[{
            'input_topic': '/cmd_vel_remote',
            'output_topic': '/cmd_vel',
            'timeout_sec': ParameterValue(deadman_timeout, value_type=float),
            'publish_rate_hz': 50.0,
            'max_linear_x': ParameterValue(max_linear_x, value_type=float),
            'max_linear_y': ParameterValue(max_linear_y, value_type=float),
            'max_angular_z': ParameterValue(max_angular_z, value_type=float),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('can_device', default_value='can0'),
        DeclareLaunchArgument('update_rate', default_value='50'),
        DeclareLaunchArgument(
            'publish_odom_tf', default_value='true',
            description='The driver publishes odom -> base_footprint. Set false only with the '
                        'filter (ekf_odom_imu.launch.py) running, which then owns it.'),
        DeclareLaunchArgument(
            'arc_steering_inner_angle', default_value='true',
            description='Arcs at the commanded radius (true) or as the base driver sent them '
                        'before (false: about the radius plus half the track). See '
                        'ranger_driver.launch.py.'),
        DeclareLaunchArgument('use_xarm', default_value='false',
                              description='Base-only bringup defaults to no manipulator state.'),
        DeclareLaunchArgument('enable_deadman', default_value='true'),
        DeclareLaunchArgument('deadman_timeout', default_value='0.35'),
        DeclareLaunchArgument('max_linear_x', default_value='0.25'),
        DeclareLaunchArgument('max_linear_y', default_value='0.25'),
        DeclareLaunchArgument('max_angular_z', default_value='0.50'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[robot_description],
        ),
        ranger_driver,
        deadman,
    ])
