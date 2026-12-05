from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    can_device = LaunchConfiguration('can_device')
    update_rate = LaunchConfiguration('update_rate')
    publish_odom_tf = LaunchConfiguration('publish_odom_tf')
    odom_frame = LaunchConfiguration('odom_frame')
    base_frame = LaunchConfiguration('base_frame')
    odom_topic = LaunchConfiguration('odom_topic')
    arc_steering_inner_angle = LaunchConfiguration('arc_steering_inner_angle')

    ranger = Node(
        package='ranger_base',
        executable='ranger_base_node',
        name='ranger_base_node',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'use_sim_time': False,
            'port_name': can_device,
            'robot_model': 'ranger_mini_v3',
            'simulated_robot': False,
            'update_rate': ParameterValue(update_rate, value_type=int),
            'odom_frame': odom_frame,
            'base_frame': base_frame,
            'odom_topic_name': odom_topic,
            'publish_odom_tf': ParameterValue(publish_odom_tf, value_type=bool),
            'arc_steering_inner_angle': ParameterValue(arc_steering_inner_angle, value_type=bool),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('can_device', default_value='can0'),
        DeclareLaunchArgument('update_rate', default_value='50'),
        DeclareLaunchArgument('publish_odom_tf', default_value='true'),
        DeclareLaunchArgument('odom_frame', default_value='odom'),
        # base_footprint, the description's root when the base is not welded: odometry
        # moves the root. base_link is the description's child of base_footprint, so a
        # driver publishing odom -> base_link would give base_link two parents.
        DeclareLaunchArgument('base_frame', default_value='base_footprint'),
        DeclareLaunchArgument('odom_topic', default_value='odom'),
        # Passed always, because the driver's own default changed: from the commit after
        # 479a18c it is true, before it false. true sends an arc's inner-wheel angle, so the
        # base turns about the commanded radius (measured on the robot, 2026-12-03);
        # false sends the central angle, and the base turns about R + track/2.
        DeclareLaunchArgument(
            'arc_steering_inner_angle', default_value='true',
            description='Arcs at the commanded radius (true) or as the driver sent them '
                        'before (false: about the radius plus half the track). Passed to '
                        'the driver\'s parameter of the same name.'),
        ranger,
    ])
