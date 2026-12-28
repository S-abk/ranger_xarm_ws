#!/usr/bin/env python3
"""Run MoveIt against a running Isaac + ros2_control stack.

Start the three in order:

    $ISAACSIM_PYTHON_EXE .../lib/ranger_xarm_isaac/isaac_bringup.py
    ros2 launch ranger_xarm_isaac control.launch.py
    ros2 launch ranger_xarm_isaac moveit.launch.py

For the wheeled robot give drive_base:=true to both launches.

This starts move_group ONLY. robot_state_publisher and the controllers
already exist, put there by control.launch.py, and starting second copies
would give two publishers on /robot_description and two controller
managers racing for the same joints.

Everything below move_group is the gz stack unchanged: MoveIt plans,
hands the trajectory to joint_trajectory_controller, and ros2_control
pushes it at Isaac over topics. That is the point of the seam; the
planner neither knows nor cares which simulator is underneath.

The planning configuration is reused wholesale from
ranger_xarm_moveit_config. Only the controller map is local, because the
controller names here carry xarm's prefix and the gripper is a trajectory
controller rather than the hardware GripperCommand proxy. See
config/moveit_controllers_isaac.yaml.
"""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

PLUGIN = 'joint_state_topic_hardware_interface/JointStateTopicSystem'


def _load_yaml(path):
    with open(path, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)


def launch_setup(context, *args, **kwargs):
    add_gripper = LaunchConfiguration('add_gripper').perform(context)
    use_suspension = LaunchConfiguration('use_suspension').perform(context)
    drive_base = LaunchConfiguration('drive_base').perform(context).lower() in ('true', '1', 'yes')

    moveit_pkg = Path(get_package_share_directory('ranger_xarm_moveit_config'))
    isaac_pkg = Path(get_package_share_directory('ranger_xarm_isaac'))

    xacro_file = PathJoinSubstitution([
        FindPackageShare('ranger_xarm_description'), 'urdf',
        'ranger_xarm.urdf.xacro'])

    # Must match control.launch.py exactly. move_group builds its
    # collision model from this, so a description that differs from the
    # one the controllers are using plans against a robot that is not
    # the one moving. That includes drive_base: the wheeled robot has no
    # `world` frame, and a move_group expecting one aborts on the first
    # request that needs a transform.
    robot_description = {
        'robot_description': ParameterValue(Command([
            'xacro ', xacro_file,
            ' xarm_ros2_control_plugin:=', PLUGIN,
            ' add_gripper:=', add_gripper,
            ' xarm_load_gazebo_plugin:=false',
            ' use_wheels:=', 'true' if drive_base else 'false',
            ' use_suspension:=', use_suspension,
            ' fix_base_to_world:=', 'false' if drive_base else 'true',
            ' wheels_ros2_control_plugin:=', PLUGIN,
            ' wheels_command_interface:=velocity',
        ]), value_type=str)
    }

    srdf = (moveit_pkg / 'config' / 'ranger_xarm.srdf').read_text(encoding='utf-8')
    if drive_base:
        # A tyre's collision shape is a sphere, which reaches into the chassis
        # at every pose. Added here because the shared SRDF also serves the
        # model without wheels, which has no such links.
        pairs = ''.join(
            f'  <disable_collisions link1="{corner}_wheel_link" '
            'link2="ranger_cad_link" reason="Always"/>\n'
            for corner in ('front_left', 'front_right', 'rear_left', 'rear_right'))
        srdf = srdf.replace('</robot>', pairs + '</robot>')
    joint_limits = _load_yaml(moveit_pkg / 'config' / 'joint_limits.yaml')

    move_group = Node(
        package='moveit_ros_move_group', executable='move_group',
        output='screen',
        parameters=[
            robot_description,
            {'robot_description_semantic': srdf},
            {'robot_description_kinematics':
                _load_yaml(moveit_pkg / 'config' / 'kinematics.yaml')},
            {'robot_description_planning':
                joint_limits.get('robot_description_planning', {})},
            {'planning_pipelines': ['ompl'],
             'default_planning_pipeline': 'ompl',
             'ompl': _load_yaml(moveit_pkg / 'config' / 'ompl_planning.yaml')},
            {'planning_scene_monitor': {
                'publish_planning_scene': True,
                'publish_geometry_updates': True,
                'publish_state_updates': True,
                'publish_transforms_updates': True,
            }},
            _load_yaml(isaac_pkg / 'config' / 'moveit_controllers_isaac.yaml'),
            {'trajectory_execution': {
                # MoveIt's own time limit misfires on simulated time: the
                # first motion after startup was once cancelled as overdue
                # 0.1 s into 2.9 s, consistent with the timing node reading 0
                # until its first /clock message. The trajectory controller
                # still enforces its goal_time.
                'execution_duration_monitoring': False,
                'allowed_execution_duration_scaling': 1.2,
                'allowed_goal_duration_margin': 0.5,
                'allowed_start_tolerance': 0.01,
            }},
            {'allow_trajectory_execution': True},
            {'use_sim_time': True},
        ],
    )

    rviz = Node(
        package='rviz2', executable='rviz2', output='screen',
        condition=IfCondition(LaunchConfiguration('start_rviz')),
        arguments=['-d', str(moveit_pkg / 'rviz' / 'planning.rviz')],
        parameters=[
            robot_description,
            {'robot_description_semantic': srdf},
            {'use_sim_time': True},
        ],
    )

    return [move_group, rviz]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('add_gripper', default_value='true'),
        DeclareLaunchArgument('drive_base', default_value='false',
                              description='The wheeled robot. Same value as '
                                          'control.launch.py.'),
        DeclareLaunchArgument('use_suspension', default_value='true',
                              description='Same value as control.launch.py.'),
        DeclareLaunchArgument('start_rviz', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
