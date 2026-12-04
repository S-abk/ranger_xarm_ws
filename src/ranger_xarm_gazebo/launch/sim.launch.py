#!/usr/bin/env python3
"""Spawn the platform in gz and bring up ros2_control against it.

The URDF is the SAME file the real robot uses. Simulation changes only three
xacro arguments -- the ros2_control system plugin, the <gazebo> plugin block,
and the controller parameters -- so a model fix made for simulation is a fix
for hardware too, and there is no second description to drift.

    ros2 launch ranger_xarm_gazebo sim.launch.py
    ros2 launch ranger_xarm_gazebo sim.launch.py headless:=true
    ros2 launch ranger_xarm_gazebo sim.launch.py sensors:=true gpu:=nvidia
    ros2 launch ranger_xarm_gazebo sim.launch.py world:=/abs/path/to/your.sdf

This brings up joint control only. It does not start MoveIt: once the
controllers are up, start move_group separately, so the two can be debugged
separately:

    ros2 launch ranger_xarm_isaac moveit.launch.py

That launch is not Isaac-specific. It starts move_group only, on sim time,
with the xarm_-prefixed controller map this simulation also uses.
ranger_xarm_moveit_config's planning_demo.launch.py is not a partner for
this: it runs on wall time with execution disabled.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def serialise(actions):
    """Chain actions so each starts only once the previous has exited.

    Returns the event handlers; the first action still has to be started
    by whoever owns the list.
    """
    return [RegisterEventHandler(OnProcessExit(target_action=prev,
                                               on_exit=[nxt]))
            for prev, nxt in zip(actions, actions[1:])]


def launch_setup(context, *args, **kwargs):
    from uf_ros_lib.uf_robot_utils import generate_ros2_control_params_temp_file

    world = LaunchConfiguration('world').perform(context)
    headless = LaunchConfiguration('headless').perform(context).lower() in ('true', '1', 'yes')
    add_gripper = LaunchConfiguration('add_gripper').perform(context)
    drive_base = LaunchConfiguration('drive_base').perform(context).lower() in ('true', '1', 'yes')
    sensors = LaunchConfiguration('sensors').perform(context).lower() in ('true', '1', 'yes')
    odom_tf = LaunchConfiguration('odom_tf').perform(context).lower() in ('true', '1', 'yes')
    wheel_drive = LaunchConfiguration('wheel_drive').perform(context).lower()
    gpu = LaunchConfiguration('gpu').perform(context).lower()
    if gpu not in ('default', 'nvidia'):
        raise ValueError(f"gpu must be default or nvidia, got {gpu}")
    render_env = []
    if gpu == 'nvidia':
        # NVIDIA PRIME render offload for gz's GUI (GLX) and its rendering
        # sensors (EGL, also headless). On a hybrid-graphics machine the
        # default device is often the integrated GPU, which also draws the
        # desktop: with the cameras on, gz then falls to a fraction of real
        # time and delivers clock and joint states in bursts.
        egl_vendor = '/usr/share/glvnd/egl_vendor.d/10_nvidia.json'
        if not os.path.exists(egl_vendor):
            raise RuntimeError(f'gpu:=nvidia, but {egl_vendor} is missing: '
                               'is the NVIDIA driver (libnvidia-gl) installed?')
        render_env = [
            SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1'),
            SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia'),
            SetEnvironmentVariable('__EGL_VENDOR_LIBRARY_FILENAMES', egl_vendor),
        ]
    if wheel_drive not in ('effort', 'velocity'):
        raise ValueError(f"wheel_drive must be effort or velocity, got {wheel_drive}")
    arc_inner = LaunchConfiguration('arc_steering_inner_angle').perform(context).lower()
    if arc_inner not in ('true', 'false'):
        raise ValueError(f"arc_steering_inner_angle must be true or false, got {arc_inner}")
    prefix = 'xarm_'

    # The upstream controller config is written for a bare arm. This rewrites
    # it for our prefix and namespace and stamps use_sim_time, exactly as
    # xarm_gazebo does -- reusing their helper rather than keeping a forked
    # copy of the yaml that would silently age.
    controllers = generate_ros2_control_params_temp_file(
        os.path.join(get_package_share_directory('xarm_controller'),
                     'config', 'xarm6_controllers.yaml'),
        prefix=prefix,
        add_gripper=add_gripper.lower() in ('true', '1', 'yes'),
        ros_namespace='',
        update_rate=150,
        robot_type='xarm',
        use_sim_time=True,
    )

    # gz_ros2_control's write() picks ONE control law per joint, in fixed
    # priority: velocity beats position beats effort. The upstream xarm6
    # controller config claims both "position" and "velocity" command
    # interfaces for xarm6_traj_controller, so velocity always wins --
    # and once a trajectory finishes, joint_trajectory_controller's held
    # velocity output is a flat 0, with no feedback term at all. That
    # gives gravity a completely open loop: nothing is watching position
    # error, so xarm_joint2/3 sag a little further every cycle with
    # nothing to stop it, until the arm folds back into the sensor
    # gantry pedestal mounted right behind it.
    #
    # Dropping "velocity" here makes gz_ros2_control fall through to its
    # position branch, which closes a real proportional loop in velocity
    # space (target_vel = -gain * position_error * update_rate) -- gravity
    # sag now generates a restoring command instead of being silently
    # ignored. The stock gain is left alone on purpose: update_rate (150)
    # is baked into that product, so the effective gain is already ~15,
    # and raising the tunable on top of it just makes the joints hunt
    # around the setpoint instead of settling.
    with open(controllers, 'r') as f:
        controllers_yaml = yaml.safe_load(f)
    arm_controller = controllers_yaml['{}xarm6_traj_controller'.format(prefix)]
    arm_controller['ros__parameters']['command_interfaces'] = ['position']

    # gz_ros2_control hands ONE parameters file to the controller_manager it
    # embeds, so the base controllers have to be merged into the same file
    # the arm uses rather than passed separately.
    if drive_base:
        with open(os.path.join(
                get_package_share_directory('ranger_xarm_gazebo'),
                'config', 'base_controllers.yaml'), 'r') as f:
            base_yaml = yaml.safe_load(f)
        for name, cfg in base_yaml['controller_manager']['ros__parameters'].items():
            controllers_yaml['controller_manager']['ros__parameters'][name] = cfg
        for name in ('ranger_steer_controller', 'ranger_wheel_controller'):
            controllers_yaml[name] = base_yaml[name]
        # The yaml is written for the effort drive. The velocity drive swaps
        # the controller type and leaves the joint list, whose order the
        # 4WIS controller depends on, untouched.
        if wheel_drive == 'velocity':
            controllers_yaml['controller_manager']['ros__parameters'][
                'ranger_wheel_controller']['type'] = \
                'velocity_controllers/JointGroupVelocityController'

    # gz_ros2_control's hold_joints default (true) is deliberately left
    # alone. It writes a zero-velocity command to any actuated joint no
    # controller has claimed yet, which is the only thing holding the arm up
    # during the ~9 s between the model appearing in gz and the trajectory
    # controllers activating. Setting it false lets gravity take the arm over
    # in that window, and joint_trajectory_controller then holds whatever
    # pose it finds on activation: the arm comes up already collapsed, with
    # joint2 pinned against its 2.0944 limit. It was briefly set false while
    # chasing the base yaw problem on bullet-featherstone and never helped;
    # dartsim fixed that.
    with open(controllers, 'w') as f:
        yaml.dump(controllers_yaml, f, default_flow_style=False)

    xacro_file = PathJoinSubstitution([
        FindPackageShare('ranger_xarm_description'), 'urdf',
        'ranger_xarm.urdf.xacro'])
    robot_description = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' xarm_ros2_control_plugin:=gz_ros2_control/GazeboSimSystem',
            ' xarm_load_gazebo_plugin:=true',
            ' xarm_ros2_control_params:=', controllers,
            ' add_gripper:=', add_gripper,
            # Wheels and the world weld are mutually exclusive: the weld is
            # what keeps a wheel-less base from being walked around by the
            # arm, and it would pin a wheeled one to the spot.
            ' use_wheels:=', 'true' if drive_base else 'false',
            ' fix_base_to_world:=', 'false' if drive_base else 'true',
            ' gz_sensors:=', 'true' if sensors else 'false',
            ' wheels_command_interface:=', wheel_drive,
        ]), value_type=str)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={
            # dartsim, gz-sim's default, for everything.
            #
            # bullet-featherstone is the obvious alternative and is the wrong
            # choice here: it implements a joint velocity command as a rigid
            # Bullet motor constraint that never disengages
            # (gazebosim/gz-sim#2729, gz-physics#713). Four wheels and four
            # steer joints so pinned over-determine the chassis, and it
            # simply refuses to yaw: a commanded 229 deg spin produced 0.5
            # deg. That is also why friction was irrelevant while debugging
            # it (mu 1.5 and mu 50 behaved identically; a wheel that cannot
            # slip does not care). The same model on dartsim spins in place
            # with zero drift.
            #
            # The reason dartsim used to be unusable here was the gripper:
            # it has no mimic constraint support (gz-physics#432, open), so
            # the finger linkage came apart. That is now handled a layer up,
            # by ros2_control's own mimic implementation, which
            # gz_ros2_control applies every cycle regardless of engine. See
            # xarm_gripper.ros2_control.xacro. The gz warning about mimic
            # constraints on startup is expected and harmless.
            'gz_args': ('-r -s -v 2 ' if headless else '-r -v 2 ')
                       + '--physics-engine gz-physics-dartsim-plugin '
                       + world,
        }.items(),
    )

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}],
    )

    # Spawned from the /robot_description topic rather than a file, so the
    # model gz receives is byte-for-byte the one robot_state_publisher is
    # using. Spawning from a separately expanded file is how the TF tree and
    # the physics model drift apart.
    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', 'robot_description',
                   '-name', 'ranger_xarm', '-allow_renaming', 'true',
                   '-z', '0.33'],
    )

    # Ground truth is bridged whenever the base is driven, independently
    # of sensors:=, because it is the reference for odometry rather than a
    # sensor.
    truth_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        output='screen', name='ground_truth_bridge',
        parameters=[{'use_sim_time': True}],
        arguments=['/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry'],
    ) if drive_base else None

    # Not ros_gz_bridge. The stock clock bridge relays every 1 kHz physics
    # tick to every use_sim_time node (42 of them with the full stack up),
    # never drops one, and so falls behind: ROS time ran 2-4x slower than
    # simulation on the rough-ground worlds, and anything stamped with it
    # was wrong by that factor. The relay throttles at the gz subscription
    # and always forwards a current tick. See gz_clock_relay.py.
    clock_bridge = Node(
        package='ranger_xarm_gazebo', executable='gz_clock_relay.py',
        output='screen',
        parameters=[{'use_sim_time': False, 'rate_hz': 250.0}],
    )

    def spawner(name):
        # The timeouts are all longer than the defaults on purpose. The
        # controller_manager here lives inside the gz plugin, so it appears
        # only once the model has spawned, and it answers slowly while gz is
        # still loading 34 MB of meshes. switch-timeout in particular is
        # documented for exactly this case ("paused simulations at startup").
        # A spawner that gives up does not retry: it exits non-zero and that
        # controller is simply absent, which then looks like a robot that
        # drives straight when told to crab.
        return Node(package='controller_manager', executable='spawner',
                    arguments=[name, '--controller-manager',
                               '/controller_manager',
                               '--controller-manager-timeout', '60',
                               '--service-call-timeout', '30',
                               '--switch-timeout', '30'],
                    output='screen')

    jsb = spawner('joint_state_broadcaster')
    arm = spawner('{}xarm6_traj_controller'.format(prefix))
    # add_gripper loads the gripper hardware component, so the controller that
    # claims it has to be spawned too. Without this the gripper joint is
    # simulated but unusable, and the only sign is a controller_manager line
    # saying the component registered no statistics -- not an error.
    gripper = spawner('{}xarm_gripper_traj_controller'.format(prefix))

    steer = spawner('ranger_steer_controller')
    wheels = spawner('ranger_wheel_controller')
    kinematics = Node(
        package='ranger_xarm_gazebo', executable='ranger_4wis_controller.py',
        output='screen',
        parameters=[{'use_sim_time': True, 'command_mode': wheel_drive,
                     'arc_steering_inner_angle': arc_inner == 'true'}],
    )
    # Dead reckoning from the wheel encoders. Ground truth comes from the
    # OdometryPublisher plugin in the description and lands on
    # /ground_truth/odom, so the two can be compared rather than confused.
    odometry = Node(
        package='ranger_xarm_gazebo', executable='wheel_odometry.py',
        output='screen',
        parameters=[{'use_sim_time': True, 'publish_tf': odom_tf}],
    )

    # Sensor bridges and the sensor-internal frames.
    #
    # gz publishes each sensor on its own transport; parameter_bridge
    # carries them across with '[' meaning gz -> ROS only. The camera
    # topics are remapped rather than renamed at the source, because gz's
    # rgbd_camera derives image/depth_image/camera_info from one <topic>
    # and the RealSense driver's layout is not derivable from it.
    sensor_nodes = []
    # The wrist D435 is mounted on the xArm flange plate, which only
    # exists with the gripper; the URDF has no wrist camera without it.
    cameras = ['gantry_d455']
    if add_gripper.lower() in ('true', '1', 'yes'):
        cameras.append('wrist_d435')
    if sensors:
        sensor_nodes.append(Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            output='screen', name='sensor_bridge',
            parameters=[{'use_sim_time': True}],
            arguments=[
                '/ouster/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                # The 2D scanner's LaserScan sits on <topic> itself;
                # its unused /scan/points cloud is left unbridged.
                '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                '/ouster/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            ] + [
                f'/camera/{cam}/{topic}@sensor_msgs/msg/{msg}[gz.msgs.{msg}'
                for cam in cameras
                for topic, msg in (('image', 'Image'), ('depth_image', 'Image'),
                                   ('camera_info', 'CameraInfo'))
            ],
            remappings=[
                (f'/camera/{cam}/{gz_name}', f'/camera/{cam}/{ros_name}')
                for cam in cameras
                for gz_name, ros_name in (
                    ('image', 'color/image_raw'),
                    ('depth_image', 'depth/image_rect_raw'),
                    ('camera_info', 'color/camera_info'))
            ],
        ))

        # The frames the sensors publish INTO. These are not URDF links
        # on purpose: on hardware the drivers own them, publishing them
        # from the sensor's own metadata and calibration, which is why
        # the *_mount_link frames are in the description and nothing
        # below them is.
        # In simulation nobody else will, so the sim does it, exactly as
        # the driver would. ranger_xarm_isaac does the same thing through
        # a ROS2PublishTransformTree node.
        def static_tf(name, parent, child, xyz, rpy):
            return Node(
                package='tf2_ros', executable='static_transform_publisher',
                name=name, output='log',
                parameters=[{'use_sim_time': True}],
                arguments=['--x', xyz[0], '--y', xyz[1], '--z', xyz[2],
                           '--roll', rpy[0], '--pitch', rpy[1], '--yaw', rpy[2],
                           '--frame-id', parent, '--child-frame-id', child])

        sensor_nodes += [
            # OS-series family defaults: lidar origin 36.18 mm above the
            # sensor origin, yawed 180. A specific unit's numbers come
            # from its own metadata JSON, which this workspace does not
            # commit.
            static_tf('os_lidar_tf', 'os_sensor', 'os_lidar',
                      ('0', '0', '0.03618'), ('0', '0', '3.14159265')),
            static_tf('os_imu_tf', 'os_sensor', 'os_imu',
                      ('0', '0', '0'), ('0', '0', '0')),
        ]
        # ROS optical frames are +Z forward, +Y down, where the link is
        # +X forward, +Z up. This is that rotation, and it is the same one
        # every camera driver publishes. One pair per camera, and these are
        # the only publishers of those frames in this sim (the URDF has no
        # optical links, and gz only names the frame in its message header).
        sensor_nodes += [
            static_tf(f'{cam}_{kind}_tf', f'{cam}_link',
                      f'{cam}_{kind}_optical_frame',
                      ('0', '0', '0'), ('-1.5707963', '0', '-1.5707963'))
            for cam in cameras for kind in ('color', 'depth')
        ]

    rviz = Node(
        package='rviz2', executable='rviz2', output='screen',
        condition=IfCondition(LaunchConfiguration('start_rviz')),
        parameters=[{'use_sim_time': True}],
    )

    # Spawners only. serialise() chains on process EXIT, and a spawner
    # exits once its controller is up, which is what makes the chain
    # advance. A long-running node put in here never exits, so everything
    # behind it in the chain is never started at all -- silently, because
    # the launch itself is perfectly healthy.
    after_jsb = [arm]
    if add_gripper.lower() in ('true', '1', 'yes'):
        after_jsb.append(gripper)
    if drive_base:
        after_jsb += [steer, wheels]

    # Plain nodes, started alongside. Both tolerate their inputs not
    # existing yet.
    base_nodes = [kinematics, odometry] if drive_base else []

    return render_env + [
        gz, rsp, clock_bridge, spawn,
        # Controllers are claimed only once the model exists in gz: the
        # controller_manager the spawners talk to is created by the plugin
        # inside the spawned model, so spawning them earlier is a race.
        #
        # One at a time, not all at once. Firing the remaining spawners
        # together on the same event had four of them calling load_controller
        # and configure on a single-threaded controller_manager
        # simultaneously, and they interfered: calls timed out and were
        # retried against a manager that had in fact already serviced them,
        # giving "Controller already loaded, skipping load_controller"
        # followed by "Failed to configure controller", or a configure that
        # arrived before its own load with "Could not configure controller
        # ... because no controller with this name exists". Which controllers
        # survived varied run to run.
        #
        # None of that reports itself usefully. The launch carries on, the
        # missing controller is just absent, and the visible symptom is much
        # further away: with ranger_steer_controller gone the wheels never
        # leave 0 deg, so a crab command drives the robot straight forward
        # and a spin barely rotates it, which reads as broken kinematics.
        *serialise([spawn, jsb] + after_jsb),
        *base_nodes,
        *([truth_bridge] if truth_bridge is not None else []),
        *sensor_nodes,
        rviz,
    ]


def gz_resource_path():
    """Every share directory on the ament prefix path, for gz to search.

    sdformat rewrites package:// to model:// when it converts the URDF,
    so gz resolves meshes by searching GZ_SIM_RESOURCE_PATH for a
    directory named after the package. A package only lands there if it
    exports a model path, and the vendored xarm_description does not:
    upstream has no reason to, since it targets the real arm rather than
    gz. The result is 112 "Unable to find file with URI
    [model://xarm_description/...]" errors and an arm with no visual
    meshes at all, while the ranger meshes load fine because
    ranger_xarm_description does carry the export. An invisible arm on a
    visible robot is a confusing first run for anyone cloning this.

    Rather than patch someone else's package.xml, hand gz every share
    directory the workspace already has. Anything overlaid is prepended,
    so an existing value still wins.
    """
    shares = [os.path.join(p, 'share')
              for p in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep)
              if p]
    existing = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    if existing:
        shares.append(existing)
    # dict.fromkeys keeps first-seen order while dropping duplicates.
    return os.pathsep.join(dict.fromkeys(s for s in shares if s))


def generate_launch_description():
    default_world = os.path.join(
        get_package_share_directory('ranger_xarm_gazebo'),
        'worlds', 'empty_ground.sdf')
    return LaunchDescription([
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', gz_resource_path()),
        DeclareLaunchArgument('world', default_value=default_world,
                              description='Absolute path to a gz world file.'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run gz without its GUI.'),
        DeclareLaunchArgument(
            'gpu', default_value='default',
            description='Where gz renders its GUI and rendering sensors: '
                        'default (the system default device) or nvidia '
                        '(NVIDIA PRIME render offload, for hybrid-graphics '
                        'machines whose default is the integrated GPU).'),
        DeclareLaunchArgument('add_gripper', default_value='true',
                              description='Include the xArm gripper.'),
        DeclareLaunchArgument('start_rviz', default_value='false'),
        DeclareLaunchArgument(
            'odom_tf', default_value='true',
            description='Let wheel odometry publish odom -> base_footprint. '
                        'Set false when running the EKF, which is configured '
                        'with publish_tf: true and owns that edge. Two '
                        'publishers on one edge is not reported as an error; '
                        'TF simply returns whichever arrived last.'),
        DeclareLaunchArgument(
            'sensors', default_value='false',
            description='Simulate the lidars, IMU and camera, and bridge '
                        'them to the topics the real drivers use. Off by '
                        'default: each rendering sensor costs a render pass '
                        'every frame.'),
        DeclareLaunchArgument(
            'wheel_drive', default_value='velocity',
            description='How the wheels are driven. velocity (default): a '
                        'speed target for dartsim\'s own torque-limited joint '
                        'drive, gated on steering convergence, as Isaac does. '
                        'effort: torque, with the speed loop closed in '
                        'ranger_4wis_controller.py over DDS; too soft to hold '
                        'wheel speeds on rough ground, where the base turned '
                        '59 % of a commanded arc, but slightly better on '
                        'low_friction. See docs/TODO.md.'),
        DeclareLaunchArgument(
            'arc_steering_inner_angle', default_value='true',
            description='The steering value the simulated driver sends for '
                        'an arc, as the base driver\'s parameter of the same '
                        'name. true (default): the inner wheels\' angle, so '
                        'the base turns about the commanded radius (0.542 m '
                        'for a radius from 0.4764 m, below which it spins, '
                        'to 0.542 m: the driver\'s clamp). false: the '
                        'central angle, as the driver did before, so the base '
                        'turns about the radius plus half the track.'),
        DeclareLaunchArgument(
            'drive_base', default_value='false',
            description='Add the 4WIS wheels and drive the base from '
                        '/cmd_vel. Off by default: without it the base is '
                        'welded to the world, which is what the arm-only '
                        'workflows expect.'),
        OpaqueFunction(function=launch_setup),
    ])
