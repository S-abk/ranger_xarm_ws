#!/usr/bin/env python3
"""Check MoveIt against a running simulation of the arm.

    moveit_probe.py [--joint-states /isaac_joint_states] [--base] [--grasp]

Plans and executes through move_group's own action, as RViz does: joint
goals, a tool pose, the gripper, a goal on the far side of a box, and a goal
inside it, which has to be refused. The arm is judged by --joint-states,
which defaults to what Isaac publishes itself, not by MoveIt's result alone.

--base, for the wheeled robot, first drives it off its starting point, then
watches /ground_truth/odom for how far the arm's work pushes and tilts it. Tool goals are relative to the
base, so whatever it moves is a tool error in the world on top of the arm's.

The box exists only in MoveIt's planning scene. It is placed on the direct
path between the two arm poses and removed at the end.

--grasp instead picks the block in grasp_scene.usda off its table, holds it
and puts it back. Judged by /ground_truth/contacts: which links touch the
block, and how high the points of contact are. With --base as well, the
wheeled robot first drives away and back up to the table, and carries the
block on a drive of 0.3 m each way before putting it back.

Prints one PASS/FAIL line per check; exits 0 only if every check passed.
"""
import argparse
import json
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Pose, Twist
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (BoundingVolume, CollisionObject, Constraints, JointConstraint,
                             MoveItErrorCodes, OrientationConstraint, PlanningScene,
                             PositionConstraint)
from moveit_msgs.srv import (ApplyPlanningScene, GetCartesianPath, GetPositionFK,
                             GetStateValidity)
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String

ARM = [f'xarm_joint{i}' for i in range(1, 7)]
GRIPPER = ['xarm_drive_joint', 'xarm_left_finger_joint', 'xarm_left_inner_knuckle_joint',
           'xarm_right_outer_knuckle_joint', 'xarm_right_finger_joint',
           'xarm_right_inner_knuckle_joint']
# Two poses apart by a turn of joint 1; half way between them is the box.
POSE_A = [-0.6, -0.3, -0.7, 0.2, 0.8, 0.1]
POSE_B = [0.6, -0.3, -0.7, 0.2, 0.8, 0.1]
POSE_MID = [0.0] + POSE_B[1:]
BASE, TOOL = 'base_link', 'xarm_link_tcp'
OK = MoveItErrorCodes.SUCCESS

ap = argparse.ArgumentParser()
ap.add_argument('--joint-states', default='/isaac_joint_states')
ap.add_argument('--base', action='store_true')
ap.add_argument('--grasp', action='store_true')
args = ap.parse_args()

rclpy.init()
node = Node('smoke_test_moveit_probe',
            parameter_overrides=[Parameter('use_sim_time', value=True)])
results, joints, base = [], {}, []
node.create_subscription(JointState, args.joint_states,
                         lambda m: joints.update(zip(m.name, m.position)), 10)


def on_base(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    # tilt: angle between the base's z axis and the vertical
    tilt = math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    base.append((p.x, p.y, p.z, tilt, yaw))


if args.base:
    node.create_subscription(Odometry, '/ground_truth/odom', on_base, 10)


def check(name, ok, detail=''):
    results.append(bool(ok))
    print(f"{'PASS' if ok else 'FAIL'}  {name}  {detail}", flush=True)


def spin(seconds):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def wait(future, timeout):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    return future.result() if future.done() else None


def call(srv, name, request):
    client = node.create_client(srv, name)
    reply = wait(client.call_async(request), 10) if client.wait_for_service(timeout_sec=10) else None
    if reply is None:
        sys.exit(f'FAIL  no answer from {name}')
    return reply


def plan_and_execute(group, goal):
    """(result, error code); the code is a string when there was no result."""
    msg = MoveGroup.Goal()
    msg.request.group_name = group
    msg.request.goal_constraints = [goal]
    msg.request.num_planning_attempts = 5
    msg.request.allowed_planning_time = 5.0
    msg.request.max_velocity_scaling_factor = 0.4
    msg.request.max_acceleration_scaling_factor = 0.4
    msg.request.start_state.is_diff = True
    msg.planning_options.planning_scene_diff.is_diff = True
    msg.planning_options.planning_scene_diff.robot_state.is_diff = True
    handle = wait(move_group.send_goal_async(msg), 15)
    if handle is None or not handle.accepted:
        return None, 'goal not accepted'
    reply = wait(handle.get_result_async(), 60)
    if reply is None:
        return None, 'no result in 60 s'
    return reply.result, reply.result.error_code.val


def joint_goal(targets):
    return Constraints(joint_constraints=[
        JointConstraint(joint_name=name, position=float(value), tolerance_above=0.005,
                        tolerance_below=0.005, weight=1.0) for name, value in targets.items()])


def pose_goal(pose):
    centre = Pose(position=pose.position)
    position = PositionConstraint(link_name=TOOL, weight=1.0)
    position.header.frame_id = BASE
    position.constraint_region = BoundingVolume(
        primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.003])],
        primitive_poses=[centre])
    orientation = OrientationConstraint(
        link_name=TOOL, orientation=pose.orientation, weight=1.0,
        absolute_x_axis_tolerance=0.01, absolute_y_axis_tolerance=0.01,
        absolute_z_axis_tolerance=0.01)
    orientation.header.frame_id = BASE
    return Constraints(position_constraints=[position], orientation_constraints=[orientation])


def robot_state(request, positions):
    state = {**joints, **dict(zip(ARM, positions))}
    request.robot_state.joint_state.name = list(state)
    request.robot_state.joint_state.position = [float(v) for v in state.values()]
    return request


def tool_pose(positions):
    request = GetPositionFK.Request(fk_link_names=[TOOL])
    request.header.frame_id = BASE
    return call(GetPositionFK, '/compute_fk', robot_state(request, positions)).pose_stamped[0].pose


def collides(positions):
    request = robot_state(GetStateValidity.Request(group_name='xarm6'), positions)
    return not call(GetStateValidity, '/check_state_validity', request).valid


def set_box(pose, operation, size=(0.12, 0.12, 0.25)):
    box = CollisionObject(id='smoke_test_box', operation=operation)
    box.header.frame_id = BASE
    box.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))]
    box.primitive_poses = [Pose(position=pose.position)]
    scene = PlanningScene(is_diff=True)
    scene.robot_state.is_diff = True
    scene.world.collision_objects = [box]
    call(ApplyPlanningScene, '/apply_planning_scene', ApplyPlanningScene.Request(scene=scene))


def arm_now():
    return [joints[name] for name in ARM]


def move_arm(name, target, tries=1):
    for n in range(1, tries + 1):
        result, code = plan_and_execute('xarm6', joint_goal(dict(zip(ARM, target))))
        if code != MoveItErrorCodes.INVALID_MOTION_PLAN:
            break
        # Planned, but clipping something: MoveIt refused to execute it.
        print(f'      {name}: plan {n} of {tries} rejected', flush=True)
    spin(0.7)
    error = max(abs(a - b) for a, b in zip(arm_now(), target))
    check(name, code == OK and error < 0.02,
          f'code {code}, worst joint error {math.degrees(error):.2f} deg')
    return result


def come_to_rest():
    """Wait until the base stands still; the seconds that took. After an arc it
    creeps on for about 2.5 s while the wheels straighten and the parking
    brake settles, which would count against the arm."""
    stopped = time.time()
    spin(1.0)
    while time.time() - stopped < 10:
        here = base[-1] if base else None
        spin(0.5)
        if here and math.dist(here[:2], base[-1][:2]) < 1e-4:
            break
    return time.time() - stopped


def drive_to_x(x):
    """Straight along the world's x axis, which the base must be facing."""
    cmd = node.create_publisher(Twist, '/cmd_vel', 10)
    twist, end = Twist(), time.time() + 30
    while time.time() < end and abs(x - base[-1][0]) > 0.005:
        twist.linear.x = max(-0.15, min(0.15, x - base[-1][0]))
        cmd.publish(twist)
        spin(0.05)
    cmd.publish(Twist())
    come_to_rest()


def finish():
    node.destroy_node()
    rclpy.shutdown()
    print(f'{sum(results)}/{len(results)} passed', flush=True)
    sys.exit(0 if all(results) else 1)


def grasp():
    block = (0.5, 0.0, 0.425)       # grasp_scene.usda, in the world
    lift = 0.12
    touching, touched = {}, set()   # now: other prim -> {link: contact}; ever: other prims

    def on_contacts(msg):
        touching.clear()
        for c in json.loads(msg.data)['contacts']:
            name = c['other'].split('/')[2]     # /Environment/<name>/...
            touching.setdefault(name, {})[c['link']] = c
            touched.add(name)

    node.create_subscription(String, '/ground_truth/contacts', on_contacts, 200)
    execute = ActionClient(node, ExecuteTrajectory, '/execute_trajectory')
    if not execute.wait_for_server(timeout_sec=20):
        sys.exit('FAIL  no /execute_trajectory')

    def above_block(height):
        x, y, _, _, yaw = base[-1] if args.base else (0.0,) * 5     # else welded at the origin
        dx, dy = block[0] - x, block[1] - y
        pose = Pose()
        pose.position.x = math.cos(yaw) * dx + math.sin(yaw) * dy
        pose.position.y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        pose.position.z = block[2] + height
        pose.orientation.x, pose.orientation.w = 1.0, 0.0       # tool pointing down
        return pose

    def straight_to(height):
        request = GetCartesianPath.Request(
            group_name='xarm6', link_name=TOOL, waypoints=[above_block(height)], max_step=0.005,
            avoid_collisions=True, max_velocity_scaling_factor=0.2,
            max_acceleration_scaling_factor=0.2)
        request.header.frame_id = BASE
        request.start_state.is_diff = True
        path = call(GetCartesianPath, '/compute_cartesian_path', request)
        if path.fraction < 0.999:
            return f'only {100 * path.fraction:.0f} % of the way is free'
        handle = wait(execute.send_goal_async(ExecuteTrajectory.Goal(trajectory=path.solution)), 10)
        reply = wait(handle.get_result_async(), 60) if handle and handle.accepted else None
        spin(0.5)
        return reply.result.error_code.val if reply else 'no result'

    def held():
        """(both fingers on the block, mean height of their contact points)"""
        points = [touching.get('block', {}).get(f'xarm_{side}_finger', {}).get('p')
                  for side in ('left', 'right')]
        return all(points), sum(p[2] for p in points if p) / max(1, len([p for p in points if p]))

    if args.base:
        spin(1.0)
        if not base:
            sys.exit('FAIL  nothing on /ground_truth/odom')
        start = base[-1][0]
        drive_to_x(start - 0.4)
        away = start - base[-1][0]
        drive_to_x(start)
        # It creeps on a couple of centimetres; above_block() allows for that.
        check('base drives off and back to the table', away > 0.35 and abs(base[-1][0] - start) < 0.05,
              f'{away:.2f} m away, back within {1000 * abs(base[-1][0] - start):.0f} mm')
    table = Pose()
    over = above_block(0.0).position
    table.position.x, table.position.y, table.position.z = over.x + 0.07, over.y, 0.2
    set_box(table, CollisionObject.ADD, [0.3, 0.5, 0.4])
    _, code = plan_and_execute('xarm6', pose_goal(above_block(lift)))
    down = straight_to(0.0)
    check('gripper lowered around the block', code == OK and down == OK and not touched,
          f'codes {code}, {down}; touched {sorted(touched) or "nothing"}')

    _, code = plan_and_execute('xarm_gripper', joint_goal({'xarm_drive_joint': 0.6}))
    spin(1.0)
    ok, low = held()
    forces = [round(c['force']) for link, c in touching.get('block', {}).items() if link.endswith('_finger')]
    check('both fingers grip it', ok, f'code {code}, drive joint {joints["xarm_drive_joint"]:.3f}, forces {forces} N')

    code = straight_to(lift)
    ok, high = held()
    check('block comes up with the gripper', code == OK and ok and abs(high - low - lift) < 0.01,
          f'code {code}, contact points up {1000 * (high - low):.0f} of {1000 * lift:.0f} mm')
    spin(5.0)
    ok, later = held()
    check('still held 5 s later', ok and abs(later - high) < 0.003, f'slipped {1000 * abs(later - high):.1f} mm')

    if args.base:
        drive_to_x(start - 0.3)
        carried, _ = held()
        away = start - base[-1][0]
        drive_to_x(start)
        ok, now = held()
        check('block carried on a drive', carried and ok and away > 0.25 and abs(now - later) < 0.005,
              f'{away:.2f} m away and back, slipped {1000 * abs(now - later):.1f} mm')
        code = straight_to(lift)        # over its place again: the base stops a few mm off
        check('held over its place', code == OK and held()[0], f'code {code}')

    # Let go a little above the table: pressing the block into it holds the
    # arm off its goal, and the controller rightly calls that a failure.
    down = straight_to(0.008)
    _, code = plan_and_execute('xarm_gripper', joint_goal({'xarm_drive_joint': 0.0}))
    spin(1.0)
    check('put back and let go', down == OK and code == OK and not touching,
          f'codes {down}, {code}; touching {sorted(touching) or "nothing"}')
    code = straight_to(lift)
    check('only ever touched the block', code == OK and touched == {'block'}, f'code {code}, {sorted(touched)}')
    set_box(table, CollisionObject.REMOVE, [0.3, 0.5, 0.4])


move_group = ActionClient(node, MoveGroup, '/move_action')
up = move_group.wait_for_server(timeout_sec=60)
# DDS discovery can take a few seconds more than move_group's action does.
deadline = time.time() + 20
while (missing := [n for n in ARM + GRIPPER if n not in joints]) and time.time() < deadline:
    spin(0.5)
spin(2)
check('move_group up, arm and gripper reporting', up and not missing,
      f'missing on {args.joint_states}: {missing}' if missing else '')
if not up or missing:
    sys.exit(1)

if args.grasp:
    # Its scene is laid out from the ground, not from the chassis.
    BASE = 'base_footprint'
    grasp()
    finish()

# Every link, not only the planning groups: catches a model that overlaps itself.
rest = call(GetStateValidity, '/check_state_validity', robot_state(GetStateValidity.Request(), arm_now()))
check('robot at rest is collision-free', rest.valid,
      ', '.join(sorted({f'{c.contact_body_1}/{c.contact_body_2}' for c in rest.contacts})))

if args.base:
    cmd = node.create_publisher(Twist, '/cmd_vel', 10)
    spin(1.0)
    twist = Twist()
    twist.linear.x, twist.angular.z = 0.3, 0.3
    end = time.time() + 5
    while time.time() < end:
        cmd.publish(twist)
        spin(0.05)
    cmd.publish(Twist())
    settled = come_to_rest()
    if not base:
        sys.exit('FAIL  nothing on /ground_truth/odom')
    travel, turned = math.dist(base[-1][:2], base[0][:2]), base[-1][4] - base[0][4]
    check('base drives off its start', travel > 0.4 and turned > 0.3,
          f'{travel:.2f} m, turned {math.degrees(turned):.0f} deg, at rest {settled:.1f} s after')
    del base[:-1]  # from here on it should stay where it is

move_arm('joint goal A', POSE_A)
move_arm('joint goal B', POSE_B)

target = tool_pose(POSE_B)
target.position.x += 0.04
target.position.z += 0.08
_, code = plan_and_execute('xarm6', pose_goal(target))
spin(0.7)
reached = tool_pose(arm_now()).position
error = math.dist((reached.x, reached.y, reached.z),
                  (target.position.x, target.position.y, target.position.z))
check('tool pose goal', code == OK and error < 0.01, f'code {code}, {1000 * error:.1f} mm off')

for name, value in (('gripper closes', 0.6), ('gripper opens', 0.0)):
    _, code = plan_and_execute('xarm_gripper', joint_goal({'xarm_drive_joint': value}))
    spin(1.0)
    fingers = [joints[j] for j in GRIPPER]
    check(name, code == OK and max(abs(f - value) for f in fingers) < 0.03,
          f'code {code}, joints ' + ' '.join(f'{f:.3f}' for f in fingers))

move_arm('back to B', POSE_B)
box_at = tool_pose(POSE_MID)
set_box(box_at, CollisionObject.ADD)
direct = [collides([b + (a - b) * k / 12 for a, b in zip(POSE_A, POSE_B)]) for k in range(13)]
check('box is on the direct path', any(direct) and not direct[0] and not direct[-1],
      f'{sum(direct)} of {len(direct)} points collide')

result = move_arm('around the box to A', POSE_A, tries=2)
if result is not None:
    path = result.planned_trajectory.joint_trajectory
    order = [path.joint_names.index(j) for j in ARM] if path.points else []
    hits = [collides([p.positions[i] for i in order]) for p in path.points]
    check('that path is clear of it', hits and not any(hits), f'{sum(hits)} of {len(hits)} points collide')

before = arm_now()
_, code = plan_and_execute('xarm6', joint_goal(dict(zip(ARM, POSE_MID))))
spin(1.0)
moved = max(abs(a - b) for a, b in zip(arm_now(), before))
check('goal inside the box refused', isinstance(code, int) and code != OK and moved < 0.01,
      f'code {code}, arm moved {math.degrees(moved):.2f} deg')

set_box(box_at, CollisionObject.REMOVE)
move_arm('home', [0.0] * 6)

if args.base:
    shift = [math.dist(b[:2], base[0][:2]) for b in base]
    heave = max(abs(b[2] - base[0][2]) for b in base)
    turn = max(abs(math.remainder(b[4] - base[0][4], math.tau)) for b in base)
    tilts = [math.degrees(b[3]) for b in base]
    check('base stays put', len(base) > 100 and max(shift) < 0.02 and max(tilts) < 2,
          f'{len(base)} samples: shift up to {1000 * max(shift):.2f} mm, '
          f'height {1000 * heave:.2f} mm, turn {math.degrees(turn):.2f} deg, '
          f'tilt {min(tilts):.2f} to {max(tilts):.2f} deg')

finish()
