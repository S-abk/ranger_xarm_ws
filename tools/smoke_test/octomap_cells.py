"""Occupied cells of MoveIt's obstacle map, read from the scene move_group publishes on
/monitored_planning_scene.

Not from the /get_planning_scene service: in MoveIt 2.12.4 that service reads the map without
the map's lock, and polling it while the map updates can crash move_group (docs/TODO.md). The
publishing thread takes the lock. After one full scene at its start, which a later subscriber
misses, it publishes diffs at publish_planning_scene_hz (4 Hz by default), and a diff carries
the whole map whenever the map changed (octomap id "cleared" after a clear) and the robot state
whenever that changed. So the last map and robot state received are what move_group holds.

move_group sends the octomap in octomap's full format (OcTree::writeData): per node, in
pre-order, a float32 log-odds value and one byte whose bit i says child i exists. A node
without children is a leaf, occupied when its log-odds is above 0 (MoveIt's occupancy
threshold 0.5). Child index bit 0 is x, bit 1 y, bit 2 z; the root cube is centred on the
origin with side resolution * 2**16. The binary format (2 bits per child) is read too.
"""
import math
import struct
import time

import numpy as np
from moveit_msgs.msg import PlanningScene

SCENE_TOPIC = '/monitored_planning_scene'


def _walk(data, res, full):
    out_c, out_s = [], []
    pos = 0
    stack = [(np.zeros(3), res * 2 ** 16)]
    while stack:
        centre, size = stack.pop()
        q = size / 4
        children = []
        if full:
            (value,) = struct.unpack_from('<f', data, pos)
            bits = data[pos + 4]
            pos += 5
            if bits == 0:
                if value > 0.0:
                    out_c.append(centre)
                    out_s.append(size)
                continue
            for i in range(8):
                if bits >> i & 1:
                    off = np.array([q if i & 1 else -q, q if i & 2 else -q, q if i & 4 else -q])
                    children.append((centre + off, size / 2))
        else:
            b = data[pos], data[pos + 1]
            pos += 2
            for i in range(8):
                byte, j = b[i // 4], i % 4
                occ, free = (byte >> (2 * j)) & 1, (byte >> (2 * j + 1)) & 1
                off = np.array([q if i & 1 else -q, q if i & 2 else -q, q if i & 4 else -q])
                if occ and free:
                    children.append((centre + off, size / 2))
                elif occ:
                    out_c.append(centre + off)
                    out_s.append(size / 2)
        stack.extend(reversed(children))
    if pos != len(data):
        raise ValueError(f'octomap: decoded {pos} of {len(data)} bytes')
    return np.array(out_c).reshape(-1, 3), np.array(out_s)


def decode(msg):
    """octomap_msgs/Octomap -> (occupied leaf centres Nx3, sizes N), in the map's own frame."""
    data = bytes(np.asarray(msg.data, dtype=np.int8).view(np.uint8))
    if not data:
        return np.zeros((0, 3)), np.zeros(0)
    if msg.id != 'OcTree':
        raise ValueError(f'unexpected octomap type {msg.id!r}')
    return _walk(data, msg.resolution, full=not msg.binary)


def pose_rt(p):
    """geometry_msgs Pose or Transform -> (R 3x3, t 3)."""
    q = p.orientation if hasattr(p, 'orientation') else p.rotation
    v = p.position if hasattr(p, 'position') else p.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return R, np.array([v.x, v.y, v.z])


def apply(rt, pts):
    return pts @ rt[0].T + rt[1]


def inv(rt):
    return rt[0].T, -rt[0].T @ rt[1]


def planar(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]), np.array([x, y, 0.0])


class SceneTopicReader:
    """The last map and robot state move_group published, each map with the caller's context
    (for example its odometry) at the moment the map arrived.

    get() returns a PlanningScene holding that map and the robot state held when it arrived,
    and the context, once it is current: when a message carrying a map (or a clear) arrives
    after the call (messages already queued at the call are taken first and do not count),
    or when any scene message arrives more than SETTLE s after the call without one, which
    means the map did not change (the welded control has none at all).
    A map that arrived before any robot state is paired with the last robot state received
    since, which is right only if the base has not moved in between. A map with no robot
    state received at all is an error: the base pose MoveIt held for it is unknown.
    None if no scene message arrives within the timeout: move_group is not publishing.
    """
    SETTLE = 0.5      # two publishing periods at move_group's default 4 Hz

    def __init__(self, node, context=dict):
        self.node, self.context = node, context
        self.state = None           # last robot state received
        self.held = None            # (octomap msg, robot state, context, receipt time)
        self.t_msg = None           # receipt time of the last scene message
        self.t_map = None           # receipt time of the last message carrying a map or a clear
        self.messages = 0
        node.create_subscription(PlanningScene, SCENE_TOPIC, self._on_scene, 10)

    def _on_scene(self, msg):
        now = time.monotonic()
        self.messages += 1
        self.t_msg = now
        rs = msg.robot_state
        if rs.joint_state.name or rs.multi_dof_joint_state.joint_names:
            self.state = rs
        om = msg.world.octomap
        if om.octomap.id == 'cleared' or len(om.octomap.data):
            self.held = (om, self.state, self.context(), now)
            self.t_map = now

    def wait_first(self, rclpy, timeout):
        end = time.monotonic() + timeout
        while self.t_msg is None and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return self.t_msg is not None

    def _drain(self, rclpy, quiet=20, cap=1.0):
        """Take every message already queued, so that one taken afterwards arrived afterwards
        (a callback runs only when the node is spun, not when its message arrives)."""
        end, n, seen = time.monotonic() + cap, 0, self.messages
        while n < quiet and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.0)
            n, seen = (0, self.messages) if self.messages != seen else (n + 1, seen)

    def get(self, rclpy, timeout=5.0):
        self._drain(rclpy)
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if self.t_map is not None and self.t_map > t0:
                break
            if self.t_msg is not None and self.t_msg > t0 + self.SETTLE:
                break
        else:
            return None
        scene = PlanningScene()
        if self.held is None:       # no map published yet: what the service gave as an empty map
            scene.robot_state = self.state or scene.robot_state
            return scene, self.context(), None
        om, state, ctx, t = self.held
        state = state if state is not None else self.state
        if state is None and len(om.octomap.data):
            raise RuntimeError(f'a map arrived on {SCENE_TOPIC} before any robot state: '
                               'the base pose MoveIt held for it is unknown')
        scene.world.octomap = om
        if state is not None:
            scene.robot_state = state
        return scene, ctx, round(time.monotonic() - t, 3)


def robot_relative_cells(scene):
    """Occupied cells in base_footprint coordinates as MoveIt holds them, and the map frame.

    The octomap is kept in the planning frame (move_group passes its planning frame as the
    map frame); the scene gives its origin there. With a planar virtual joint the planning
    frame is odom and the robot state carries the base pose, which takes the cells to the
    robot; without one the planning frame is the description's root.
    """
    if scene is None:
        raise RuntimeError(f'no planning scene: nothing arrived on {SCENE_TOPIC} in time '
                           '(move_group not running, or it crashed: see its log)')
    om = scene.world.octomap
    cells, _ = decode(om.octomap)
    if len(cells) == 0:
        return cells, om.header.frame_id
    cells = apply(pose_rt(om.origin), cells)
    md = scene.robot_state.multi_dof_joint_state
    if md.joint_names:
        cells = apply(inv(pose_rt(md.transforms[0])), cells)
    return cells, om.header.frame_id
