#!/usr/bin/env python3
"""Convert the platform's xacro into a USD, lazily.

Run under Isaac's interpreter, not the system one; it needs the Kit
runtime that only that interpreter sets up:

    $ISAACSIM_PYTHON_EXE $(ros2 pkg prefix ranger_xarm_isaac)/lib/\
ranger_xarm_isaac/urdf_to_usd.py

The USD is a BUILD ARTIFACT and is gitignored. It is never the source of
truth: ranger_xarm_description's xacro is, exactly as it is for gz and
for hardware. NVIDIA's own ROS 2 reference architecture argues the same
point, that one URDF should be the common origin for both ROS 2 and
Isaac. A committed USD is the "second description that drifts" this
workspace is built to avoid, and it drifts silently, because nothing
fails when it goes stale.

Conversion is skipped when the USD is newer than every xacro and mesh it
was built from, so re-running this is cheap. Pass --force to rebuild
anyway, which is what you want after changing xacro ARGUMENTS rather
than xacro files, since those do not show up as mtimes.
"""
import argparse
import os
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

try:
    from ament_index_python.packages import get_package_share_directory
except ModuleNotFoundError:
    sys.exit(
        "ament_index_python not found.\n"
        "Isaac's python.sh does not source your ROS workspace, so source it\n"
        "first, in the same shell:\n"
        "    source /opt/ros/jazzy/setup.bash && source install/setup.bash\n"
        "then re-run this with the Isaac Sim interpreter ($ISAACSIM_PYTHON_EXE: python.sh in a standalone install)."
    )


def newest_source_mtime(pkg_share):
    """Latest mtime across everything the URDF is assembled from."""
    newest = 0.0
    for root, _, files in os.walk(pkg_share):
        for f in files:
            if f.endswith(('.xacro', '.stl', '.dae', '.obj', '.yaml')):
                newest = max(newest, os.path.getmtime(os.path.join(root, f)))
    return newest


def ros_clean_env():
    """Environment for running a ROS tool from inside Isaac's interpreter.

    Isaac ships its own Python (3.11 in 5.1) and python.sh exports
    PYTHONHOME/PYTHONPATH pointing at it. A subprocess like xacro has a
    system shebang, so it starts CPython 3.12 but then finds Isaac's 3.11
    standard library and dies on an assert deep in the re module:

        AssertionError: SRE module mismatch

    which says nothing about the actual cause. Drop PYTHONHOME entirely
    and strip the isaacsim entries out of PYTHONPATH, keeping the ROS
    ones so xacro can still import itself.
    """
    env = dict(os.environ)
    env.pop('PYTHONHOME', None)
    if 'PYTHONPATH' in env:
        kept = [p for p in env['PYTHONPATH'].split(os.pathsep)
                if p and 'isaacsim' not in p and '/kit/' not in p]
        env['PYTHONPATH'] = os.pathsep.join(kept)
    return env


def resolve_package_uris(urdf_text):
    """Rewrite package:// mesh URIs to absolute paths.

    Isaac's URDF importer is not ROS-aware and cannot resolve
    package://. Worse, it does not complain: it imports the robot with
    the geometry silently missing, so the USD looks fine, loads fine, and
    contains no meshes at all. The giveaway is a converted robot that is
    a few tens of kB when the source meshes are megabytes.

    Only the temporary expanded copy is rewritten. The description keeps
    its package:// URIs, which is what ROS and gz both want.
    """
    def sub(m):
        pkg, rest = m.group(1), m.group(2)
        try:
            share = get_package_share_directory(pkg)
        except Exception:
            return m.group(0)
        return f'{share}/{rest}'

    return re.sub(r'package://([^/]+)/([^"\']+)', sub, urdf_text)


def expand_xacro(xacro_file, xacro_args):
    """Expand to a URDF string, the same way the launch files do."""
    cmd = ['xacro', xacro_file] + list(xacro_args)
    out = subprocess.run(cmd, capture_output=True, text=True, env=ros_clean_env())
    if out.returncode != 0:
        sys.exit(f'xacro failed:\n{out.stderr}')
    return out.stdout


def add_frame_inertias(urdf_text):
    """Give links that are only frames a negligible mass.

    The 6.x importer makes a rigid body only of a link with an inertial or a
    collision (5.1's made one of every link). base_footprint, base_link and
    xarm_mount_link have neither, and every joint on them is then attached
    to the world instead: the robot comes apart into eleven articulations,
    each corner and the arm base pinned in place, and nothing warns about it.

    Frames at the end of a chain (os_sensor, d435_link) are left alone: they
    come through as plain transforms, whereas given a mass the importer folds
    them into their parent and the sensors have nothing to attach to.

    Only the temporary expanded copy is changed, as in resolve_package_uris.
    """
    root = ET.fromstring(urdf_text)
    parents = {j.find('parent').get('link') for j in root.findall('joint')}
    frames = []
    for link in root.findall('link'):
        if (link.find('inertial') is not None or link.find('collision') is not None
                or link.get('name') not in parents):
            continue
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass', value='0.001')
        ET.SubElement(inertial, 'inertia', ixx='1e-6', iyy='1e-6', izz='1e-6',
                      ixy='0', ixz='0', iyz='0')
        frames.append(link.get('name'))
    print(f'negligible mass on {len(frames)} frame-only links: {", ".join(frames)}')
    return ET.tostring(root, encoding='unicode')


def rooted_at_world(urdf_text):
    """Whether the URDF welds itself down (fix_base_to_world, the default)."""
    root = ET.fromstring(urdf_text)
    children = {j.find('child').get('link') for j in root.findall('joint')}
    return [link.get('name') for link in root.findall('link')
            if link.get('name') not in children] == ['world']


def _set_physx_joint_limits(stage, UsdPhysics):
    """Repeat each joint's friction and speed limit in PhysX's own schema.

    The 6.x importer writes them as newton:* attributes only; 5.1's wrote
    these two, in the same units, and PhysX is the engine we run on.
    """
    from pxr import PhysxSchema
    n = 0
    for prim in stage.Traverse():
        if not prim.IsA(UsdPhysics.Joint):
            continue
        friction = prim.GetAttribute('newton:friction').Get()
        speed = prim.GetAttribute('newton:velocityLimit').Get()
        if friction is None and speed is None:
            continue
        api = PhysxSchema.PhysxJointAPI.Apply(prim)
        if friction is not None:
            api.CreateJointFrictionAttr(friction)
        if speed is not None:
            api.CreateMaxJointVelocityAttr(speed)
        n += 1
    print(f'PhysX friction and speed limits on {n} joints')
    if not n:
        print('  WARNING: none found; joints run without them')


def _set_joint_drives(stage, urdf_text, UsdPhysics):
    """Give every joint the position drive Isaac Sim 5.1's importer gave it.

    An acceleration drive of stiffness 625 per degree, damped by the joint's
    own <dynamics damping>. The 6.x importer leaves the gains at zero, and a
    joint with no drive ignores its position target. The damping defaults in
    isaac_bringup.py were tuned against these numbers.
    """
    # Direct children only: <ros2_control> has <joint> elements of the same
    # names, without the dynamics.
    damping = {}
    for joint in ET.fromstring(urdf_text).findall('joint'):
        d = joint.find('dynamics')
        damping[joint.get('name')] = float(d.get('damping', 0.0)) if d is not None else 0.0
    n = 0
    for prim in stage.Traverse():
        kind = ('angular' if prim.IsA(UsdPhysics.RevoluteJoint) else
                'linear' if prim.IsA(UsdPhysics.PrismaticJoint) else None)
        if kind is None:
            continue
        drive = UsdPhysics.DriveAPI.Apply(prim, kind)
        drive.CreateTypeAttr('acceleration')
        drive.CreateStiffnessAttr(625.0)
        drive.CreateDampingAttr(damping.get(prim.GetName(), 0.0))
        drive.CreateTargetPositionAttr(0.0)
        n += 1
    print(f'position drives on {n} joints')
    if not n:
        print('  WARNING: no joints found; the robot will not hold a position')


def _add_mimic_drives(out_stage, urdf_text, UsdPhysics):
    """Give the URDF's mimic joints a drive, since the importer does not.

    The importer applies PhysicsDriveAPI to every joint EXCEPT those with
    a <mimic> tag, presumably on the assumption that something else will
    couple them. Nothing does: USD has no mimic concept, so the follower
    joints arrive with no drive at all and a position target sent to them
    is silently ignored. They then hang off the gripper and settle
    wherever contact and gravity leave them, which looks like a gripper
    that half closes and is not left/right symmetric.

    Each follower is given the same drive as the joint it mimics, so it
    responds identically to the commands ranger_xarm_isaac's merger
    derives for it.
    """
    import re as _re

    followers = {}
    for m in _re.finditer(
            r'<joint[^>]*name="([^"]+)"[^>]*>(.*?)</joint>', urdf_text, _re.S):
        name, body = m.group(1), m.group(2)
        mim = _re.search(r'<mimic[^>]*joint="([^"]+)"', body)
        if mim:
            followers[name] = mim.group(1)
    if not followers:
        return

    by_name = {}
    for prim in out_stage.Traverse():
        if 'Joint' in str(prim.GetTypeName()):
            by_name[prim.GetName()] = prim

    added = []
    for follower, source in followers.items():
        fp, sp = by_name.get(follower), by_name.get(source)
        if fp is None or sp is None:
            continue
        src_drive = UsdPhysics.DriveAPI.Get(sp, 'angular')
        if not src_drive:
            continue
        dst = UsdPhysics.DriveAPI.Apply(fp, 'angular')
        for attr in ('Stiffness', 'Damping', 'MaxForce'):
            src_attr = getattr(src_drive, f'Get{attr}Attr')()
            if src_attr and src_attr.Get() is not None:
                getattr(dst, f'Create{attr}Attr')(src_attr.Get())
        dst.CreateTypeAttr('force')
        added.append(follower)

    if added:
        print(f'added drives to {len(added)} mimic joints: {", ".join(added)}')


def _make_velocity_drives(out_stage, match, UsdPhysics):
    """Convert matching joints from a position drive to a velocity drive.

    The importer gives every joint a position drive with stiffness. That
    is right for the arm and the steering, and wrong for the wheels: a
    stiff position drive fights a speed command, holding the wheel at
    whatever angle it was rather than spinning it. A velocity drive is
    stiffness 0 with damping, which is a torque-limited speed source.

    Damping is carried over from the stiffness the importer chose, so the
    wheels stay in proportion with the rest of the model rather than
    picking up an unrelated magic number.
    """
    if not match:
        return
    changed = []
    for prim in out_stage.Traverse():
        if 'Joint' not in str(prim.GetTypeName()):
            continue
        if match not in prim.GetName():
            continue
        drive = UsdPhysics.DriveAPI.Get(prim, 'angular')
        if not drive:
            continue
        stiff_attr = drive.GetStiffnessAttr()
        stiffness = stiff_attr.Get() if stiff_attr else 0.0
        drive.CreateStiffnessAttr(0.0)
        drive.CreateDampingAttr(float(stiffness or 625.0))
        changed.append(prim.GetName())
    if changed:
        print(f'velocity drives on {len(changed)} joints: {", ".join(changed)}')


def _make_suspension_springs(out_stage, urdf_text, UsdPhysics):
    """Spring and damp the suspension joints, from the URDF's own numbers.

    ranger_wheels.xacro gives each corner a prismatic *_suspension_joint
    with <dynamics damping>, and <gazebo reference> tags springStiffness
    and springReference for gz. The importer knows none of that: it gives a
    prismatic joint a stiff position drive towards 0, which is a rigid
    suspension again. So each one becomes a force drive with the spring's
    stiffness, the joint's damping and the spring's reference as its
    target, which is a linear spring-damper. maxForce is left generous: the
    spring, not the drive, is what should bound the force.
    """
    import re as _re
    springs = {}
    for name, body in _re.findall(
            r'<gazebo[^>]*reference="([^"]*_suspension_joint)"[^>]*>(.*?)</gazebo>', urdf_text, _re.S):
        k = _re.search(r'<springStiffness>\s*([-0-9.eE+]+)', body)
        ref = _re.search(r'<springReference>\s*([-0-9.eE+]+)', body)
        if k and ref:
            springs[name] = [float(k.group(1)), float(ref.group(1)), 0.0]
    for name, body in _re.findall(r'<joint[^>]*name="([^"]*_suspension_joint)"[^>]*>(.*?)</joint>',
                                  urdf_text, _re.S):
        d = _re.search(r'<dynamics[^>]*damping="([-0-9.eE+]+)"', body)
        if name in springs and d:
            springs[name][2] = float(d.group(1))
    if not springs:
        return
    done = []
    for prim in out_stage.Traverse():
        if prim.GetName() not in springs:
            continue
        k, ref, c = springs[prim.GetName()]
        drive = UsdPhysics.DriveAPI.Apply(prim, 'linear')
        drive.CreateTypeAttr('force')
        drive.CreateStiffnessAttr(k)
        drive.CreateDampingAttr(c)
        drive.CreateTargetPositionAttr(ref)
        drive.CreateMaxForceAttr(1.0e5)
        done.append(prim.GetName())
    print(f'suspension springs on {len(done)} joints (k, reference, damping per joint): '
          + ', '.join(f'{n} {springs[n][0]:g} N/m {springs[n][1]:g} m {springs[n][2]:g} N s/m'
                      for n in done[:1]) + (' ...' if len(done) > 1 else ''))


def _set_wheel_friction(stage, mu, UsdPhysics):
    """Bind a physics material to the tyre colliders.

    The importer cannot carry this from the xacro. `ranger_wheels.xacro`
    states rubber-on-floor grip twice -- `<ode><mu>1.5</mu></ode>` inside
    the tyre `<collision>`, and `<mu1>1.2</mu1>` in a `<gazebo reference>`
    block -- and both spellings are gz extensions that a URDF reader is
    entitled to ignore. The spheres therefore arrive with no physics
    material and fall back to PhysX's default 0.5, less than half the
    grip the same xacro gives the gz side. Nothing warns about it; the
    robot simply drives with the wrong tyres.
    """
    if not mu:
        return
    from pxr import UsdShade
    # Under the robot's own prim: a reference to the USD only brings in its
    # defaultPrim, so a material anywhere else would be left behind.
    material = UsdShade.Material.Define(
        stage, stage.GetDefaultPrim().GetPath().AppendPath('TyrePhysics/TyreMaterial'))
    phys = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    phys.CreateStaticFrictionAttr().Set(mu)
    phys.CreateDynamicFrictionAttr().Set(mu)
    phys.CreateRestitutionAttr().Set(0.0)

    bound = []
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if 'tyre' not in path or not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(
            material, bindingStrength=UsdShade.Tokens.weakerThanDescendants,
            materialPurpose='physics')
        bound.append(prim.GetName())
    # Say the count out loud. The prim paths come from the importer and
    # would change without warning if its naming did, and a silent zero
    # here looks exactly like a working run.
    print(f'wheel friction: mu {mu} bound to {len(bound)} tyre colliders')
    if not bound:
        print('  WARNING: no tyre colliders matched; wheels keep PhysX '
              'defaults (0.5)')


def _set_wheel_contact_offsets(stage, contact, rest, UsdPhysics):
    """Author PhysX contact/rest offsets on the tyre colliders.

    These have no dartsim equivalent, so they are one place the two
    simulators can disagree over small obstacles. The importer leaves them
    unset, so they fall back to the scene default -- a contact offset of a
    couple of centimetres, which generates contacts well before touch and
    holds them after. dartsim has no such skin.
    """
    if contact is None and rest is None:
        return
    from pxr import PhysxSchema
    n = 0
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if 'tyre' not in path or not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        px = PhysxSchema.PhysxCollisionAPI.Apply(prim)
        if rest is not None:
            px.CreateRestOffsetAttr().Set(rest)
        if contact is not None:
            px.CreateContactOffsetAttr().Set(contact)
        n += 1
    print(f'wheel contact offsets: contact={contact} rest={rest} on {n} colliders')
    if not n:
        print('  WARNING: no tyre colliders matched; offsets left at scene default')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--output', default=None,
                    help='destination .usd (default: <pkg_share>/usd/ranger_xarm.usd)')
    ap.add_argument('--force', action='store_true',
                    help='convert even if the USD looks up to date')
    ap.add_argument('--fix-base', action='store_true',
                    help='weld the base to the world, matching the gz sim default')
    ap.add_argument('--wheel-mu', type=float, default=1.2,
                    help='friction for the tyre colliders (default 1.2, the '
                         "value ranger_wheels.xacro asks for). The importer "
                         'cannot read it from the xacro, so it is applied '
                         'here; 0 leaves PhysX defaults in place.')
    ap.add_argument('--wheel-contact-offset', type=float, default=None,
                    help='PhysX contact offset for the tyre colliders, in '
                         'metres. Left unset they take the scene default, '
                         'a couple of centimetres, so contacts are '
                         'generated early and held. Set small '
                         '(e.g. 0.002) to make contact closer to the strict '
                         'rigid contact dartsim gives the gz side.')
    ap.add_argument('--wheel-rest-offset', type=float, default=None,
                    help='PhysX rest offset for the tyre colliders, in '
                         'metres. Pair with --wheel-contact-offset; PhysX '
                         'requires contact offset > rest offset.')
    ap.add_argument('--velocity-drive-joints', default='_wheel_joint',
                    help='substring; joints matching it get a velocity drive '
                         '(stiffness 0) instead of a position drive')
    ap.add_argument('xacro_args', nargs='*',
                    help='passed through to xacro, e.g. add_gripper:=true')
    args = ap.parse_args()

    try:
        desc_share = get_package_share_directory('ranger_xarm_description')
        isaac_share = get_package_share_directory('ranger_xarm_isaac')
    except Exception as exc:
        sys.exit(
            f'cannot locate the workspace packages ({exc}).\n'
            "Isaac's python.sh does not source your ROS workspace. Source it\n"
            'first, in the same shell:\n'
            '    source /opt/ros/jazzy/setup.bash && source install/setup.bash\n'
            'then re-run this with the Isaac Sim interpreter ($ISAACSIM_PYTHON_EXE: python.sh in a standalone install).'
        )

    xacro_file = os.path.join(desc_share, 'urdf', 'ranger_xarm.urdf.xacro')
    out_usd = args.output or os.path.join(isaac_share, 'usd', 'ranger_xarm.usd')
    os.makedirs(os.path.dirname(out_usd), exist_ok=True)

    if not args.force and os.path.exists(out_usd):
        if os.path.getmtime(out_usd) > newest_source_mtime(desc_share):
            print(f'up to date, skipping: {out_usd}')
            print('  (--force to rebuild; needed after changing xacro args)')
            return

    urdf_text = resolve_package_uris(expand_xacro(xacro_file, args.xacro_args))
    # The importer wants a file it can resolve mesh paths relative to, so
    # the expanded URDF is written beside the description share tree
    # rather than into a temp dir; package:// resolution depends on it.
    tmp_urdf = os.path.join(os.path.dirname(out_usd), 'ranger_xarm.expanded.urdf')
    with open(tmp_urdf, 'w') as f:
        f.write(add_frame_inertias(urdf_text))

    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from isaac_gpu import one_gpu
    # Kit has to be up before any omni import resolves.
    from isaacsim import SimulationApp
    kit = SimulationApp({'headless': True, **one_gpu()})

    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
    from pxr import Sdf, Usd, UsdPhysics

    # The importer picks its own file name, <usd_path>/<robot>/<robot>.usda,
    # and moves on to <robot>_1 if that exists. Give it a directory of its
    # own, cleared first, so a rebuild cannot leave the old robot in place.
    import_dir = os.path.splitext(out_usd)[0] + '_import'
    shutil.rmtree(import_dir, ignore_errors=True)
    robot_usd = URDFImporter(URDFImporterConfig(
        urdf_path=tmp_urdf,
        usd_path=import_dir,
        # False on purpose. The platform is mostly fixed joints (sensors,
        # gantry, pedestal) and merging them collapses exactly the frames
        # the rest of the stack refers to by name.
        merge_fixed_joints=False,
        # Never left to the importer's default, which welds every robot to
        # the world: the wheels then turn and the base goes nowhere.
        fix_base=args.fix_base or rooted_at_world(urdf_text),
        # One layer holding everything, rather than a layered asset package:
        # the edits below have to reach the colliders and the joints.
        run_asset_transformer=False,
    )).import_urdf()

    stage = Usd.Stage.Open(robot_usd)
    _set_physx_joint_limits(stage, UsdPhysics)
    _set_joint_drives(stage, urdf_text, UsdPhysics)
    _add_mimic_drives(stage, urdf_text, UsdPhysics)
    _make_velocity_drives(stage, args.velocity_drive_joints, UsdPhysics)
    _make_suspension_springs(stage, urdf_text, UsdPhysics)
    _set_wheel_friction(stage, args.wheel_mu, UsdPhysics)
    _set_wheel_contact_offsets(stage, args.wheel_contact_offset,
                               args.wheel_rest_offset, UsdPhysics)
    stage.GetRootLayer().Save()
    roots = [str(p.GetPath()) for p in stage.Traverse()
             if p.HasAPI(UsdPhysics.ArticulationRootAPI)]

    # The path callers asked for: a thin layer over the imported robot.
    if os.path.exists(out_usd):
        os.remove(out_usd)
    layer = Sdf.Layer.CreateNew(out_usd)
    layer.subLayerPaths.append('./' + os.path.relpath(robot_usd, os.path.dirname(out_usd)))
    out_stage = Usd.Stage.Open(layer)
    # defaultPrim and the stage units are read from the root layer only, so
    # they do not come through the sublayer.
    out_stage.SetDefaultPrim(out_stage.GetPrimAtPath(stage.GetDefaultPrim().GetPath()))
    for key in ('metersPerUnit', 'kilogramsPerUnit', 'upAxis'):
        out_stage.SetMetadata(key, stage.GetMetadata(key))
    layer.Save()

    print(f'wrote {out_usd}')
    print(f'articulation root: {", ".join(roots) or "NONE"}')
    if len(roots) != 1:
        print(f'  WARNING: {len(roots)} articulation roots, expected 1: '
              'the robot is in pieces')
    kit.close()


if __name__ == '__main__':
    main()
