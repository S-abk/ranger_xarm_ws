"""The settings of isaac_bringup.py and urdf_to_usd.py, and the logic behind them, without the simulator.

Nothing here imports Isaac Sim, ROS or anything outside the standard
library, so it runs under Isaac's own interpreter (Python 3.11), under the
system's (3.12, the contact relay and the launch files), and in the unit
tests (test/test_isaac_settings.py), which need no simulator.

What it decides:

- the bring-up's command line (build_parser);
- what to set before the simulator is imported, to keep it on one GPU
  (resolve -> Shared.environment) and what SimulationApp is given
  (launch_config);
- the stream's ports, and where the contact reports go (contacts_address);
- pacing to a fixed fraction of real time (Pacer);
- the USD converter's command line and SimulationApp configuration, with
  the same GPU settings (build_converter_parser, resolve_gpu,
  converter_config), and the converter's GPU options for a given bring-up
  command line (converter_gpu_argv; run as a script by the tools that call
  the converter before the bring-up).

With none of the shared-machine settings given, everything here gives what
the bring-up did before they existed: the same SimulationApp configuration,
no environment change, a free-running loop and the same ports.
"""
import argparse
import os
import socket
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

PREFIX = '[ranger_xarm_isaac]'

# Where the contact datagrams go (isaac_contacts.py -> isaac_contact_relay.py).
# By default a Unix socket of the user's and the ROS domain's own. It used to be
# the UDP port below for everyone: with two stacks on one machine the second
# relay could not start, and its simulator's contacts reached the first one.
CONTACTS_DEFAULT = 'private'
CONTACTS_PORT_DEFAULT = 47811
# --contacts-port domain: CONTACTS_PORT_DEFAULT + ROS_DOMAIN_ID, for domains
# up to this one. Above it the port would reach 47998-48020, the range the
# stream extension takes its media port from.
CONTACTS_DOMAIN_MAX = 101

# The stream's signalling port (TCP). The stream extension's own default; the
# bring-up set it in code before it was a setting.
STREAM_PORT_DEFAULT = 49100
# What the bring-up has always printed for the media port: the bottom of the
# extension's range (omni.services.livestream.nvcf: minHostPort).
STREAM_MEDIA_PORT_PRINTED = 47998

LAG_BUDGET_DEFAULT = 1.0
PACE_REPORT_EVERY = 10.0


class SettingsError(ValueError):
    """A setting, or a combination of settings, the bring-up refuses."""


# --------------------------------------------------------------------------
# Command line
# --------------------------------------------------------------------------

def _port(text):
    value = int(text)
    if not 1 <= value <= 65535:
        raise argparse.ArgumentTypeError(f'{value} is not a port (1-65535)')
    return value


def _contacts_port(text):
    if text in ('private', 'domain'):
        return text
    try:
        return _port(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f'{text!r}: "private", "domain" or a port number')


def _non_negative_int(text):
    value = int(text)
    if value < 0:
        raise argparse.ArgumentTypeError(f'{value}: must be 0 or more')
    return value


def _positive_float(text):
    value = float(text)
    if not value > 0:
        raise argparse.ArgumentTypeError(f'{value}: must be more than 0')
    return value


def _non_negative_float(text):
    value = float(text)
    if not value >= 0:
        raise argparse.ArgumentTypeError(f'{value}: must be 0 or more')
    return value


GPU_OPTIONS = ('--gpu', '--restrict-cuda', '--gpu-render', '--gpu-physics')


def add_gpu_arguments(group):
    """The GPU settings, the same for every start of the simulator application:
    the bring-up (build_parser) and the USD converter (build_converter_parser)."""
    group.add_argument('--gpu', type=_non_negative_int, default=None, metavar='N',
                       help='use GPU N only, numbered as nvidia-smi numbers them: rendering '
                            'and physics on N, multi-GPU off. Without it Isaac Sim uses every '
                            'GPU of the machine.')
    group.add_argument('--restrict-cuda', action='store_true',
                       help='with --gpu: also hide every other GPU from CUDA '
                            '(CUDA_VISIBLE_DEVICES) before the simulator starts. Physics is '
                            'then given CUDA device 0, the only one left, and rendering stays '
                            'on N; that split is an assumption not yet checked on a machine '
                            'with several GPUs (--gpu-render, --gpu-physics override it).')
    group.add_argument('--gpu-render', dest='render_gpu', type=_non_negative_int,
                       default=None, metavar='K',
                       help='with --gpu: the render GPU index passed to Isaac Sim, if it is '
                            'not the one --gpu gives (N).')
    group.add_argument('--gpu-physics', dest='physics_gpu', type=_non_negative_int,
                       default=None, metavar='K',
                       help='with --gpu: the physics (CUDA) device index passed to Isaac Sim, '
                            'if it is not the one --gpu gives (N; 0 with --restrict-cuda).')


def build_parser(prog=None, add_help=True):
    ap = argparse.ArgumentParser(prog=prog, add_help=add_help)
    ap.add_argument('--usd', default=None, help='robot USD (default: the generated one)')
    ap.add_argument('--headless', action='store_true')
    ap.add_argument('--stream', action='store_true',
                    help='Headless, with the viewport streamed over WebRTC (Isaac Sim WebRTC '
                         'Streaming Client; the signalling port (TCP, --livestream-port) and the media '
                         'port (UDP, 47998 by default) must reach this machine). For a remote '
                         'machine, e.g. over a VPN: run everything there, view the stream here. '
                         'No authentication: anyone who reaches the ports sees and drives the '
                         'viewport.')
    ap.add_argument('--stream-address', default=os.environ.get('ISAACSIM_STREAM_ADDRESS'),
                    help='The address the streaming client connects to (this machine on the VPN); '
                         'default $ISAACSIM_STREAM_ADDRESS, else local only.')
    ap.add_argument('--stage-path', default='/ranger_xarm')
    ap.add_argument('--commands-topic', default='isaac_joint_commands')
    ap.add_argument('--states-topic', default='isaac_joint_states')
    ap.add_argument('--no-sensors', action='store_true',
                    help='skip the lidars, IMU and cameras. They each cost a render '
                         'product every frame, so turn them off when only the '
                         'control loop matters.')
    ap.add_argument('--physics-dt', type=float, default=None,
                    help='physics timestep in seconds. Isaac defaults to 1/60, '
                         'which is 16.7x coarser than the 1 ms the gz worlds use; '
                         'pass 0.001 to compare like with like.')
    ap.add_argument('--wheel-mu', type=float, default=None,
                    help="friction for the tyre colliders. The URDF importer "
                         "cannot carry the xacro's gz-only friction tags, so "
                         "without this the wheels run on PhysX's default 0.5 "
                         "while the gz side of the same xacro gets 1.2.")
    ap.add_argument('--scene', default=None,
                    help='an environment on top of the ground plane: hospital, office, '
                         'warehouse, warehouse_small, simple_room (NVIDIA samples, referenced from '
                         'the Isaac assets server, see isaac_scenes.py) or a USD path / URL.')
    ap.add_argument('--spawn', default=None,
                    help='x,y,yaw_deg for the robot (world frame); default the origin. Sample '
                         'scenes do not keep the origin clear.')
    ap.add_argument('--no-contacts', action='store_true',
                    help='do not report what the robot touches (isaac_contacts.py; '
                         'published as /ground_truth/contacts by isaac_contact_relay.py).')
    ap.add_argument('--contacts-port', type=_contacts_port, default=CONTACTS_DEFAULT,
                    help='where the contacts go on this machine; the relay '
                         '(control.launch.py contacts_port:=) must use the same. The default, '
                         '"private", is a socket named after the user and ROS_DOMAIN_ID, so '
                         'stacks side by side do not share it. Or a UDP port; "domain" gives '
                         f'{CONTACTS_PORT_DEFAULT} + ROS_DOMAIN_ID (domains 0-{CONTACTS_DOMAIN_MAX}; '
                         f'{CONTACTS_PORT_DEFAULT} with no domain set), so stacks on different '
                         'domains do not share it.')
    ap.add_argument('--wheel-damping', type=float, default=0.0,
                    help='damping of the wheel velocity drives, USD units (per degree). '
                         '0 keeps the converter\'s 625. Raising it (10000, or a force '
                         'drive at 1500) did NOT stop a parked robot rolling back down an '
                         'incline (~20 mm/s either way); ranger_4wis_controller.py\'s '
                         'parking brake does.')
    ap.add_argument('--wheel-max-torque', type=float, default=22.0,
                    help='torque limit of each wheel drive, N m. The Ranger Mini 2.0 '
                         'datasheet gives 22 N m per drive motor (the 3.0 manual lists '
                         '350 W and a 1:4.428 reduction but no torque; 350 W at the 2 m/s '
                         'top speed is ~17.5 N m at the wheel). The URDF\'s 60 N m is a gz '
                         'setting. 0 keeps the USD\'s.')
    ap.add_argument('--wheel-drive-type', choices=('keep', 'force', 'acceleration'),
                    default='keep',
                    help='drive type for the wheel joints; the converter gives acceleration '
                         'drives, whose torque scales with the joint\'s effective inertia.')
    ap.add_argument('--steer-damping', type=float, default=6.6,
                    help='damping of the steering position drives, USD units (per degree; '
                         'PhysX reads 57.3x that per radian). The converter gives '
                         'stiffness 625 with damping 0.05, a damping ratio of ~0.008 on '
                         'these acceleration drives: the knuckles rang at every target '
                         'change. 6.6 is about critical. 0 keeps the USD\'s.')
    ap.add_argument('--print-drives', action='store_true',
                    help='after the first physics steps, print the wheel and steering '
                         'drive gains and effort limits PhysX actually runs with.')

    # The names below share no prefix with an option that existed before them,
    # so an abbreviation that worked then (argparse accepts unique prefixes,
    # e.g. --phys for --physics-dt) still works (test_isaac_settings.py).
    shared = ap.add_argument_group(
        'on a machine shared with other people',
        'All off by default; see "On a machine shared with other people" in the README.')
    add_gpu_arguments(shared)
    shared.add_argument('--real-time-factor', type=_positive_float, default=None, metavar='F',
                        help='hold simulated time to F times real time (0.5: half speed) by '
                             'sleeping after each step. Without it the simulator runs as fast '
                             'as it can, so its speed depends on how busy the machine is.')
    shared.add_argument('--lag-budget', type=_non_negative_float, default=None, metavar='S',
                        help='with --real-time-factor: how many seconds of lag behind the '
                             'target are made up by running unpaced; a lag that grows beyond '
                             'that is dropped whole and pacing goes on from there. '
                             f'Default {LAG_BUDGET_DEFAULT:g}. 0 never runs faster than F, which '
                             'is what a person driving the robot in the loop needs.')
    shared.add_argument('--livestream-port', dest='stream_port', type=_port,
                        default=STREAM_PORT_DEFAULT, metavar='P',
                        help='with --stream: the signalling port (TCP).')
    shared.add_argument('--livestream-media-port', dest='stream_media_port', type=_port,
                        default=None, metavar='P',
                        help='with --stream: the media port (UDP). Default: the extension picks '
                             'one from 47998-48020.')
    shared.add_argument('--livestream-http-port', dest='stream_http_port', type=_port,
                        default=None, metavar='P',
                        help='with --stream: the port of the stream extension\'s HTTP service '
                             '(TCP, all interfaces). Default: 8011, or a random free one in '
                             '8000-8100 if that is taken.')
    return ap


# --------------------------------------------------------------------------
# What the settings resolve to
# --------------------------------------------------------------------------

@dataclass
class Shared:
    """The shared-machine settings, checked and resolved."""
    given: bool = False                    # any shared-machine setting given
    gpu: Optional[int] = None
    render_gpu: Optional[int] = None
    physics_gpu: Optional[int] = None
    restrict_cuda: bool = False
    environment: Dict[str, str] = field(default_factory=dict)
    config: Dict[str, object] = field(default_factory=dict)   # added to SimulationApp's
    contacts_address: object = None        # see contacts_address()
    domain: Optional[str] = None
    stream_settings: Dict[str, object] = field(default_factory=dict)  # carb settings
    stream_ports_to_check: List[Tuple[int, str, str, str]] = field(default_factory=list)
    real_time_factor: Optional[float] = None
    lag_budget: Optional[float] = None


def shared_settings_given(args):
    return (args.gpu is not None or args.restrict_cuda or args.render_gpu is not None
            or args.physics_gpu is not None or args.real_time_factor is not None
            or args.lag_budget is not None or args.stream_port != STREAM_PORT_DEFAULT
            or args.stream_media_port is not None or args.stream_http_port is not None
            or args.contacts_port != CONTACTS_DEFAULT)


def contacts_port(value, environ):
    """The contacts' UDP port for a --contacts-port / contacts_port:= value.

    A number is used as given. "domain" is CONTACTS_PORT_DEFAULT plus
    ROS_DOMAIN_ID; with ROS_DOMAIN_ID unset or empty that is domain 0, ROS's
    own default, so the port is CONTACTS_PORT_DEFAULT.
    """
    if value != 'domain':
        try:
            port = int(value)
        except (TypeError, ValueError):
            raise SettingsError(f'contacts port {value!r}: a port number or "domain"')
        if not 1 <= port <= 65535:
            raise SettingsError(f'contacts port {port} is not a port (1-65535)')
        return port
    text = (environ.get('ROS_DOMAIN_ID') or '').strip()
    if not text:
        return CONTACTS_PORT_DEFAULT
    try:
        domain = int(text)
    except ValueError:
        raise SettingsError(f'contacts port "domain": ROS_DOMAIN_ID={text!r} is not a number')
    if not 0 <= domain <= CONTACTS_DOMAIN_MAX:
        raise SettingsError(
            f'contacts port "domain": ROS_DOMAIN_ID={domain} is outside '
            f'0-{CONTACTS_DOMAIN_MAX}, where the derived port would run into the stream\'s '
            f'47998-48020; give the port as a number instead')
    return CONTACTS_PORT_DEFAULT + domain


def contacts_address(value, environ):
    """The socket address for a --contacts-port / contacts_port:= value: a
    string (abstract Unix socket, no file) for "private", else (host, port)."""
    if value != 'private':
        return ('127.0.0.1', contacts_port(value, environ))
    text = (environ.get('ROS_DOMAIN_ID') or '').strip() or '0'
    try:
        domain = int(text)
    except ValueError:
        raise SettingsError(f'contacts: ROS_DOMAIN_ID={text!r} is not a number')
    return f'\0ranger_xarm_contacts/{os.getuid()}/{domain}'


def contacts_socket(address):
    """An unbound, non-blocking datagram socket for such an address."""
    family = socket.AF_UNIX if isinstance(address, str) else socket.AF_INET
    sock = socket.socket(family, socket.SOCK_DGRAM)
    sock.setblocking(False)
    return sock


def contacts_text(address):
    """The address as printed."""
    return address[1:] if isinstance(address, str) else 'udp %s:%d' % address


def resolve(args, environ):
    """Check the shared-machine settings and work out what they pass on.

    Raises SettingsError for a combination the bring-up refuses. With none of
    them given, the result changes nothing: no environment, no configuration
    keys, the default ports, no pacing.
    """
    s = Shared(given=shared_settings_given(args))
    s.domain = environ.get('ROS_DOMAIN_ID') or None
    _resolve_gpu(args, environ, s)

    if args.lag_budget is not None and args.real_time_factor is None:
        raise SettingsError('--lag-budget needs --real-time-factor')
    s.real_time_factor = args.real_time_factor
    if args.real_time_factor is not None:
        s.lag_budget = LAG_BUDGET_DEFAULT if args.lag_budget is None else args.lag_budget

    s.contacts_address = contacts_address(args.contacts_port, environ)

    stream_given = (args.stream_port != STREAM_PORT_DEFAULT or args.stream_media_port is not None
                    or args.stream_http_port is not None)
    if stream_given and not args.stream:
        raise SettingsError('--livestream-port, --livestream-media-port and --livestream-http-port '
                            'need --stream')
    if args.stream:
        s.stream_settings['/app/livestream/port'] = args.stream_port
        s.stream_ports_to_check.append(
            (args.stream_port, 'tcp', 'stream signalling', '--livestream-port'))
        if args.stream_media_port is not None:
            p = args.stream_media_port
            s.stream_settings.update({'/app/livestream/fixedHostPort': p,
                                      '/app/livestream/minHostPort': p,
                                      '/app/livestream/maxHostPort': p})
            s.stream_ports_to_check.append((p, 'udp', 'stream media', '--livestream-media-port'))
        if args.stream_http_port is not None:
            p = args.stream_http_port
            s.stream_settings.update({
                '/exts/omni.services.transport.server.http/port': p,
                # otherwise the extension moves to a random port when P is taken
                '/exts/omni.services.transport.server.http/allow_port_range': False})
            s.stream_ports_to_check.append((p, 'tcp', 'stream HTTP service',
                                            '--livestream-http-port'))
        tcp = [p for p, proto, _, _ in s.stream_ports_to_check if proto == 'tcp']
        if len(tcp) != len(set(tcp)):
            raise SettingsError('--livestream-port and --livestream-http-port must differ')
    return s


def gpu_settings_given(args):
    return (args.gpu is not None or args.restrict_cuda or args.render_gpu is not None
            or args.physics_gpu is not None)


def resolve_gpu(args, environ):
    """The GPU settings alone, for a start that has no other settings (the
    USD converter). The same checks and mapping as resolve()."""
    s = Shared(given=gpu_settings_given(args))
    _resolve_gpu(args, environ, s)
    return s


def _resolve_gpu(args, environ, s):
    if args.gpu is None:
        for flag, value in (('--restrict-cuda', args.restrict_cuda),
                            ('--gpu-render', args.render_gpu is not None),
                            ('--gpu-physics', args.physics_gpu is not None)):
            if value:
                raise SettingsError(f'{flag} needs --gpu')
    else:
        n = args.gpu
        order = environ.get('CUDA_DEVICE_ORDER')
        if order not in (None, '', 'PCI_BUS_ID'):
            raise SettingsError(
                f'CUDA_DEVICE_ORDER={order} is set: CUDA would number the GPUs differently '
                'from nvidia-smi. Unset it; --gpu sets PCI_BUS_ID')
        visible = environ.get('CUDA_VISIBLE_DEVICES')
        if visible not in (None, '') and not (args.restrict_cuda and visible == str(n)):
            raise SettingsError(
                f'CUDA_VISIBLE_DEVICES={visible} is already set: with it the CUDA device '
                'numbers are not nvidia-smi\'s. Unset it, or use --restrict-cuda, which sets '
                f'it to {n}')
        s.gpu = n
        s.restrict_cuda = args.restrict_cuda
        s.environment['CUDA_DEVICE_ORDER'] = 'PCI_BUS_ID'
        if args.restrict_cuda:
            s.environment['CUDA_VISIBLE_DEVICES'] = str(n)
        s.render_gpu = n if args.render_gpu is None else args.render_gpu
        if args.physics_gpu is not None:
            s.physics_gpu = args.physics_gpu
        else:
            s.physics_gpu = 0 if args.restrict_cuda else n
        s.config = {'active_gpu': s.render_gpu, 'physics_gpu': s.physics_gpu,
                    'multi_gpu': False, 'max_gpu_count': 1}


def launch_config(args, shared):
    """The SimulationApp configuration.

    With no GPU setting this is exactly what the bring-up has always passed;
    SimulationApp's own defaults (multi_gpu on, physics on GPU 0, no limit on
    the number of GPUs) then apply.
    """
    config = {
        'renderer': 'RaytracedLighting',
        'headless': args.headless or args.stream,
        # streamed: keep the UI (headless hides it by default), sized as in
        # NVIDIA's standalone livestream sample
        **({'hide_ui': False, 'width': 1280, 'height': 720,
            'window_width': 1920, 'window_height': 1080} if args.stream else {}),
    }
    config.update(shared.config)
    # Stream settings other than the defaults go on the command line, so they
    # are in place before the extension loads (the default signalling port
    # is set by enable_livestream, as it always was).
    extra = [f'--{key}={_carb_value(value)}' for key, value in shared.stream_settings.items()
             if not (key == '/app/livestream/port' and value == STREAM_PORT_DEFAULT)]
    if extra:
        config['extra_args'] = extra
    return config


def _carb_value(value):
    if isinstance(value, bool):
        return 'true' if value else 'false'
    return str(value)


def stream_line(address, args):
    """The line printed when the stream starts."""
    media = (args.stream_media_port if args.stream_media_port is not None
             else STREAM_MEDIA_PORT_PRINTED)
    line = (f'{PREFIX} livestream on {address or "this machine"}: '
            f'TCP {args.stream_port}, UDP {media}')
    if args.stream_http_port is not None:
        line += f', HTTP TCP {args.stream_http_port}'
    return line


def _gpu_text(shared):
    if shared.gpu is None:
        return 'GPU not confined (Isaac Sim uses every GPU)'
    return (f'GPU {shared.gpu}: render {shared.render_gpu}, physics {shared.physics_gpu}, '
            'multi-GPU off, max 1 GPU; '
            + ' '.join(f'{k}={v}' for k, v in sorted(shared.environment.items())))


def confinement_line(args, shared):
    """One line saying what the bring-up was told to use."""
    gpu = _gpu_text(shared)
    domain = f'ROS domain {shared.domain}' if shared.domain else 'ROS domain unset (0)'
    contacts = ('contacts off' if args.no_contacts
                else f'contacts {contacts_text(shared.contacts_address)}')
    if args.stream:
        media = (args.stream_media_port if args.stream_media_port is not None
                 else '47998-48020 (extension)')
        http = (args.stream_http_port if args.stream_http_port is not None
                else '8011 or 8000-8100 (extension)')
        stream = f'stream tcp {args.stream_port}, udp {media}, http {http}'
    else:
        stream = 'no stream'
    if shared.real_time_factor is None:
        pace = 'pace free-running'
    else:
        pace = (f'pace {shared.real_time_factor:g} of real time, '
                f'lag budget {shared.lag_budget:g} s')
    return f'{PREFIX} told to use: {gpu}; {domain}; {contacts}; {stream}; {pace}'


# --------------------------------------------------------------------------
# The USD converter (urdf_to_usd.py): it starts the simulator application too
# --------------------------------------------------------------------------

def build_converter_parser(prog=None):
    """urdf_to_usd.py's command line: its own options, the GPU settings, and
    the xacro arguments (name:=value) as one run of positional arguments,
    which, as before, go after all the options or before all of them."""
    ap = argparse.ArgumentParser(prog=prog)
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
    # The converter starts the simulator application, so on a shared machine
    # it needs the bring-up's GPU settings: the same options, by the same code.
    add_gpu_arguments(ap.add_argument_group(
        'on a machine shared with other people',
        'All off by default; give the converter the same GPU settings as the bring-up.'))
    return ap


def converter_config(shared):
    """The converter's SimulationApp configuration: what it always passed,
    plus the GPU keys when a GPU setting is given."""
    return {'headless': True, **shared.config}


def converter_line(shared):
    """One line saying what the converter was told to use."""
    return f'{PREFIX} urdf_to_usd told to use: {_gpu_text(shared)}'


def converter_gpu_argv(bringup_argv):
    """The converter's GPU options for a bring-up command line.

    The bring-up's arguments are parsed by the bring-up's own parser, so every
    form it accepts (--gpu=1, an abbreviation such as --restrict) gives the
    converter the same setting. Returns normalised options, empty when the
    bring-up is given no GPU setting. A command line the bring-up would
    refuse raises SystemExit (argparse) or SettingsError.
    """
    # No help option here: argparse would print the help to stdout and exit 0
    # (for -h, --help and forms such as -hgpu), and a caller would take that
    # text for the converter's options. Without it, those are errors (exit 2).
    args = build_parser(prog='ISAAC_ARGS', add_help=False).parse_args(list(bringup_argv))
    resolve_gpu(args, {})                       # the same refusals, environment aside
    return gpu_argv(args)


def gpu_argv(args):
    """The GPU options in parsed arguments, normalised (empty when none)."""
    out = []
    if args.gpu is not None:
        out += ['--gpu', str(args.gpu)]
    if args.restrict_cuda:
        out.append('--restrict-cuda')
    if args.render_gpu is not None:
        out += ['--gpu-render', str(args.render_gpu)]
    if args.physics_gpu is not None:
        out += ['--gpu-physics', str(args.physics_gpu)]
    return out


# --------------------------------------------------------------------------
# Ports
# --------------------------------------------------------------------------

def try_bind(port, proto):
    """True if this process could bind the port on every interface now."""
    kind = socket.SOCK_STREAM if proto == 'tcp' else socket.SOCK_DGRAM
    sock = socket.socket(socket.AF_INET, kind)
    try:
        if proto == 'tcp':
            # a socket in TIME_WAIT does not make the port busy; a listener does
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(('0.0.0.0', port))
        return True
    except OSError:
        return False
    finally:
        sock.close()


def first_busy(ports, bind=try_bind):
    """The first (port, proto, role, flag) that cannot be bound, else None."""
    for entry in ports:
        port, proto = entry[0], entry[1]
        if not bind(port, proto):
            return entry
    return None


def busy_message(entry):
    port, proto, role, flag = entry
    return (f'port {port}/{proto} ({role}) is in use on this machine; '
            f'choose another with {flag}')


# --------------------------------------------------------------------------
# Pacing
# --------------------------------------------------------------------------

class Pacer:
    """Hold simulated time to a fixed fraction of real time.

    Call after_step(sim_time) after every simulation step. It sleeps until
    the wall-clock time at which that much simulated time is due:

        deadline = anchor_wall + (sim_time - anchor_sim) / factor

    so the next step never starts while the simulation is ahead of factor x
    real time, counted from the anchor.

    Falling behind: a lag of up to lag_budget seconds is made up (no sleep
    until back on schedule; the simulation runs faster than factor for that
    long). A lag of more than lag_budget is dropped: the anchor moves so the
    deadline is now, the drop is counted and its seconds summed. With
    lag_budget 0 nothing is ever made up.

    Simulated time going backwards (a reset) takes a new anchor and logs one
    line. Simulated time standing still (a pause) takes a new anchor
    silently: a pause is not lag, and nothing is made up after it. Every
    report_every seconds of wall-clock time one line reports the
    fraction achieved over that window and the running totals (fraction since
    the start, lag drops and dropped seconds in all), so the last such line
    is the summary when the process is stopped by a signal. close(), called
    when the simulator closes normally, logs the total once more.
    """

    def __init__(self, factor, lag_budget, clock, sleep, log=print,
                 report_every=PACE_REPORT_EVERY):
        if not factor > 0:
            raise ValueError('factor must be more than 0')
        if not lag_budget >= 0:
            raise ValueError('lag_budget must be 0 or more')
        self.factor = factor
        self.lag_budget = lag_budget
        self.clock = clock
        self.sleep = sleep
        self.log = log
        self.report_every = report_every
        self.anchor_wall = None
        self.anchor_sim = None
        self.last_sim = None
        self.drops = 0
        self.dropped = 0.0
        self.start_wall = None
        self.sim_total = 0.0          # simulated seconds paced, over all anchors
        self._window = None           # (wall, sim_total) at the window's start

    def _anchor(self, wall, sim):
        self.anchor_wall = wall
        self.anchor_sim = sim

    def after_step(self, sim_time):
        """Sleep as needed after a step that reached sim_time; return the sleep."""
        now = self.clock()
        if self.anchor_wall is None:
            self._anchor(now, sim_time)
            self.last_sim = sim_time
            self.start_wall = now
            self._window = (now, 0.0)
            return 0.0
        if sim_time < self.last_sim:
            self.log(f'{PREFIX} pace: simulated time went back from {self.last_sim:.3f} s '
                     f'to {sim_time:.3f} s; pacing from here')
            self._anchor(now, sim_time)
            self.last_sim = sim_time
            return 0.0
        if sim_time == self.last_sim:
            # Simulated time stood still (the timeline is paused): pace from
            # here, so the pause is neither lag nor a drop, and nothing is
            # made up after it. The paused time still counts as wall-clock
            # time in the fraction achieved.
            self._anchor(now, sim_time)
            self._maybe_report()
            return 0.0
        self.sim_total += sim_time - self.last_sim
        self.last_sim = sim_time
        deadline = self.anchor_wall + (sim_time - self.anchor_sim) / self.factor
        lag = now - deadline
        slept = 0.0
        if lag > self.lag_budget:
            self.drops += 1
            self.dropped += lag
            self.anchor_wall += lag              # the deadline is now
        elif lag < 0:
            slept = -lag
            self.sleep(slept)
        self._maybe_report()
        return slept

    def _maybe_report(self):
        now = self.clock()
        w_wall, w_sim = self._window
        if now - w_wall < self.report_every:
            return
        window = (self.sim_total - w_sim) / (now - w_wall)
        total_wall = now - self.start_wall
        total = self.sim_total / total_wall if total_wall > 0 else 0.0
        self.log(f'{PREFIX} pace: target {self.factor:.2f}, achieved {window:.2f} over the '
                 f'last {now - w_wall:.1f} s; since start {total:.2f} over {total_wall:.1f} s, '
                 f'lag drops {self.drops} ({self.dropped:.2f} s dropped) in all')
        self._window = (now, self.sim_total)

    def _line(self, label, wall, sim, drops, dropped):
        achieved = sim / wall if wall > 0 else 0.0
        return (f'{PREFIX} {label}: target {self.factor:.2f}, achieved {achieved:.2f} over '
                f'{wall:.1f} s, lag drops {drops} ({dropped:.2f} s dropped)')

    def summary(self):
        if self.start_wall is None:
            return f'{PREFIX} pace total: no steps paced'
        return (self._line('pace total', self.clock() - self.start_wall, self.sim_total,
                           self.drops, self.dropped)
                + f', lag budget {self.lag_budget:g} s')

    def close(self):
        self.log(self.summary())


# --------------------------------------------------------------------------
# For the shell scripts that run the converter before the bring-up
# --------------------------------------------------------------------------

def main(argv=None):
    """python3 isaac_settings.py converter-gpu-args [isaac_bringup.py arguments...]

    Prints, on one line, the GPU options the converter must be given for
    those bring-up arguments (nothing when there is no GPU setting). Exits 2
    with a message for arguments the bring-up would refuse.
    """
    import sys
    argv = sys.argv[1:] if argv is None else list(argv)
    if not argv or argv[0] != 'converter-gpu-args':
        sys.exit('usage: isaac_settings.py converter-gpu-args [isaac_bringup.py arguments...]')
    rest = argv[1:]
    # argparse would print help to stdout and exit 0, which a caller would
    # read as the converter's options.
    if any(t == '-h' or (len(t) > 4 and '--help'.startswith(t)) for t in rest):
        print('ISAAC_ARGS: --help is not a setting', file=sys.stderr)
        sys.exit(2)
    try:
        print(' '.join(converter_gpu_argv(rest)))
    except SettingsError as exc:
        print(f'ISAAC_ARGS: {exc}', file=sys.stderr)
        sys.exit(2)


if __name__ == '__main__':
    main()
