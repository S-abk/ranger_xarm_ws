"""Unit tests for scripts/isaac_settings.py. They need no simulator and no ROS."""
import os
import re
import socket
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import isaac_settings as s  # noqa: E402


def parse(*argv, environ=None):
    args = s.build_parser().parse_args(list(argv))
    return args, s.resolve(args, {} if environ is None else environ)


# ---------------------------------------------------------------------------
# INV-1: with no new setting, what the bring-up did before
# ---------------------------------------------------------------------------

# The arguments isaac_bringup.py accepted before this module, with their
# defaults (read from its parser on main): (option, dest, default).
TODAYS_ARGUMENTS = [
    ('--usd', 'usd', None),
    ('--headless', 'headless', False),
    ('--stream', 'stream', False),
    ('--stream-address', 'stream_address', None),     # from $ISAACSIM_STREAM_ADDRESS
    ('--stage-path', 'stage_path', '/ranger_xarm'),
    ('--commands-topic', 'commands_topic', 'isaac_joint_commands'),
    ('--states-topic', 'states_topic', 'isaac_joint_states'),
    ('--no-sensors', 'no_sensors', False),
    ('--physics-dt', 'physics_dt', None),
    ('--wheel-mu', 'wheel_mu', None),
    ('--scene', 'scene', None),
    ('--spawn', 'spawn', None),
    ('--no-contacts', 'no_contacts', False),
    ('--contacts-port', 'contacts_port', 'private'),   # was UDP 47811
    ('--wheel-damping', 'wheel_damping', 0.0),
    ('--wheel-max-torque', 'wheel_max_torque', 22.0),
    ('--wheel-drive-type', 'wheel_drive_type', 'keep'),
    ('--steer-damping', 'steer_damping', 6.6),
    ('--print-drives', 'print_drives', False),
]

# The SimulationApp configuration isaac_bringup.py built before this module.
TODAY_GUI = {'renderer': 'RaytracedLighting', 'headless': False}
TODAY_HEADLESS = {'renderer': 'RaytracedLighting', 'headless': True}
TODAY_STREAM = {'renderer': 'RaytracedLighting', 'headless': True, 'hide_ui': False,
                'width': 1280, 'height': 720, 'window_width': 1920, 'window_height': 1080}


def test_todays_arguments_and_defaults_unchanged(monkeypatch):
    monkeypatch.delenv('ISAACSIM_STREAM_ADDRESS', raising=False)
    actions = {a.dest: a for a in s.build_parser()._actions}
    for option, dest, default in TODAYS_ARGUMENTS:
        assert dest in actions, option
        assert actions[dest].option_strings == [option]
        assert actions[dest].default == default, option
    assert actions['wheel_drive_type'].choices == ('keep', 'force', 'acceleration')


def test_todays_values_still_parse():
    args = s.build_parser().parse_args([
        '--usd', 'x.usd', '--headless', '--stage-path', '/r', '--physics-dt', '0.001',
        '--wheel-mu', '1.2', '--contacts-port', '5000', '--wheel-drive-type', 'force',
        '--spawn', '1,2,90', '--scene', 'office'])
    assert args.contacts_port == 5000 and isinstance(args.contacts_port, int)
    assert args.physics_dt == 0.001 and args.wheel_mu == 1.2


def test_todays_abbreviations_still_mean_the_same():
    # argparse accepts any prefix that names one option only. Every prefix that
    # named one of today's options must still name it: no new option may start
    # with it.
    todays = [option for option, _, _ in TODAYS_ARGUMENTS]
    new = [o for a in s.build_parser()._actions for o in a.option_strings
           if o not in todays and o not in ('-h', '--help')]
    assert new
    for option in todays:
        for n in range(3, len(option)):
            prefix = option[:n]
            if [o for o in todays if o.startswith(prefix)] == [option]:
                clashes = [o for o in new if o.startswith(prefix)]
                assert not clashes, f'{prefix} meant {option}; now also {clashes}'
    args = s.build_parser().parse_args(['--phys', '0.001', '--stream-', 'host'])
    assert args.physics_dt == 0.001 and args.stream_address == 'host'


@pytest.mark.parametrize('argv, today', [
    ((), TODAY_GUI),
    (('--headless',), TODAY_HEADLESS),
    (('--stream',), TODAY_STREAM),
    (('--stream', '--headless'), TODAY_STREAM),
])
def test_config_without_new_settings_is_todays(argv, today):
    args, shared = parse(*argv)
    config = s.launch_config(args, shared)
    assert config == today
    assert list(config) == list(today)        # key for key, in order


@pytest.mark.parametrize('argv', [(), ('--headless',), ('--stream',), ('--no-contacts',)])
def test_nothing_else_changes_without_new_settings(argv):
    environ = {'ROS_DOMAIN_ID': '7', 'CUDA_VISIBLE_DEVICES': '3'}  # left alone without --gpu
    args, shared = parse(*argv, environ=environ)
    assert not shared.given
    assert shared.environment == {}
    assert shared.config == {}
    assert shared.real_time_factor is None and shared.lag_budget is None
    assert shared.contacts_address == f'\0ranger_xarm_contacts/{os.getuid()}/7'


def test_default_stream_ports_and_line():
    args, shared = parse('--stream')
    assert shared.stream_settings == {'/app/livestream/port': 49100}
    assert shared.stream_ports_to_check == [(49100, 'tcp', 'stream signalling', '--livestream-port')]
    assert 'extra_args' not in s.launch_config(args, shared)
    # what the bring-up printed before
    assert s.stream_line(None, args) == \
        '[ranger_xarm_isaac] livestream on this machine: TCP 49100, UDP 47998'


# ---------------------------------------------------------------------------
# INV-2: one GPU
# ---------------------------------------------------------------------------

def test_gpu_without_restriction():
    args, shared = parse('--headless', '--gpu', '2')
    assert shared.environment == {'CUDA_DEVICE_ORDER': 'PCI_BUS_ID'}
    config = s.launch_config(args, shared)
    assert config == {**TODAY_HEADLESS, 'active_gpu': 2, 'physics_gpu': 2,
                      'multi_gpu': False, 'max_gpu_count': 1}


def test_gpu_with_restriction():
    args, shared = parse('--headless', '--gpu', '2', '--restrict-cuda')
    assert shared.environment == {'CUDA_DEVICE_ORDER': 'PCI_BUS_ID', 'CUDA_VISIBLE_DEVICES': '2'}
    config = s.launch_config(args, shared)
    # rendering by nvidia-smi's number, physics on the only CUDA device left (assumption,
    # see the README; the overrides exist for when it does not hold)
    assert config['active_gpu'] == 2 and config['physics_gpu'] == 0
    assert config['multi_gpu'] is False and config['max_gpu_count'] == 1


def test_gpu_overrides():
    _, shared = parse('--gpu', '2', '--restrict-cuda', '--gpu-render', '0', '--gpu-physics', '1')
    assert (shared.render_gpu, shared.physics_gpu) == (0, 1)
    assert shared.config['active_gpu'] == 0 and shared.config['physics_gpu'] == 1


def test_gpu_accepts_matching_restriction_already_set():
    _, shared = parse('--gpu', '1', '--restrict-cuda',
                      environ={'CUDA_VISIBLE_DEVICES': '1', 'CUDA_DEVICE_ORDER': 'PCI_BUS_ID'})
    assert shared.environment['CUDA_VISIBLE_DEVICES'] == '1'


@pytest.mark.parametrize('argv, environ, words', [
    (('--restrict-cuda',), {}, '--restrict-cuda needs --gpu'),
    (('--gpu-render', '1'), {}, '--gpu-render needs --gpu'),
    (('--gpu-physics', '1'), {}, '--gpu-physics needs --gpu'),
    (('--gpu', '1'), {'CUDA_VISIBLE_DEVICES': '1'}, 'CUDA_VISIBLE_DEVICES=1 is already set'),
    (('--gpu', '1', '--restrict-cuda'), {'CUDA_VISIBLE_DEVICES': '0'},
     'CUDA_VISIBLE_DEVICES=0 is already set'),
    (('--gpu', '1'), {'CUDA_DEVICE_ORDER': 'FASTEST_FIRST'}, 'CUDA_DEVICE_ORDER=FASTEST_FIRST'),
])
def test_gpu_refusals(argv, environ, words):
    with pytest.raises(s.SettingsError, match=re.escape(words)):
        parse(*argv, environ=environ)


@pytest.mark.parametrize('argv', [('--gpu', '-1'), ('--gpu-render', '-2'), ('--gpu', 'x')])
def test_gpu_bad_values_rejected_by_parser(argv):
    with pytest.raises(SystemExit):
        s.build_parser().parse_args(list(argv))


def test_confinement_line():
    args, shared = parse('--headless', '--gpu', '1', '--restrict-cuda', '--real-time-factor',
                         '0.5', '--contacts-port', 'domain', environ={'ROS_DOMAIN_ID': '83'})
    assert shared.given
    assert s.confinement_line(args, shared) == (
        '[ranger_xarm_isaac] told to use: GPU 1: render 1, physics 0, multi-GPU off, '
        'max 1 GPU; CUDA_DEVICE_ORDER=PCI_BUS_ID CUDA_VISIBLE_DEVICES=1; ROS domain 83; '
        'contacts udp 127.0.0.1:47894; no stream; pace 0.5 of real time, lag budget 1 s')


def test_confinement_line_without_gpu_and_budget_zero():
    args, shared = parse('--real-time-factor', '0.25', '--lag-budget', '0')
    line = s.confinement_line(args, shared)
    assert 'GPU not confined' in line and 'ROS domain unset (0)' in line
    assert 'pace 0.25 of real time, lag budget 0 s' in line


# ---------------------------------------------------------------------------
# INV-3: pacing, with a fake clock
# ---------------------------------------------------------------------------

class FakeClock:
    def __init__(self):
        self.t = 100.0
        self.slept = []

    def __call__(self):
        return self.t

    def sleep(self, d):
        assert d >= 0
        self.slept.append(d)
        self.t += d


def run(pacer, clock, step_costs, dt):
    """Step the simulation dt at a time; step k costs step_costs[k] wall seconds.

    Returns, for every step, (sim since anchor, wall since anchor) at the
    moment the next step may start.
    """
    sim = 0.0
    pacer.after_step(sim)
    seen = []
    for cost in step_costs:
        clock.t += cost
        sim += dt
        pacer.after_step(sim)
        seen.append((sim - pacer.anchor_sim, clock.t - pacer.anchor_wall))
    return seen


@pytest.mark.parametrize('budget', [1.0, 0.0])
def test_never_ahead_of_target(budget):
    clock, logs = FakeClock(), []
    p = s.Pacer(0.5, budget, clock, clock.sleep, log=logs.append)
    costs = [0.001] * 500 + [0.3] * 20 + [0.001] * 500      # fast, a slow patch, fast again
    for sim, wall in run(p, clock, costs, 1 / 60):
        assert sim <= 0.5 * wall + 1e-9


def test_fast_steps_are_slowed_to_the_factor():
    clock = FakeClock()
    p = s.Pacer(0.5, 1.0, clock, clock.sleep, log=lambda _: None)
    run(p, clock, [0.001] * 600, 1 / 60)              # 10 s of sim
    assert clock.t - 100.0 == pytest.approx(20.0, abs=1e-6)
    assert p.drops == 0


def test_lag_within_budget_is_made_up():
    clock = FakeClock()
    p = s.Pacer(1.0, 1.0, clock, clock.sleep, log=lambda _: None)
    # one 0.8 s stall, then fast steps: the next steps do not sleep until back on schedule
    run(p, clock, [0.8] + [0.001] * 120, 0.01)
    assert p.drops == 0
    # 1.21 s of sim (121 steps of 10 ms) in 1.21 s of wall: the stall was made up
    assert clock.t - 100.0 == pytest.approx(1.21, abs=1e-6)


def test_lag_beyond_budget_is_dropped():
    clock = FakeClock()
    p = s.Pacer(1.0, 1.0, clock, clock.sleep, log=lambda _: None)
    run(p, clock, [3.0] + [0.001] * 100, 0.01)
    assert p.drops == 1
    assert p.dropped == pytest.approx(2.99, abs=1e-9)
    # after the drop the schedule starts at the stall's end: 100 steps of 10 ms take 1 s
    assert clock.t - 100.0 == pytest.approx(3.0 + 1.0, abs=1e-6)


def test_zero_budget_never_bursts():
    clock = FakeClock()
    p = s.Pacer(1.0, 0.0, clock, clock.sleep, log=lambda _: None)
    run(p, clock, [0.8] + [0.001] * 100, 0.01)
    assert p.drops == 1 and p.dropped == pytest.approx(0.79, abs=1e-9)
    # nothing made up: after the stall, each 10 ms step takes 10 ms of wall
    assert clock.t - 100.0 == pytest.approx(0.8 + 1.0, abs=1e-6)


def test_zero_budget_counts_every_late_step():
    clock = FakeClock()
    p = s.Pacer(1.0, 0.0, clock, clock.sleep, log=lambda _: None)
    run(p, clock, [0.02] * 10, 0.01)                   # every step 10 ms late
    assert p.drops == 10 and p.dropped == pytest.approx(0.1, abs=1e-9)


def test_report_lines_and_summary():
    clock, logs = FakeClock(), []
    p = s.Pacer(0.5, 1.0, clock, clock.sleep, log=logs.append, report_every=10.0)
    run(p, clock, [0.001] * 640, 1 / 64)              # 10 s of sim -> 20 s of wall
    assert logs == [
        '[ranger_xarm_isaac] pace: target 0.50, achieved 0.50 over the last 10.0 s; '
        'since start 0.50 over 10.0 s, lag drops 0 (0.00 s dropped) in all',
        '[ranger_xarm_isaac] pace: target 0.50, achieved 0.50 over the last 10.0 s; '
        'since start 0.50 over 20.0 s, lag drops 0 (0.00 s dropped) in all']
    p.close()
    assert logs[-1] == ('[ranger_xarm_isaac] pace total: target 0.50, achieved 0.50 over '
                        '20.0 s, lag drops 0 (0.00 s dropped), lag budget 1 s')


def test_last_periodic_line_carries_the_totals():
    # Stopped by a signal, close() never runs: the last periodic line must be the summary.
    clock, logs = FakeClock(), []
    p = s.Pacer(1.0, 1.0, clock, clock.sleep, log=logs.append, report_every=10.0)
    # Steps of 1/64 s (exact in binary). 10 s on schedule, then a 3 s stall
    # (2.984375 s behind: dropped), then on schedule again until 20 s of wall.
    run(p, clock, [0.001] * 640 + [3.0] + [0.001] * 448, 1 / 64)
    assert clock.t - 100.0 == pytest.approx(20.0, abs=1e-9)
    assert logs == [
        '[ranger_xarm_isaac] pace: target 1.00, achieved 1.00 over the last 10.0 s; '
        'since start 1.00 over 10.0 s, lag drops 0 (0.00 s dropped) in all',
        '[ranger_xarm_isaac] pace: target 1.00, achieved 0.70 over the last 10.0 s; '
        'since start 0.85 over 20.0 s, lag drops 1 (2.98 s dropped) in all']
    # the same totals close() would give
    assert 'achieved 0.85 over 20.0 s, lag drops 1 (2.98 s dropped)' in p.summary()


def test_report_shows_a_slow_machine():
    clock, logs = FakeClock(), []
    p = s.Pacer(1.0, 1.0, clock, clock.sleep, log=logs.append, report_every=10.0)
    run(p, clock, [0.02] * 600, 0.01)                 # can only manage half
    assert logs[0].startswith('[ranger_xarm_isaac] pace: target 1.00, achieved 0.50 over the '
                              'last 10.0 s; since start 0.50')
    assert p.drops >= 1


def test_sim_time_going_back_takes_new_anchor_and_says_so():
    clock, logs = FakeClock(), []
    p = s.Pacer(1.0, 1.0, clock, clock.sleep, log=logs.append)
    p.after_step(0.0)
    clock.t += 0.001
    p.after_step(5.0)                                 # far ahead: sleeps ~5 s
    clock.t += 0.001
    assert p.after_step(0.0) == 0.0                   # reset
    assert logs == ['[ranger_xarm_isaac] pace: simulated time went back from 5.000 s to '
                    '0.000 s; pacing from here']
    assert (p.anchor_sim, p.anchor_wall) == (0.0, clock.t)
    clock.t += 0.001
    assert p.after_step(0.01) == pytest.approx(0.009)


def test_pause_is_not_lag_and_is_not_made_up():
    clock, logs = FakeClock(), []
    p = s.Pacer(1.0, 1.0, clock, clock.sleep, log=logs.append, report_every=100.0)
    p.after_step(0.0)
    sim = 0.0
    for _ in range(64):                               # 1 s on schedule
        clock.t += 0.001
        sim += 1 / 64
        p.after_step(sim)
    for _ in range(300):                              # paused: steps, sim time stands still
        clock.t += 0.01
        assert p.after_step(sim) == 0.0
    assert p.drops == 0 and p.dropped == 0.0
    resumed = clock.t
    for _ in range(64):                               # resumed: paced from the resume, no burst
        clock.t += 0.001
        sim += 1 / 64
        p.after_step(sim)
        assert sim - 1.0 <= 1.0 * (clock.t - resumed) + 1e-9
    assert clock.t - resumed == pytest.approx(1.0, abs=1e-9)
    assert p.drops == 0 and logs == []


def test_pacer_rejects_bad_values():
    clock = FakeClock()
    with pytest.raises(ValueError):
        s.Pacer(0.0, 1.0, clock, clock.sleep)
    with pytest.raises(ValueError):
        s.Pacer(1.0, -1.0, clock, clock.sleep)


@pytest.mark.parametrize('argv, words', [
    (('--lag-budget', '0.5'), '--lag-budget needs --real-time-factor'),
])
def test_pacing_refusals(argv, words):
    with pytest.raises(s.SettingsError, match=re.escape(words)):
        parse(*argv)


@pytest.mark.parametrize('argv', [('--real-time-factor', '0'), ('--real-time-factor', '-1'),
                                  ('--real-time-factor', '1', '--lag-budget', '-0.1')])
def test_pacing_bad_values_rejected_by_parser(argv):
    with pytest.raises(SystemExit):
        s.build_parser().parse_args(list(argv))


def test_pacing_resolution():
    _, shared = parse('--real-time-factor', '0.5')
    assert (shared.real_time_factor, shared.lag_budget) == (0.5, 1.0)
    _, shared = parse('--real-time-factor', '0.5', '--lag-budget', '0')
    assert shared.lag_budget == 0.0


# ---------------------------------------------------------------------------
# INV-4: ports
# ---------------------------------------------------------------------------

@pytest.mark.parametrize('value, environ, port', [
    (47811, {}, 47811),
    (5000, {'ROS_DOMAIN_ID': '9'}, 5000),
    ('5000', {}, 5000),                               # from a launch argument
    ('domain', {}, 47811),                            # no domain set: ROS's default, 0
    ('domain', {'ROS_DOMAIN_ID': ''}, 47811),
    ('domain', {'ROS_DOMAIN_ID': '0'}, 47811),
    ('domain', {'ROS_DOMAIN_ID': '81'}, 47892),
    ('domain', {'ROS_DOMAIN_ID': '101'}, 47912),
])
def test_contacts_port(value, environ, port):
    assert s.contacts_port(value, environ) == port


@pytest.mark.parametrize('value, environ, words', [
    ('domain', {'ROS_DOMAIN_ID': '102'}, 'outside 0-101'),
    ('domain', {'ROS_DOMAIN_ID': '200'}, 'outside 0-101'),
    ('domain', {'ROS_DOMAIN_ID': 'abc'}, 'is not a number'),
    ('nope', {}, 'a port number or "domain"'),
    ('0', {}, 'is not a port'),
    ('70000', {}, 'is not a port'),
])
def test_contacts_port_refusals(value, environ, words):
    with pytest.raises(s.SettingsError, match=words):
        s.contacts_port(value, environ)


def test_contacts_private_by_default_and_apart():
    args, shared = parse(environ={'ROS_DOMAIN_ID': '7'})
    mine = shared.contacts_address
    assert mine == s.contacts_address('private', {'ROS_DOMAIN_ID': ' 7 '})
    assert mine != s.contacts_address('private', {'ROS_DOMAIN_ID': '8'})
    assert str(os.getuid()) in mine
    assert s.contacts_address('private', {}) == s.contacts_address('private', {'ROS_DOMAIN_ID': '0'})
    assert s.contacts_address('5000', {}) == ('127.0.0.1', 5000)
    with pytest.raises(s.SettingsError, match='not a number'):
        s.contacts_address('private', {'ROS_DOMAIN_ID': 'x'})


@pytest.mark.parametrize('value', ['private', 'free port'])
def test_contacts_socket_delivers_and_refuses_a_second_relay(value):
    if value == 'free port':
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind(('127.0.0.1', 0))
            value = str(probe.getsockname()[1])
    address = s.contacts_address(value, {'ROS_DOMAIN_ID': str(100000 + os.getpid())})
    with s.contacts_socket(address) as relay, s.contacts_socket(address) as second, \
            s.contacts_socket(address) as sender:
        with pytest.raises(OSError):
            sender.sendto(b'nobody', address) if isinstance(address, str) else second.recv(1)
        relay.bind(address)
        with pytest.raises(OSError):
            second.bind(address)
        sender.sendto(b'x', address)
        relay.settimeout(2)
        assert relay.recv(10) == b'x'


def test_contacts_domain_never_reaches_the_stream_range():
    for d in range(0, s.CONTACTS_DOMAIN_MAX + 1):
        assert not 47998 <= s.contacts_port('domain', {'ROS_DOMAIN_ID': str(d)}) <= 48020


def test_stream_ports_set():
    args, shared = parse('--stream', '--livestream-port', '49200', '--livestream-media-port', '48100',
                         '--livestream-http-port', '8111')
    assert shared.given
    assert shared.stream_ports_to_check == [
        (49200, 'tcp', 'stream signalling', '--livestream-port'),
        (48100, 'udp', 'stream media', '--livestream-media-port'),
        (8111, 'tcp', 'stream HTTP service', '--livestream-http-port')]
    config = s.launch_config(args, shared)
    assert config['extra_args'] == [
        '--/app/livestream/port=49200',
        '--/app/livestream/fixedHostPort=48100',
        '--/app/livestream/minHostPort=48100',
        '--/app/livestream/maxHostPort=48100',
        '--/exts/omni.services.transport.server.http/port=8111',
        '--/exts/omni.services.transport.server.http/allow_port_range=false']
    assert {k: v for k, v in config.items() if k != 'extra_args'} == TODAY_STREAM
    assert s.stream_line('10.0.0.1', args) == (
        '[ranger_xarm_isaac] livestream on 10.0.0.1: TCP 49200, UDP 48100, HTTP TCP 8111')


@pytest.mark.parametrize('argv, words', [
    (('--livestream-port', '49200'), 'need --stream'),
    (('--livestream-media-port', '48100'), 'need --stream'),
    (('--stream', '--livestream-port', '8111', '--livestream-http-port', '8111'), 'must differ'),
])
def test_stream_refusals(argv, words):
    with pytest.raises(s.SettingsError, match=words):
        parse(*argv)


@pytest.mark.parametrize('argv', [('--livestream-port', '0'), ('--livestream-port', '65536'),
                                  ('--contacts-port', 'x')])
def test_port_bad_values_rejected_by_parser(argv):
    with pytest.raises(SystemExit):
        s.build_parser().parse_args(list(argv))


def test_first_busy_with_fake_binder():
    ports = [(1, 'tcp', 'a', '--a'), (2, 'udp', 'b', '--b'), (3, 'tcp', 'c', '--c')]
    assert s.first_busy(ports, lambda p, proto: True) is None
    assert s.first_busy(ports, lambda p, proto: p != 2) == (2, 'udp', 'b', '--b')
    assert s.busy_message((2, 'udp', 'b', '--b')) == \
        'port 2/udp (b) is in use on this machine; choose another with --b'


@pytest.mark.parametrize('proto, kind', [('tcp', socket.SOCK_STREAM), ('udp', socket.SOCK_DGRAM)])
def test_try_bind_sees_a_port_this_test_holds(proto, kind):
    holder = socket.socket(socket.AF_INET, kind)
    try:
        holder.bind(('0.0.0.0', 0))
        if proto == 'tcp':
            holder.listen(1)
        port = holder.getsockname()[1]
        assert s.try_bind(port, proto) is False
    finally:
        holder.close()
    assert s.try_bind(port, proto) is True


# ---------------------------------------------------------------------------
# The USD converter (urdf_to_usd.py)
# ---------------------------------------------------------------------------

# The arguments urdf_to_usd.py accepted before the GPU settings, with their
# defaults (read from its parser on main): (option, dest, default).
TODAYS_CONVERTER_ARGUMENTS = [
    ('--output', 'output', None),
    ('--force', 'force', False),
    ('--fix-base', 'fix_base', False),
    ('--wheel-mu', 'wheel_mu', 1.2),
    ('--wheel-contact-offset', 'wheel_contact_offset', None),
    ('--wheel-rest-offset', 'wheel_rest_offset', None),
    ('--velocity-drive-joints', 'velocity_drive_joints', '_wheel_joint'),
]
TODAY_CONVERTER_CONFIG = {'headless': True}


def conv(*argv, environ=None):
    args = s.build_converter_parser().parse_args(list(argv))
    return args, s.resolve_gpu(args, {} if environ is None else environ)


def test_converter_todays_arguments_and_defaults_unchanged():
    actions = {a.dest: a for a in s.build_converter_parser()._actions}
    for option, dest, default in TODAYS_CONVERTER_ARGUMENTS:
        assert actions[dest].option_strings == [option]
        assert actions[dest].default == default, option
    assert actions['xacro_args'].option_strings == [] and actions['xacro_args'].nargs == '*'
    assert actions['xacro_args'].default is None
    # the value types, as on main
    for dest in ('wheel_mu', 'wheel_contact_offset', 'wheel_rest_offset'):
        assert actions[dest].type is float, dest
    for dest in ('output', 'velocity_drive_joints', 'xacro_args'):
        assert actions[dest].type is None, dest
    assert actions['force'].nargs == 0 and actions['fix_base'].nargs == 0


def test_converter_todays_abbreviations_still_mean_the_same():
    todays = [option for option, _, _ in TODAYS_CONVERTER_ARGUMENTS]
    new = [o for a in s.build_converter_parser()._actions for o in a.option_strings
           if o not in todays and o not in ('-h', '--help')]
    assert sorted(new) == sorted(s.GPU_OPTIONS)
    for option in todays:
        for n in range(3, len(option)):
            prefix = option[:n]
            if [o for o in todays if o.startswith(prefix)] == [option]:
                clashes = [o for o in new if o.startswith(prefix)]
                assert not clashes, f'{prefix} meant {option}; now also {clashes}'
    args = s.build_converter_parser().parse_args(['--fo', '--fi', '--out', 'x.usd'])
    assert args.force and args.fix_base and args.output == 'x.usd'


@pytest.mark.parametrize('argv, xacro_args', [
    # how the tools call it
    (('--force', '--output', 'x.usd', 'use_wheels:=true', 'fix_base_to_world:=false'),
     ['use_wheels:=true', 'fix_base_to_world:=false']),
    (('--force', 'add_gripper:=false'), ['add_gripper:=false']),
    (('--fix-base',), []),                       # as on main: none given is []
    # the GPU options go with the other options, before or after the xacro arguments
    (('--gpu', '0', '--restrict-cuda', '--force', '--output', 'x.usd', 'use_wheels:=true'),
     ['use_wheels:=true']),
    (('--force', 'use_wheels:=true', '--gpu', '0', '--restrict-cuda'), ['use_wheels:=true']),
])
def test_converter_xacro_arguments_and_options(argv, xacro_args):
    args, _ = conv(*argv)
    assert args.xacro_args == xacro_args


def test_converter_xacro_arguments_stay_one_run():
    # as before: options between two xacro arguments are not accepted
    with pytest.raises(SystemExit):
        s.build_converter_parser().parse_args(['a:=1', '--gpu', '0', 'b:=2'])


@pytest.mark.parametrize('argv', [(), ('--force',), ('--force', 'use_wheels:=true')])
def test_converter_config_without_gpu_setting_is_todays(argv):
    args, gpu = conv(*argv, environ={'CUDA_VISIBLE_DEVICES': '3'})   # left alone without --gpu
    assert not gpu.given and gpu.environment == {} and gpu.config == {}
    config = s.converter_config(gpu)
    assert config == TODAY_CONVERTER_CONFIG and list(config) == list(TODAY_CONVERTER_CONFIG)


@pytest.mark.parametrize('argv', [
    ('--gpu', '2'),
    ('--gpu', '2', '--restrict-cuda'),
    ('--gpu', '2', '--restrict-cuda', '--gpu-render', '0', '--gpu-physics', '1'),
])
def test_converter_gpu_mapping_is_the_bring_ups(argv):
    _, gpu = conv(*argv)
    _, bringup = parse('--headless', *argv)
    assert gpu.given
    assert gpu.environment == bringup.environment
    assert gpu.config == bringup.config
    assert s.converter_config(gpu) == {'headless': True, **bringup.config}
    assert s.converter_line(gpu) == (
        '[ranger_xarm_isaac] urdf_to_usd told to use: '
        + s.confinement_line(*parse('--headless', *argv)).split('told to use: ')[1].split(
            '; ROS domain')[0])


@pytest.mark.parametrize('argv, environ', [
    (('--restrict-cuda',), {}),
    (('--gpu-render', '1'), {}),
    (('--gpu-physics', '1'), {}),
    (('--gpu', '1'), {'CUDA_VISIBLE_DEVICES': '1'}),
    (('--gpu', '1', '--restrict-cuda'), {'CUDA_VISIBLE_DEVICES': '0'}),
    (('--gpu', '1'), {'CUDA_DEVICE_ORDER': 'FASTEST_FIRST'}),
])
def test_converter_gpu_refusals_are_the_bring_ups(argv, environ):
    with pytest.raises(s.SettingsError) as conv_exc:
        conv(*argv, environ=environ)
    with pytest.raises(s.SettingsError) as bring_exc:
        parse(*argv, environ=environ)
    assert str(conv_exc.value) == str(bring_exc.value)


def test_converter_line():
    _, gpu = conv('--gpu', '1', '--restrict-cuda')
    assert s.converter_line(gpu) == (
        '[ranger_xarm_isaac] urdf_to_usd told to use: GPU 1: render 1, physics 0, multi-GPU off, '
        'max 1 GPU; CUDA_DEVICE_ORDER=PCI_BUS_ID CUDA_VISIBLE_DEVICES=1')


@pytest.mark.parametrize('bringup_argv, converter_argv', [
    ((), []),
    (('--real-time-factor', '0.5', '--contacts-port', 'domain'), []),
    (('--gpu', '1'), ['--gpu', '1']),
    (('--gpu', '1', '--restrict-cuda', '--real-time-factor', '0.5'),
     ['--gpu', '1', '--restrict-cuda']),
    (('--gpu=1', '--restrict'), ['--gpu', '1', '--restrict-cuda']),       # forms the parser accepts
    (('--gpu', '2', '--gpu-r', '0', '--gpu-p', '1'),
     ['--gpu', '2', '--gpu-render', '0', '--gpu-physics', '1']),
])
def test_converter_gpu_argv_from_the_bring_ups_arguments(bringup_argv, converter_argv):
    assert s.converter_gpu_argv(bringup_argv) == converter_argv
    # and the converter accepts them and resolves them as the bring-up does
    _, gpu = conv(*converter_argv)
    _, bringup = parse(*bringup_argv)
    assert (gpu.environment, gpu.config) == (bringup.environment, bringup.config)


def test_gpu_argv_of_parsed_arguments():
    # what the bring-up appends to its "generate the USD first" message
    assert s.gpu_argv(parse('--headless')[0]) == []
    assert s.gpu_argv(parse('--gpu', '3', '--restrict-cuda')[0]) == ['--gpu', '3', '--restrict-cuda']


def test_converter_gpu_argv_refusals():
    with pytest.raises(s.SettingsError):
        s.converter_gpu_argv(['--restrict-cuda'])
    with pytest.raises(SystemExit):
        s.converter_gpu_argv(['--no-such-option'])


@pytest.mark.parametrize('argv, rc, out, err', [
    (['--headless', '--gpu=1', '--restrict', '--real-time-factor', '0.5'], 0,
     '--gpu 1 --restrict-cuda\n', ''),
    ([], 0, '\n', ''),
    (['--restrict-cuda'], 2, '', 'ISAAC_ARGS: --restrict-cuda needs --gpu'),
    (['--no-such-option'], 2, '', 'unrecognized arguments'),
    (['--help'], 2, '', 'ISAAC_ARGS: --help is not a setting'),
    (['-h'], 2, '', 'ISAAC_ARGS: --help is not a setting'),
    # help forms the explicit check does not name: still an error, never help text on stdout
    (['--gpu', '1', '-hgpu'], 2, '', 'unrecognized arguments: -hgpu'),
    (['--gpu', '1', '-h1'], 2, '', 'unrecognized arguments: -h1'),
])
def test_converter_gpu_args_command(argv, rc, out, err):
    import subprocess
    script = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts',
                          'isaac_settings.py')
    p = subprocess.run([sys.executable, '-I', script, 'converter-gpu-args', *argv],
                       capture_output=True, text=True)
    assert p.returncode == rc
    assert p.stdout == out
    if err:
        assert err in p.stderr
    else:
        assert p.stderr == ''


def test_converter_gpu_argv_has_no_help_option():
    with pytest.raises(SystemExit) as exc:
        s.converter_gpu_argv(['--gpu', '1', '-hgpu'])
    assert exc.value.code == 2
