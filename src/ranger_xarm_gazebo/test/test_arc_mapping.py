"""ranger_4wis_controller.py's agilex twist mapping, without ROS running.

The setting arc_steering_inner_angle chooses which steering value the
simulated driver sends for an arc. Off, the mapping must be exactly what it
was before the setting existed (the frozen copy below, `main` at 6e81431),
with one exception: in a reverse arc `main` turned against the commanded
wz, and the turn rate now has the commanded sign (fixed 2026-12-04; the
driver signs its steering so, and the robot turned so on 2026-12-03).
On, it may differ only for arcs, and an arc must be driven about the
commanded radius, widened by the driver's clamp exactly where the driver's is.
"""
import importlib.util
import itertools
import math
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'ranger_4wis_controller.py'
_spec = importlib.util.spec_from_file_location('ranger_4wis_controller', SCRIPT)
ctrl = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ctrl)

# The node's defaults: the driver's Ranger Mini V3 constants (ranger_params.hpp).
L, T, MIN_R, MAX_STEER = 0.494, 0.364, 0.4764, 0.601
# The radius the clamp leaves when the inner angle is sent: (L/2)/tan(0.601) + T/2.
R_CLAMP = (L / 2.0) / math.tan(MAX_STEER) + T / 2.0


def frozen_main(vx, vy, wz, steer_is_inner=True):
    """Ranger4WIS._agilex_twist as on main 6e81431, self replaced by the defaults."""
    if vy != 0.0:
        return vx, vy, 0.0, 'parallel'
    if abs(wz) < 1e-6:
        return vx, 0.0, 0.0, ('ackermann' if vx != 0.0 else 'stop')
    radius = abs(vx) / abs(wz)
    if radius < MIN_R:
        return 0.0, 0.0, wz, 'spinning'
    half = L / 2.0
    steer = min(math.atan(half / radius), MAX_STEER, math.radians(40.0))
    r_turn = half / math.tan(steer)
    if steer_is_inner:
        r_turn += T / 2.0
    k = 1.0 if wz * vx >= 0.0 else -1.0
    return vx, 0.0, k * abs(vx) / r_turn, 'ackermann'


def new(vx, vy, wz, arc_inner_angle, steer_is_inner=True):
    return ctrl.agilex_twist(vx, vy, wz, wheelbase=L, track=T, min_turn_radius=MIN_R,
                             max_steer=MAX_STEER, steer_is_inner=steer_is_inner,
                             arc_inner_angle=arc_inner_angle)


def exact(result):
    """Bit-exact form: repr keeps the sign of zero and every digit."""
    return tuple(repr(v) for v in result)


RADII = (0.3, MIN_R - 1e-9, MIN_R, MIN_R + 1e-9, 0.5, 0.52, R_CLAMP - 1e-9, R_CLAMP,
         R_CLAMP + 1e-9, 0.55, 0.6, 0.75, 1.0, 2.0, 5.0, 50.0)
VX = (0.0, -0.0, 1e-9, -1e-9, 0.05, -0.05, 0.1, 0.2, -0.2, 0.3, -0.3, 0.5, 1.0, -1.5)
VY = (0.0, -0.0, 1e-9, 0.1, -0.3)
WZ = (0.0, -0.0, 1e-7, -1e-7, 1e-6, -1e-6, 0.05, -0.05, 0.2, -0.2, 0.4, -0.4, 0.6, -1.0, 2.0)


def grid():
    for vx, vy, wz in itertools.product(VX, VY, WZ):
        yield vx, vy, wz
    for vx, r, s in itertools.product(VX, RADII, (1.0, -1.0)):
        if vx != 0.0:
            yield vx, 0.0, s * abs(vx) / r


def is_arc(vx, vy, wz):
    return vy == 0.0 and abs(wz) >= 1e-6 and abs(vx) / abs(wz) >= MIN_R


def test_grid_has_arcs_and_others():
    cases = list(grid())
    arcs = [c for c in cases if is_arc(*c)]
    assert len(arcs) > 400 and len(cases) - len(arcs) > 900


def is_reverse_arc(vx, vy, wz):
    return is_arc(vx, vy, wz) and vx < 0.0


@pytest.mark.parametrize('steer_is_inner', [True, False])
def test_off_is_main_for_every_twist_but_the_reverse_arcs_sign(steer_is_inner):
    n_reverse = 0
    for vx, vy, wz in grid():
        expected = frozen_main(vx, vy, wz, steer_is_inner)
        if is_reverse_arc(vx, vy, wz):
            # The one exception: the turn rate's sign. Everything else, its magnitude
            # included, is main's to the bit.
            expected = (expected[0], expected[1], -expected[2], expected[3])
            n_reverse += 1
        assert exact(new(vx, vy, wz, False, steer_is_inner)) == exact(expected), (vx, vy, wz)
    assert n_reverse > 100


@pytest.mark.parametrize('arc_inner_angle', [False, True])
@pytest.mark.parametrize('vx,wz', [(0.3, 0.4), (0.3, -0.4), (-0.3, 0.4), (-0.3, -0.4),
                                   (0.2, 0.4), (-0.2, -0.4), (1.0, 0.05), (-1.0, 0.05)])
def test_arc_turns_with_the_sign_of_the_commanded_wz(vx, wz, arc_inner_angle):
    # All four sign combinations of vx and wz, unclamped and clamped arcs.
    ovx, ovy, owz, mode = new(vx, 0.0, wz, arc_inner_angle)
    assert (ovx, ovy, mode) == (vx, 0.0, 'ackermann')
    assert math.copysign(1.0, owz) == math.copysign(1.0, wz)
    # The magnitude does not depend on the signs; off, it is main's.
    assert abs(owz) == abs(new(abs(vx), 0.0, abs(wz), arc_inner_angle)[2])
    if not arc_inner_angle:
        assert abs(owz) == abs(frozen_main(vx, 0.0, wz)[2])


def test_on_is_main_for_every_twist_but_arcs():
    n = 0
    for vx, vy, wz in grid():
        if not is_arc(vx, vy, wz):
            assert exact(new(vx, vy, wz, True)) == exact(frozen_main(vx, vy, wz)), (vx, vy, wz)
            n += 1
    assert n > 900


def test_on_arc_turns_about_the_commanded_radius_or_the_clamp():
    for vx, vy, wz in grid():
        if not is_arc(vx, vy, wz):
            continue
        ovx, ovy, owz, mode = new(vx, vy, wz, True)
        mmode = frozen_main(vx, vy, wz)[3]
        assert (ovx, ovy, mode) == (vx, 0.0, mmode)
        assert math.copysign(1.0, owz) == math.copysign(1.0, wz)    # the commanded sense
        commanded = abs(vx) / abs(wz)
        driven = abs(ovx) / abs(owz)
        expected = max(commanded, R_CLAMP)
        assert driven == pytest.approx(expected, rel=1e-9, abs=1e-12), (vx, wz, commanded)


def test_clamp_radius_is_the_drivers():
    # The robot drove about 0.54 m when 0.5 m was commanded (2026-12-03); 0.542 by arithmetic.
    assert round(R_CLAMP, 3) == 0.542
    vx, wz = 0.20, 0.40                    # 0.5 m: inside the clamp
    assert abs(vx / new(vx, 0.0, wz, True)[2]) == pytest.approx(R_CLAMP, rel=1e-12)


def test_the_probe_arc():
    # arc_probe.py's default arc: vx 0.30, wz 0.40 (R 0.75 m). Off: the old 80.5 %.
    assert new(0.30, 0.0, 0.40, True)[2] == pytest.approx(0.40, rel=1e-12)
    old = new(0.30, 0.0, 0.40, False)[2]
    assert old == frozen_main(0.30, 0.0, 0.40)[2]
    assert old / 0.40 == pytest.approx(0.805, abs=0.001)


def test_inner_angle_at_one_metre_matches_the_robot():
    # The inner angle sent for R = 1 m; the robot's inner wheels read 0.292-0.293 rad.
    inner = math.atan2(L / 2.0, 1.0 - T / 2.0)
    assert 0.292 <= inner <= 0.2935
    # The twist it yields turns about exactly 1 m.
    assert new(0.10, 0.0, 0.10, True)[2] == pytest.approx(0.10, rel=1e-12)
