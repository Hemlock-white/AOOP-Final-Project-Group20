"""Gait styles (Strategy) and their use in trajectory_handler. No ROS master needed.

    python3 -m pytest shellbot_pkg/test/test_gait_styles.py -q
(the trajectory_handler checks import rospy: run them inside the container)
"""
import os
import sys
from math import pi, cos, sin, tan

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'shellbot_pkg'))
import gait_styles as gs  # noqa: E402


def test_normal_is_the_original_gait():
    n = gs.STYLES['normal']
    assert (n.step_time, n.stride_half_mm, n.z_raise_mm, n.body_dz_mm) == (1.0, 30., 30., 0.)
    assert n.turn_half_rad == pi / 20
    assert n.max_linear_mps == pytest.approx(0.06)
    assert n.max_yaw_rad_s == 2 * n.turn_half_rad / 1.0


def test_styles_are_ordered_and_distinct():
    st = [gs.STYLES[k] for k in gs.STYLE_ORDER]
    speeds = [s.nominal_speed for s in st]
    assert speeds == sorted(speeds, reverse=True)                   # fast > normal > steady > careful
    lifts = [s.z_raise_mm for s in st]
    assert lifts[-1] > lifts[1] and lifts[2] > lifts[1]             # slower styles lift the feet higher
    for s in st:
        assert s.nominal_speed <= s.max_linear_mps + 1e-12


def test_speed_fractions_clip_to_style():
    c = gs.STYLES['careful']
    fx, fy, fw = c.speed_fractions(0.10, 0., 0.)                    # faster than careful can walk
    assert (fx, fy, fw) == (1.0, 0., 0.)
    fx, fy, fw = gs.STYLES['normal'].speed_fractions(0.03, 0., 0.)
    assert fx == pytest.approx(0.5)


def test_selector_switches_only_when_applied():
    sel = gs.GaitStyleSelector()
    assert sel.active.name == 'normal'
    assert not sel.request('sprint')                                # unknown: ignored
    assert sel.pending is None
    assert sel.request(' Careful ')
    assert sel.active.name == 'normal'                              # nothing happens until the boundary
    assert sel.apply_pending().name == 'careful'
    assert sel.active.name == 'careful' and sel.apply_pending() is None
    sel.request('fast'); sel.request('careful')                     # last request wins; same as active = none
    assert sel.apply_pending() is None


def test_bad_style_rejected():
    with pytest.raises(ValueError):
        gs.GaitStyle('x', step_time=0, stride_half_mm=30, z_raise_mm=30)


# ------------------------------------------------- trajectory_handler with the normal style
def test_trajectory_handler_normal_matches_original_formulas():
    pytest.importorskip('rospy')
    import trajectory_handler as th
    for leg in range(1, 7):
        for support in (True, False):
            for f, l, t in ((0.833, 0., 0.), (0.4, -0.3, 0.2), (0., 0., -0.4)):
                sign = -1 if support else 1
                a = (leg - 1) * pi / 3 + sign * th.MAX_ROT * t
                x = th.dist * cos(a) - th.l_23_z * sin(a) + sign * th.FW_MAX_DIST * f
                y = th.dist * sin(a) + th.l_23_z * cos(a) + sign * th.LAT_MAX_DIST * l
                ref = np.array([x, y, th.height + x * tan(th.theta) + y * tan(th.psi)])
                assert np.array_equal(th.gait_endpoint(leg, support, f, l, t), ref)
    s, e = np.array([270., 20., -162.3]), np.array([250., 40., -162.3])
    for ph in (0., 0.3, 0.5, 1.):
        p, v = th.gait_sample(s, e, True, ph)
        assert p[2] == pytest.approx(-162.3 + th.Z_STEP_RAISE * sin(pi * ph) ** 2)
        assert v[2] == pytest.approx(th.smooth_rate(ph) * 0 + th.Z_STEP_RAISE * pi * sin(2 * pi * ph) / th.GAIT_STEP_TIME)


def test_trajectory_handler_style_changes_lift_and_height():
    pytest.importorskip('rospy')
    import trajectory_handler as th
    c = gs.STYLES['careful']
    e = th.gait_endpoint(1, True, 1., 0., 0., c)
    assert e[2] == pytest.approx(th.height - c.body_dz_mm)
    p, _ = th.gait_sample(np.zeros(3), np.zeros(3), True, 0.5, c)
    assert p[2] == pytest.approx(c.z_raise_mm)
