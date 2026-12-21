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


def test_request_with_parameter_changes():
    sel = gs.GaitStyleSelector()
    assert sel.request('careful lift=80 profile=box T=2')
    st = sel.apply_pending()
    assert (st.name, st.z_raise_mm, st.swing_profile, st.step_time) == ('careful', 80., 'box', 2.)
    assert gs.STYLES['careful'].z_raise_mm == 60.                    # the table entry is untouched
    assert not sel.request('careful wings=2')
    assert not sel.request('careful profile=zigzag')
    assert sel.pending is None


def test_box_swing_profile():
    pytest.importorskip('rospy')
    import trajectory_handler as th
    st = gs.STYLES['normal'].with_changes(profile='box', lift=50, share=0.25)
    s, e = np.array([270., 20., -160.]), np.array([240., 20., -160.])
    p, v = th.gait_sample(s, e, True, 0.25, st)                       # top of the lift, not moved yet
    assert np.allclose(p, s + [0, 0, 50])
    p, _ = th.gait_sample(s, e, True, 0.5, st)
    assert p[2] == pytest.approx(-110.) and p[0] == pytest.approx(255.)
    p, _ = th.gait_sample(s, e, True, 1.0, st)
    assert np.allclose(p, e)
    # numerical derivative matches the feed-forward velocity
    for ph in (0.1, 0.4, 0.6, 0.9):
        h = 1e-6
        dp = (th.gait_sample(s, e, True, ph + h, st)[0] - th.gait_sample(s, e, True, ph - h, st)[0]) / (2 * h * st.step_time)
        assert np.allclose(dp, th.gait_sample(s, e, True, ph, st)[1], atol=1e-3)


# ------------------------------------------------- demo policy (style_by_terrain)
def test_table_policy_picks_cheapest_traversable_style():
    pytest.importorskip('rospy')
    import style_by_terrain as sbt
    data = {'styles': ['fast', 'careful'],
            'speed': {'fast': {'smooth': 0.1, 'rough': 0.0}, 'careful': {'smooth': 0.02, 'rough': 0.01}},
            'fail_rate': {'fast': {'smooth': 0.0, 'rough': 1.0}, 'careful': {'smooth': 0.0, 'rough': 0.5}}}
    pol = sbt.TablePolicy(sbt.StyleTable(data))
    assert pol.act('smooth') == 'fast'
    assert pol.act('rough') == 'careful'
    tm = sbt.TerrainMap.parse('1.0:smooth,2.0:rough')
    assert (tm.terrain_at(0.5), tm.terrain_at(1.5), tm.terrain_at(9)) == ('smooth', 'rough', 'smooth')
