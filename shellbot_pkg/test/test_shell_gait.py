"""Checks for the shell gait and the maths helpers of the new nodes. No ROS master needed.

Run from the repo root:
    python3 -m pytest shellbot_pkg/test -q
(the nodes import rospy at the top, so run inside the container for those two tests)
"""
import os
import sys
from math import pi

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'shellbot_pkg'))


# ----------------------------------------------------------------- shell gait
# TODO(testing stage): tests for trajectory_handler's rolling gait (next_contact_leg,
# tip_targets / roll_step_targets: continuity at the phase borders, only one
# shell moves, closed at the end) and kinematic_laws.solve_center / mass_center /
# gravity_torque. The offline reach check is test/check_shell_reach.py.


# ----------------------------------------------------------------- node helpers
def test_imu_tilt_and_horizontal_rate():
    pytest.importorskip('rospy')
    import imu_monitor
    tilt, w_xy = imu_monitor.tilt_and_horizontal_omega((0, 0, 0, 1), (0.0, 0.0, 0.7))
    assert tilt == pytest.approx(0.0) and np.allclose(w_xy, 0.0)        # yaw spin ignored
    s = np.sin(0.25)                                                     # 0.5 rad about x
    tilt, w_xy = imu_monitor.tilt_and_horizontal_omega((s, 0, 0, np.cos(0.25)), (1.0, 0.0, 0.0))
    assert tilt == pytest.approx(0.5) and np.allclose(w_xy, [1.0, 0.0])


def test_mode_manager_path_helpers():
    pytest.importorskip('rospy')
    pytest.importorskip('move_base_msgs')
    import mode_manager
    points = [(0.1 * k, 0.0) for k in range(31)]                         # 3 m straight line
    assert mode_manager.nearest_index(points, 1.02, 0.3) == 10
    assert mode_manager.remaining_length(points, 10) == pytest.approx(2.0)
    assert mode_manager.lookahead_point(points, 10, 0.5) == pytest.approx((1.5, 0.0))
    assert mode_manager.lookahead_point(points, 28, 0.5) == points[-1]
    assert mode_manager.angle_diff(3.0, -3.0) == pytest.approx(6.0 - 2 * pi)
    assert mode_manager.angle_diff(0.2, 0.5) == pytest.approx(-0.3)
