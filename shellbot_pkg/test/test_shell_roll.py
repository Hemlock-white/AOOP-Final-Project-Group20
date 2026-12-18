"""Checks for shell_roll.py that need no ROS (run: python -m pytest shellbot_pkg/test).

Fill in as the functions get written.
"""
import pytest

shell_roll = pytest.importorskip("shellbot_pkg.shell_roll")


def test_ground_leg_cycles_every_sector():
    # ground_leg(k * SECTOR) should step through 0..5 and wrap around
    pytest.skip("TODO")


def test_push_offset_zero_at_ends():
    # push_offset(0) == push_offset(1) == 0  (no jump at push start / end)
    pytest.skip("TODO")


def test_zero_command_holds_closed_pose():
    pytest.skip("TODO")
