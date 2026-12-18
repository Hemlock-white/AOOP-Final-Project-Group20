"""Layer 1 checks: is the simulator right? (proposal 5.1)"""
import pytest


def test_move_time_matches_hand_calculation():
    # 3x3 smooth map, hexapod, one move right: dt == cell_size / v_hex
    pytest.skip("TODO")


def test_shell_cannot_enter_bumpy():
    pytest.skip("TODO")


def test_nobody_enters_obstacle():
    pytest.skip("TODO")


def test_morph_takes_morph_time():
    pytest.skip("TODO")
