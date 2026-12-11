import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cmd_receiver import convert, DELTA_MAX, WHEELBASE, R_MIN, THR_MAX  # noqa: E402


def test_postoj():
    assert convert(0.0, 1.0) == (0.0, 0.0)
    assert convert(0.01, 0.5) == (0.0, 0.0)
    assert convert(float('nan'), 0.0) == (0.0, 0.0)


def test_prosto():
    s, t = convert(0.3, 0.0)
    assert s == 0.0 and 0 < t <= THR_MAX


def test_min_promien_daje_pelny_skret():
    v = 0.3
    s, _ = convert(v, v / R_MIN)
    assert abs(s - 1.0) < 1e-6
    s, _ = convert(v, -v / R_MIN)
    assert abs(s + 1.0) < 1e-6


def test_ciasniej_niz_rmin_obcinane():
    s, _ = convert(0.3, 5.0)
    assert s == 1.0


def test_wstecz_ten_sam_luk():
    s_f, t_f = convert(0.3, 0.3)
    s_b, t_b = convert(-0.3, -0.3)
    assert abs(s_f - s_b) < 1e-9 and t_b < 0


def test_limit_gazu():
    _, t = convert(10.0, 0.0)
    assert t == THR_MAX
    _, t = convert(-10.0, 0.0)
    assert t == -THR_MAX


def test_delta_max():
    assert abs(DELTA_MAX - math.atan(WHEELBASE / R_MIN)) < 1e-12
