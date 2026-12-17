"""The headline results: the model matches real coasters, and the chosen design works."""
import numpy as np
import pytest

import run_all
from coaster import REAL_COASTERS

MU = 0.0196   # the value run_all.py fits


def test_model_matches_seven_real_coasters_within_5_percent():
    errs = []
    for c in REAL_COASTERS:
        v = run_all.drop_speed((*c, MU)) / run_all.MPH
        errs.append((v - c[2]) / c[2])
    errs = np.array(errs)
    assert np.abs(errs).max() < 0.05
    assert np.sqrt(np.mean(errs ** 2)) < 0.035


def test_friction_is_needed_to_match_them():
    """Without friction the model is too fast on average."""
    errs = [(run_all.drop_speed((*c, 0.0)) / run_all.MPH - c[2]) / c[2] for c in REAL_COASTERS]
    assert np.mean(errs) > 0.02


def test_chosen_design_meets_every_target():
    r = run_all.evaluate(47.0, 0.0, MU)
    assert r["passes"] and r["passes_hard_limits"]


@pytest.mark.parametrize("mu", [MU * 0.75, MU * 1.25])
def test_chosen_design_still_works_if_friction_is_off_by_25_percent(mu):
    assert run_all.evaluate(47.0, 0.0, mu)["passes"]


def test_a_circular_loop_cannot_work():
    """Every lift height that keeps riders seated at the top of a circle loop
    gives more than the 6 g brief-peak limit at the entry."""
    for lift in (48.0, 50.0, 52.0):
        r = run_all.evaluate(lift, 1.0, MU)
        assert r["loop_min_g"] < run_all.REQ["loop_min_g"] or r["max_vertical_g"] > 6.0
