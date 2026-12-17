import numpy as np
import pytest

from coaster import (DEG, G, Operation, Train, TrackBuilder, bank_turns, energy_budget, g_forces,
                     make_coaster, simulate, smooth)

POINT = dict(n_cars=1, CdA=0.0)       # a single car with no air drag: textbook conditions


def drop_then(builder_fn, top=40.0):
    """Station, lift and drop to the ground, then whatever builder_fn adds, then brakes."""
    b = TrackBuilder(ds=0.05, z0=1.0)
    b.straight(10, "station")
    b.hill(z_top=top, z_end=1.0, up=35 * DEG, down=60 * DEG, R_in=20, R_top=14, R_out=34,
           Lt_in=6, Lt_top=6, Lt_out=16, tag_up="lift", tag_down="drop")
    b.straight(10)
    builder_fn(b)
    b.straight(20)
    b.straight(60, "brakes")
    return b.build()


def at_point(ride, s_target):
    i = int(np.argmin(np.abs(ride.s - s_target)))
    return i, ride.v[i]


def test_chain_pulls_at_constant_speed():
    tr = make_coaster(47, 0.0)
    ride = simulate(tr, Train(), Operation(chain_speed=3.0))
    on_lift = ride.s < tr.span("lift")[1]
    assert np.allclose(ride.v[on_lift], 3.0)


def test_energy_is_conserved_without_friction():
    tr = make_coaster(47, 0.0)
    op = Operation(trim_speed=1e9)                 # trim brake off, so nothing takes energy out
    ride = simulate(tr, Train(mu=0.0, CdA=0.0), op)
    e = energy_budget(ride, op)["height_and_speed"]
    before_brakes = ride.s[ride.s >= ride.s_free] < tr.span("brakes")[0] - 10
    assert np.abs(e[before_brakes] - e[0]).max() / e[0] < 1e-4


def test_energy_budget_adds_up_with_friction_and_drag():
    tr = make_coaster(47, 0.0)
    ride = simulate(tr, Train(mu=0.02))
    e = energy_budget(ride)
    total = e["height_and_speed"] + e["wheels"] + e["air"] + e["brakes"]
    assert np.abs(total - total[0]).max() / total[0] < 2e-3
    assert e["wheels"][-1] > 0 and e["air"][-1] > 0


def test_speed_at_the_bottom_matches_free_fall():
    tr = drop_then(lambda b: b.straight(20))
    ride = simulate(tr, Train(mu=0.0, **POINT))
    s_bottom = tr.s[tr.section("drop")][-1] + 5
    i, v = at_point(ride, s_bottom)
    z0 = tr.at(ride.s_free, "P")[2]
    z = tr.at(ride.s[i], "P")[2]
    assert v == pytest.approx(np.sqrt(3.0 ** 2 + 2 * G * (z0 - z)), rel=1e-3)


def test_circle_loop_g_forces_match_hand_calcs():
    """Circle of radius R: bottom g = 1 + v^2/(gR), top g = v^2/(gR) - 1."""
    tr = drop_then(lambda b: b.loop(20.0, 1.0, offset=0.0))
    ride = simulate(tr, Train(mu=0.0, **POINT))
    g = g_forces(ride, 0)["vertical"]
    R = 10.0
    l0 = tr.span("loop")[0]
    i, v = at_point(ride, l0 + 0.3)
    assert g[i] == pytest.approx(1 + v ** 2 / (G * R), rel=0.01)
    s_top = tr.s[np.argmax(np.where(tr.section("loop"), tr.P[:, 2], -1))]
    i, v = at_point(ride, s_top)
    assert g[i] == pytest.approx(v ** 2 / (G * R) - 1, rel=0.02)


def test_turn_lateral_g_flat_and_banked():
    """Flat turn: sideways g = v^2/(gR). Ideally banked: no sideways g,
    bank angle = atan(v^2/(gR)), and the seat pushes up with sqrt(1 + (v^2/gR)^2)."""
    tr = drop_then(lambda b: b.turn(np.pi / 2, R=30.0, Lt=10.0))
    ride = simulate(tr, Train(mu=0.0, **POINT))
    t0, t1 = tr.span("turn")
    i, v = at_point(ride, (t0 + t1) / 2)
    n = v ** 2 / (G * 30.0)
    flat = g_forces(ride, 0)
    assert abs(flat["lateral"][i]) == pytest.approx(n, rel=0.01)
    bank_turns(tr, ride)
    banked = g_forces(ride, 0)
    assert abs(banked["lateral"][i]) < 0.01
    assert banked["vertical"][i] == pytest.approx(np.sqrt(1 + n ** 2), rel=0.01)
    assert abs(np.degrees(tr.at((t0 + t1) / 2, "bank"))) == pytest.approx(np.degrees(np.arctan(n)), abs=0.5)


def test_rolling_friction_on_the_flat():
    tr = drop_then(lambda b: b.straight(80))
    ride = simulate(tr, Train(mu=0.02, **POINT))
    s_mid = tr.span("brakes")[0] - 60
    i, _ = at_point(ride, s_mid)
    assert ride.a[i] == pytest.approx(-0.02 * G, rel=0.01)


def test_air_drag_on_the_flat():
    train = Train(mu=0.0, n_cars=1, CdA=1.5, mass=6600.0)
    tr = drop_then(lambda b: b.straight(80))
    ride = simulate(tr, train)
    i, v = at_point(ride, tr.span("brakes")[0] - 60)
    assert ride.a[i] == pytest.approx(-0.5 * 1.2 * 1.5 * v ** 2 / 6600.0, rel=0.01)


def test_a_lift_that_is_too_low_stalls_in_the_loop():
    tr = make_coaster(35, 0.1)
    ride = simulate(tr, Train(mu=0.0196))
    assert not ride.completed
    l0, l1 = tr.span("loop")
    assert l0 < ride.stall_s < l1


def test_brakes_stop_the_train():
    ride = simulate(make_coaster(47, 0.0), Train())
    assert ride.completed and ride.v[-1] < 2.0


def test_smoothing_keeps_constants_and_averages_spikes():
    x = np.ones(500)
    assert np.allclose(smooth(x, 0.01), 1)
    x[250] = 21                                                    # a 0.01 s spike of +20 g
    assert smooth(x, 0.01).max() == pytest.approx(2.0)            # averaged over 0.2 s
