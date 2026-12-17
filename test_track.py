import numpy as np
import pytest

from coaster import DEG, TrackBuilder, make_coaster


def loop_track(shape, height=30.0, offset=4.0):
    b = TrackBuilder(ds=0.05)
    b.straight(10)
    b.loop(height, shape, offset=offset)
    b.straight(10)
    return b.build()


@pytest.mark.parametrize("shape", [0.0, 0.4, 1.0])
def test_loop_is_the_right_height_and_exits_level(shape):
    tr = loop_track(shape)
    assert tr.P[:, 2].max() - tr.P[0, 2] == pytest.approx(30.0, abs=0.02)
    assert np.allclose(tr.T[-1], [1, 0, 0], atol=1e-6)            # back to level, same heading
    assert tr.P[-1, 1] == pytest.approx(4.0, abs=0.01)            # shifted sideways to clear itself


def test_circle_loop_has_constant_radius():
    tr = loop_track(1.0, height=30.0, offset=0.0)
    m = tr.section("loop")
    k = np.linalg.norm(tr.K[m], axis=1)[20:-20]
    assert np.allclose(k, 1 / 15.0, rtol=0.01)                   # radius = height / 2


def test_hill_hits_its_heights():
    b = TrackBuilder(ds=0.1, z0=1.0)
    b.straight(5)
    b.hill(z_top=25, z_end=3, up=40 * DEG, down=45 * DEG, R_in=35, R_top=22, R_out=30)
    tr = b.build()
    # straights are whole 0.1 m samples, so heights land within half a sample
    assert tr.P[:, 2].max() == pytest.approx(25, abs=0.05)
    assert tr.P[-1, 2] == pytest.approx(3, abs=0.05)
    assert tr.T[-1, 2] == pytest.approx(0, abs=1e-4)


def test_turn_reverses_heading():
    b = TrackBuilder()
    b.straight(5)
    b.turn(np.pi, R=40, Lt=25)
    tr = b.build()
    assert np.allclose(tr.T[-1], [-1, 0, 0], atol=1e-5)
    assert 2 * 40 < tr.P[-1, 1] < 2 * 40 + 10                 # a little wider than 2R: the ramps ease in


def test_rider_frame_is_square_and_upside_down_at_the_top_of_the_loop():
    tr = loop_track(0.2)
    assert np.allclose(np.linalg.norm(tr.U, axis=1), 1)
    assert np.abs(np.sum(tr.U * tr.T, axis=1)).max() < 1e-9
    top = np.argmax(tr.P[:, 2])
    assert tr.U[top, 2] == pytest.approx(-1, abs=0.01)
    assert np.allclose(tr.U[-1], [0, 0, 1], atol=1e-6)           # upright again after the loop


def test_bend_transitions_have_no_curvature_jump():
    tr = make_coaster(47, 0.0)
    k = np.linalg.norm(tr.K, axis=1)
    jumps = np.abs(np.diff(k[~np.isin(tr.tag, ["loop"])]))
    assert jumps.max() < 0.002                                    # smooth clothoid ramps everywhere


def test_track_is_continuous():
    tr = make_coaster(47, 0.0)
    steps = np.linalg.norm(np.diff(tr.P, axis=0), axis=1)
    assert steps.max() < 0.11 and steps.min() > 0.09
