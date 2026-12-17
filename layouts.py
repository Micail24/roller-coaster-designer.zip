"""The coaster being designed, plus simple first-drop models of real coasters."""
from __future__ import annotations

import numpy as np

from .track import DEG, Track, TrackBuilder

GROUND = 1.0   # track height at the station and in every valley (m)


def make_coaster(lift_height: float = 50.0, loop_shape: float = 0.4, loop_height: float = 30.0,
                 ds: float = 0.1) -> Track:
    """Station -> chain lift -> first drop -> vertical loop -> airtime hill ->
    banked 180 degree turn -> trim brake -> two bunny hops -> brake run.

    The two design variables are the lift height (crest height above the ground, m)
    and the loop shape (1 = circle, 0 = pure clothoid teardrop)."""
    b = TrackBuilder(ds=ds, z0=GROUND)
    b.straight(20, "station")
    b.hill(z_top=lift_height, z_end=GROUND, up=35 * DEG, down=60 * DEG,
           R_in=20, R_top=14, R_out=34, Lt_in=6, Lt_top=6, Lt_out=16,
           tag_up="lift", tag_down="drop")
    b.straight(10, "track")
    b.loop(height=loop_height, shape=loop_shape, offset=4.0, tag="loop")
    b.straight(10, "track")
    b.hill(z_top=GROUND + 24, z_end=GROUND, up=40 * DEG, down=45 * DEG,
           R_in=35, R_top=22, R_out=30, Lt_in=12, Lt_top=10, Lt_out=12, tag_up="hill", tag_down="hill")
    b.straight(8, "track")
    b.turn(np.pi, R=40, Lt=25, tag="turn")
    b.straight(4, "track")
    b.straight(12, "trim")
    b.hill(z_top=GROUND + 12, z_end=GROUND, up=30 * DEG, down=30 * DEG,
           R_in=25, R_top=18, R_out=25, Lt_in=6, Lt_top=6, Lt_out=6, tag_up="hop", tag_down="hop")
    b.straight(6, "track")
    b.hill(z_top=GROUND + 8, z_end=GROUND, up=25 * DEG, down=25 * DEG,
           R_in=25, R_top=18, R_out=25, Lt_in=6, Lt_top=6, Lt_out=6, tag_up="hop", tag_down="hop")
    b.straight(10, "track")
    b.straight(70, "brakes")
    return b.build()


def real_drop(drop_m: float, angle_deg: float, lift_angle_deg: float = 30.0, ds: float = 0.1,
              peak_g: float = 3.5) -> Track:
    """A plain first drop: lift -> crest -> straight dive at the published angle -> pull-out.
    Used to check the model against real coasters' published top speeds. The pull-out
    radius is sized for about `peak_g` at the bottom (real hypercoasters list 4-4.5 g)."""
    v_est2 = 2 * 9.81 * drop_m
    R_out = v_est2 / (9.81 * (peak_g - 1))
    b = TrackBuilder(ds=ds, z0=GROUND + drop_m - 12)
    b.hill(z_top=GROUND + drop_m, z_end=GROUND, up=lift_angle_deg * DEG, down=angle_deg * DEG,
           R_in=30, R_top=18, R_out=R_out, Lt_in=6, Lt_top=6, Lt_out=20,
           tag_up="lift", tag_down="drop")
    b.straight(60, "track")
    return b.build()


# Published numbers (feet, mph, degrees, lift type and speed). Sources in README.
REAL_COASTERS = [
    # name,                drop ft, speed mph, angle, lift speed mph
    ("Magnum XL-200",       194.7, 72, 60, 6),
    ("Apollo's Chariot",    210.0, 73, 65, 6),
    ("Nitro",               215.0, 80, 68, 6),
    ("Diamondback",         215.0, 80, 74, 6),
    ("Behemoth",            226.0, 77, 75, 6),
    ("Millennium Force",    300.0, 93, 80, 15),
    ("Fury 325",            320.0, 95, 81, 6),
]
