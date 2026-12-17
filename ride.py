"""Ride physics: move a train of cars along a track and work out what riders feel.

The train is rigid, so every car moves at the same speed. Each car feels its
own piece of track, so the front and back seats get different forces:
  - gravity pulls along the track (more for cars on a steep slope),
  - wheel friction pushes back in proportion to how hard the wheels press on the rails,
  - air drag pushes back in proportion to speed squared,
  - a chain pulls the train up the lift at constant speed,
  - magnetic brakes slow it down at the end.

g-forces are what a rider's body feels: (acceleration - gravity) / g, measured in
the seat's own up / right / forward directions. Sitting still = +1 g "up".
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .track import G, Track

EZ = np.array([0.0, 0.0, 1.0])


@dataclass
class Train:
    n_cars: int = 6
    car_spacing: float = 2.2       # m between car centres
    mass: float = 6600.0           # kg, full train with 24 riders
    CdA: float = 1.5               # m^2, drag coefficient x frontal area
    mu: float = 0.02               # effective rolling-resistance coefficient (fitted to real coasters)
    rho: float = 1.2               # kg/m^3 air density

    @property
    def offsets(self) -> np.ndarray:
        """Car positions relative to the train's middle; last = front car."""
        return (np.arange(self.n_cars) - (self.n_cars - 1) / 2) * self.car_spacing

    @property
    def drag_k(self) -> float:
        return 0.5 * self.rho * self.CdA / self.mass


@dataclass
class Operation:
    chain_speed: float = 3.0       # m/s up the lift (and through the station)
    brake_decel: float = 6.0       # m/s^2 from the magnetic brakes
    end_speed: float = 1.5         # m/s the brakes slow the train to
    trim_speed: float = 22.0       # m/s: the trim brake before the hops only acts above this
    dt: float = 0.01               # s, RK4 time step
    t_max: float = 400.0


@dataclass
class Ride:
    track: Track
    train: Train
    t: np.ndarray
    s: np.ndarray                  # train-middle position along the track
    v: np.ndarray                  # train speed
    a: np.ndarray                  # train acceleration along the track
    completed: bool                # False if the train stalled or rolled back
    mu: float = 0.0                # rolling-resistance coefficient used
    s_free: float = 0.0            # where the chain let go
    stall_s: float | None = None

    def car_s(self, car: int) -> np.ndarray:
        return self.s + self.train.offsets[car]


def _prepare(track: Track) -> dict[str, np.ndarray]:
    """Per-point arrays the force calculation needs, computed once per track."""
    return {"Tz": track.T[:, 2], "Kz": track.K[:, 2], "K2": np.sum(track.K ** 2, axis=1),
            "brake": (track.tag == "brakes").astype(float), "trim": (track.tag == "trim").astype(float)}


def _accel(track: Track, pre: dict, train: Train, op: Operation, s: np.ndarray, v: np.ndarray,
           mu: float) -> np.ndarray:
    """Train acceleration along the track. s and v are arrays (one value per moment)."""
    sc = s[:, None] + train.offsets[None, :]
    Tz = np.interp(sc, track.s, pre["Tz"])
    Kz = np.interp(sc, track.s, pre["Kz"])
    K2 = np.interp(sc, track.s, pre["K2"])
    v2 = (v ** 2)[:, None]
    # how hard the wheels press on the rails, per kg: |v^2 K + g (z - Tz T)|
    normal = np.sqrt(np.maximum(v2 ** 2 * K2 + 2 * v2 * G * Kz + G ** 2 * (1 - Tz ** 2), 0.0))
    a = -G * Tz.mean(axis=1) - mu * normal.mean(axis=1) * np.sign(v) - train.drag_k * v * np.abs(v)
    return a - _brake_decel(track, pre, op, s, v)


def _brake_decel(track: Track, pre: dict, op: Operation, s: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Magnetic brakes: the final brake run, and a trim brake that only clips extra speed."""
    on_brakes = np.interp(s, track.s, pre["brake"]) > 0.5
    on_trim = np.interp(s, track.s, pre["trim"]) > 0.5
    return op.brake_decel * (on_brakes * np.tanh(np.maximum(v - op.end_speed, 0.0) / 0.5)
                             + on_trim * np.tanh(np.maximum(v - op.trim_speed, 0.0) / 0.5))


def simulate(track: Track, train: Train | None = None, op: Operation | None = None,
             mu: float | None = None) -> Ride:
    """Run one ride. The chain moves the train at constant speed until its middle passes
    the end of the lift; after that only gravity, friction, drag and brakes act (RK4)."""
    train = train or Train()
    op = op or Operation()
    mu = train.mu if mu is None else mu
    powered = np.isin(track.tag, ["station", "lift"])
    s_lift_end = float(track.s[np.flatnonzero(powered)[-1]]) if powered.any() else 0.0
    s0 = -train.offsets[0] + 0.01                     # back car just on the track
    s_end = track.length - train.offsets[-1]           # front car reaches the end

    # Phase 1: the chain pulls the train at constant speed. It lets go once the train
    # is past the lift and its weight has started to pull it down the other side
    # (average slope of the cars pointing down), like a real lift's crest.
    v0 = op.chain_speed
    ds_ = v0 * op.dt
    s_grid = np.arange(s0, track.length, ds_)
    Tz_mean = np.interp(s_grid[:, None] + train.offsets[None, :], track.s, track.T[:, 2]).mean(axis=1)
    free = (s_grid >= s_lift_end) & (Tz_mean < 0)
    s_free = float(s_grid[np.argmax(free)]) if free.any() else s0
    t1 = np.arange(0.0, max(s_free - s0, 0.0) / v0, op.dt)
    ts, ss, vs = list(t1), list(s0 + v0 * t1), [v0] * len(t1)

    # Phase 2: free running.
    t, s, v = (t1[-1] + op.dt if len(t1) else 0.0), max(s_free, s0), v0
    pre = _prepare(track)
    f = lambda s_, v_: _accel(track, pre, train, op, np.array([s_]), np.array([v_]), mu)[0]
    completed, stall_s = True, None
    while s < s_end:
        k1s, k1v = v, f(s, v)
        k2s, k2v = v + 0.5 * op.dt * k1v, f(s + 0.5 * op.dt * k1s, v + 0.5 * op.dt * k1v)
        k3s, k3v = v + 0.5 * op.dt * k2v, f(s + 0.5 * op.dt * k2s, v + 0.5 * op.dt * k2v)
        k4s, k4v = v + op.dt * k3v, f(s + op.dt * k3s, v + op.dt * k3v)
        s += op.dt / 6 * (k1s + 2 * k2s + 2 * k3s + k4s)
        v += op.dt / 6 * (k1v + 2 * k2v + 2 * k3v + k4v)
        t += op.dt
        ts.append(t), ss.append(s), vs.append(v)
        if v <= 0.05:                                  # stopped: fine on the brakes, a failure anywhere else
            if np.interp(s, track.s, pre["brake"]) < 0.5:
                completed, stall_s = False, s
            break
        if t > op.t_max:
            completed = False
            break

    t, s, v = np.array(ts), np.array(ss), np.array(vs)
    a = np.where(s < s_free, 0.0, _accel(track, pre, train, op, s, v, mu))
    return Ride(track=track, train=train, t=t, s=s, v=v, a=a, completed=completed, mu=mu,
                s_free=s_free, stall_s=stall_s)


def energy_budget(ride: Ride, op: Operation | None = None) -> dict[str, np.ndarray]:
    """Energy per kg of train after the chain lets go: what is left as height + speed,
    and what has gone into the wheels, the air and the brakes. They must add up to a constant."""
    op = op or Operation()
    tr, tn = ride.track, ride.train
    pre = _prepare(tr)
    m = ride.s >= ride.s_free
    t, s, v = ride.t[m], ride.s[m], ride.v[m]
    sc = s[:, None] + tn.offsets[None, :]
    z = np.interp(sc, tr.s, tr.P[:, 2]).mean(axis=1)
    Tz, Kz, K2 = (np.interp(sc, tr.s, pre[k]) for k in ("Tz", "Kz", "K2"))
    v2 = (v ** 2)[:, None]
    normal = np.sqrt(np.maximum(v2 ** 2 * K2 + 2 * v2 * G * Kz + G ** 2 * (1 - Tz ** 2), 0.0)).mean(axis=1)
    p_wheels = ride.mu * normal * np.abs(v)
    p_air = tn.drag_k * np.abs(v) ** 3
    p_brakes = _brake_decel(tr, pre, op, s, v) * v

    def cum(p):
        return np.concatenate([[0.0], np.cumsum((p[1:] + p[:-1]) / 2 * np.diff(t))])

    return {"t": t, "height_and_speed": G * z + 0.5 * v ** 2,
            "wheels": cum(p_wheels), "air": cum(p_air), "brakes": cum(p_brakes)}


def bank_turns(track: Track, ride: Ride, tag: str = "turn") -> None:
    """Bank the turns so a rider in the middle of the train feels no sideways push.
    The tilt angle follows the curvature ramps, so it builds up and unwinds smoothly."""
    mask = track.tag == tag
    order = np.argsort(ride.s)
    v = np.interp(track.s[mask], ride.s[order], ride.v[order])
    f = (v ** 2)[:, None] * track.K[mask] + G * (EZ - track.T[mask, 2:3] * track.T[mask])
    phi = np.arctan2(np.sum(f * track.R[mask], axis=1), np.sum(f * track.U[mask], axis=1))
    track.bank = np.zeros(len(track.s))
    track.bank[mask] = phi


def g_forces(ride: Ride, car: int) -> dict[str, np.ndarray]:
    """g-forces in one car's seat over time, as the seat pushes on the rider:
    vertical (+ = pressed into the seat, -1..0 = "airtime"), lateral (sideways, + = toward
    the rider's right), longitudinal (+ = pressed back into the seat back)."""
    tr = ride.track
    sc = ride.car_s(car)
    T, K, U, R = (tr.at(sc, n) for n in ("T", "K", "U", "R"))
    phi = tr.at(sc, "bank")[:, None]
    Ub = np.cos(phi) * U + np.sin(phi) * R
    Rb = np.cos(phi) * R - np.sin(phi) * U
    f = ride.a[:, None] * T + (ride.v ** 2)[:, None] * K + G * EZ
    return {"vertical": np.sum(f * Ub, axis=1) / G,
            "lateral": np.sum(f * Rb, axis=1) / G,
            "longitudinal": np.sum(f * T, axis=1) / G,
            "s": sc}


def smooth(x: np.ndarray, dt: float, window: float = 0.2) -> np.ndarray:
    """Average over a sliding window. Ride-acceleration limits apply to events lasting
    0.2 s or more, so peaks are judged on 0.2 s averages, not single samples."""
    n = max(int(round(window / dt)), 1)
    k = np.ones(n) / n
    pad = np.pad(x, (n // 2, n - 1 - n // 2), mode="edge")
    return np.convolve(pad, k, mode="valid")
