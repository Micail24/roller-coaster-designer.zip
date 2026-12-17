"""Track geometry.

A track is built the way real coaster designers do it: by saying how fast the
track should *bend* along its length (its curvature), not by drawing x-y-z
points. Every bend starts and ends with a "clothoid" ramp, where the curvature
grows steadily from zero, so riders never feel a sudden jolt.

The builder makes pieces (straight, pitch bend, turn, hill, loop), joins them,
and then works out positions, the direction of travel (T), how fast it bends
(K = dT/ds), and the rider's "up" and "right" directions at every point.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

G = 9.81
DEG = np.pi / 180
EZ = np.array([0.0, 0.0, 1.0])


@dataclass
class Track:
    """A finished track, sampled every `ds` metres along its centre line."""

    s: np.ndarray          # distance along the track (m), shape (N,)
    P: np.ndarray          # positions x, y, z (m), shape (N, 3)
    T: np.ndarray          # unit direction of travel
    K: np.ndarray          # curvature vector dT/ds (1/m), points toward the bend's centre
    U: np.ndarray          # rider's "up" before banking (unit, perpendicular to T)
    R: np.ndarray          # rider's "right" = T x U
    tag: np.ndarray        # what each point is: station, lift, drop, loop, hill, turn, brakes...
    bank: np.ndarray = field(default=None)   # extra roll angle (rad) about T, set by bank_turns()

    def __post_init__(self):
        if self.bank is None:
            self.bank = np.zeros(len(self.s))

    @property
    def length(self) -> float:
        return float(self.s[-1])

    def at(self, s_query, name: str):
        """Linear interpolation of one per-point array (or each column of it) at positions s."""
        arr = getattr(self, name)
        s_query = np.asarray(s_query, dtype=float)
        if arr.ndim == 1:
            return np.interp(s_query, self.s, arr)
        return np.stack([np.interp(s_query, self.s, arr[:, i]) for i in range(arr.shape[1])], axis=-1)

    def section(self, name: str) -> np.ndarray:
        """Boolean mask of the points with this tag."""
        return self.tag == name

    def span(self, name: str) -> tuple[float, float]:
        """Start and end distance of a tagged section."""
        idx = np.flatnonzero(self.section(name))
        return float(self.s[idx[0]]), float(self.s[idx[-1]])


class TrackBuilder:
    """Join curvature pieces into a track. Angles in radians, lengths in metres."""

    def __init__(self, ds: float = 0.1, z0: float = 1.0):
        self.ds = ds
        self.z0 = z0
        self.kp: list[np.ndarray] = []   # pitch curvature (dθ/ds) per sample
        self.ky: list[np.ndarray] = []   # yaw curvature (dψ/ds) per sample
        self.dy: list[np.ndarray] = []   # sideways shift per sample (keeps loops from hitting themselves)
        self.tags: list[np.ndarray] = []
        self.theta = 0.0                 # current pitch (nose up +)
        self.z = z0                      # current height

    # ------------------------------------------------------------------ building blocks
    def _n(self, L: float) -> int:
        return max(int(round(L / self.ds)), 0)

    def _ramp(self, k0: float, k1: float, L: float) -> np.ndarray:
        n = self._n(L)
        u = (np.arange(n) + 0.5) / max(n, 1)
        return k0 + (k1 - k0) * u

    def _bend_profile(self, th0: float, th1: float, R: float, Lt: float) -> np.ndarray:
        """Curvature samples that turn the track from angle th0 to th1.
        Ramp up over Lt, hold 1/R, ramp down over Lt (clothoid - arc - clothoid)."""
        d = th1 - th0
        if abs(d) < 1e-12:
            return np.zeros(0)
        k = np.sign(d) / R
        Lc = abs(d) * R - Lt              # each ramp turns k*Lt/2, so the two ramps turn k*Lt
        if Lc < -1e-9:
            raise ValueError(f"transition {Lt} m is too long for a {abs(d) / DEG:.0f} deg bend of radius {R} m")
        prof = np.concatenate([self._ramp(0, k, Lt), self._ramp(k, k, max(Lc, 0.0)), self._ramp(k, 0, Lt)])
        return prof * d / (prof.sum() * self.ds)   # exact angle despite rounding to whole samples

    def _dz(self, th0: float, kp: np.ndarray) -> np.ndarray:
        """Height change of each sample of a pitch-curvature profile that starts at pitch th0."""
        th = th0 + np.cumsum(kp) * self.ds - kp * self.ds / 2
        return np.sin(th) * self.ds

    def _append(self, kp, tag, ky=None, dy=None):
        n = len(kp)
        if n == 0:
            return
        self.z += self._dz(self.theta, kp).sum()
        self.theta += kp.sum() * self.ds
        self.kp.append(np.asarray(kp, float))
        self.ky.append(np.zeros(n) if ky is None else np.asarray(ky, float))
        self.dy.append(np.zeros(n) if dy is None else np.asarray(dy, float))
        self.tags.append(np.full(n, tag, dtype=object))

    # ------------------------------------------------------------------ pieces
    def straight(self, L: float, tag: str = "track"):
        self._append(np.zeros(self._n(L)), tag)
        return self

    def pitch_bend(self, th1: float, R: float, Lt: float, tag: str = "track"):
        self._append(self._bend_profile(self.theta, th1, R, Lt), tag)
        return self

    def turn(self, dpsi: float, R: float, Lt: float, tag: str = "turn"):
        """A level left (+) or right (-) turn of dpsi radians."""
        assert abs(self.theta) < 1e-9, "turns are built on level track"
        ky = self._bend_profile(0.0, dpsi, R, Lt)
        self._append(np.zeros(len(ky)), tag, ky=ky)
        return self

    def hill(self, z_top: float, z_end: float, up: float, down: float,
             R_in: float, R_top: float, R_out: float,
             Lt_in: float = 8.0, Lt_top: float = 6.0, Lt_out: float = 10.0,
             tag_up: str = "hill", tag_down: str = "hill"):
        """Climb at angle `up`, crest at height z_top, dive at angle `down`, level out at z_end.
        The two straight parts are sized so the heights come out exactly."""
        b1 = self._bend_profile(self.theta, up, R_in, Lt_in)
        b2 = self._bend_profile(up, -down, R_top, Lt_top)
        b3 = self._bend_profile(-down, 0.0, R_out, Lt_out)
        dz1 = self._dz(self.theta, b1).sum()
        dz2 = np.cumsum(self._dz(up, b2))
        dz3 = self._dz(-down, b3).sum()
        L1 = (z_top - self.z - dz1 - dz2.max()) / np.sin(up)
        z_after_crest = self.z + dz1 + L1 * np.sin(up) + dz2[-1]
        L2 = (z_end - z_after_crest - dz3) / np.sin(-down)
        if L1 < 0 or L2 < 0:
            raise ValueError(f"hill to {z_top} m does not fit these radii (L1={L1:.1f}, L2={L2:.1f})")
        self._append(b1, tag_up)
        self.straight(L1, tag_up)
        self._append(b2, tag_down)
        self.straight(L2, tag_down)
        self._append(b3, tag_down)
        return self

    def loop(self, height: float, shape: float, offset: float = 4.0, tag: str = "loop"):
        """A vertical loop `height` metres tall.

        shape = 1.0  -> a circle (curvature jumps from 0 to 2/height at the entry).
        shape = 0.0  -> a pure clothoid "teardrop" (curvature ramps from 0 up to a tight top and back).
        In between, `shape` is the fraction of the loop's length that is a circular arc at the top.
        `offset` shifts the exit sideways so the track clears its own entry.
        """
        assert abs(self.theta) < 1e-9, "loops start on level track"

        def profile(scale: float, ds: float) -> np.ndarray:
            Lt, Lc = scale * (1 - shape) / 2, scale * shape
            k = 2 * np.pi / (Lt + Lc)
            n_t, n_c = int(round(Lt / ds)), int(round(Lc / ds))
            u_t = (np.arange(n_t) + 0.5) / max(n_t, 1)
            prof = np.concatenate([k * u_t, np.full(n_c, k), k * (1 - u_t)])
            return prof * 2 * np.pi / (prof.sum() * ds)

        # The shape scales linearly with length, so find the height of a 1000 m-long version once.
        unit = profile(1000.0, 0.05)
        th = np.cumsum(unit) * 0.05 - unit * 0.025
        h_unit = (np.cumsum(np.sin(th)) * 0.05).max()
        kp = profile(1000.0 * height / h_unit, self.ds)
        u = (np.arange(len(kp)) + 0.5) / len(kp)
        dy = np.sin(np.pi * u)
        dy *= offset / dy.sum()
        self._append(kp, tag, dy=dy)
        self.theta -= 2 * np.pi          # a full turn brings the pitch back to level
        return self

    # ------------------------------------------------------------------ finish
    def build(self) -> Track:
        ds = self.ds
        kp, ky, dy = (np.concatenate(a) for a in (self.kp, self.ky, self.dy))
        tag = np.concatenate(self.tags)
        th = np.cumsum(kp) * ds - kp * ds / 2          # pitch at the middle of each sample
        ps = np.cumsum(ky) * ds - ky * ds / 2          # heading
        Tn = np.column_stack([np.cos(th) * np.cos(ps), np.cos(th) * np.sin(ps), np.sin(th)])
        left = np.column_stack([-np.sin(ps), np.cos(ps), np.zeros_like(ps)])
        dP = Tn * ds + dy[:, None] * left
        P = np.vstack([[0.0, 0.0, self.z0], [0.0, 0.0, self.z0] + np.cumsum(dP, axis=0)])
        s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(dP, axis=1))])
        tag = np.concatenate([tag[:1], tag])

        T = np.gradient(P, s, axis=0)
        T /= np.linalg.norm(T, axis=1, keepdims=True)
        K = np.gradient(T, s, axis=0)
        K -= np.sum(K * T, axis=1, keepdims=True) * T  # keep it exactly perpendicular to T

        # Rider "up": carry it along the track without twisting it (parallel transport).
        # Through a loop it rotates with the track, so at the top it points down.
        U = np.empty_like(T)
        u = np.array([0.0, 0.0, 1.0])
        for i in range(len(T)):
            u = u - np.dot(u, T[i]) * T[i]
            u /= np.linalg.norm(u)
            U[i] = u
        R = np.cross(T, U)

        # A loop with a sideways shift is not flat, so carrying "up" through it leaves the
        # seat rolled ~15 degrees at the exit. Real loops have a little built-in roll to
        # undo this; spread a matching roll smoothly over each loop so riders exit upright.
        idx = np.flatnonzero(tag == "loop")
        if len(idx):
            for run in np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1):
                e = run[-1]
                target = EZ - T[e, 2] * T[e]
                target /= np.linalg.norm(target)
                alpha = np.arctan2(target @ R[e], target @ U[e])
                beta = np.zeros(len(T))
                u = (np.arange(len(run)) + 1) / len(run)
                beta[run] = alpha * (1 - np.cos(np.pi * u)) / 2
                beta[e + 1:] = alpha
                c, sn = np.cos(beta)[:, None], np.sin(beta)[:, None]
                U, R = c * U + sn * R, c * R - sn * U
        return Track(s=s, P=P, T=T, K=K, U=U, R=R, tag=tag)
