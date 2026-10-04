"""Joint-space and Cartesian trajectories that respect the design velocity/acceleration limits.

* :func:`plan_joint` - time-optimal-ish synchronised trapezoid: one normalised profile shared by
  all joints, with the blend fraction and duration chosen so no joint exceeds vmax/amax.
* :func:`plan_waypoints` - chained joint segments (stop at each waypoint).
* :func:`plan_cartesian_line` - straight TCP line with orientation slerp, IK at ~100 Hz with
  continuity checks, smoothed with a clamped cubic spline and retimed until within limits.

Trajectories are stored densely (default 500 Hz = the sim timestep) as ``t, q, qd, qdd``.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicSpline

from burgers.control.kinematics import IKError, Kinematics
from burgers.params import load_params

DT = 0.002


class TrajectoryError(RuntimeError):
    """Raised when a path cannot be planned (unreachable, branch jump, discontinuity)."""


@dataclass
class Trajectory:
    """Dense joint trajectory: ``t`` (N,), ``q``/``qd``/``qdd`` (N, 6)."""

    t: np.ndarray
    q: np.ndarray
    qd: np.ndarray
    qdd: np.ndarray

    @property
    def duration(self) -> float:
        """Total duration (s)."""
        return float(self.t[-1] - self.t[0])

    def sample(self, t: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(q, qd, qdd) at time ``t`` (linear interpolation, clamped to the ends)."""
        t = float(np.clip(t, self.t[0], self.t[-1]))
        i = int(np.clip(np.searchsorted(self.t, t) - 1, 0, len(self.t) - 2))
        w = (t - self.t[i]) / max(self.t[i + 1] - self.t[i], 1e-12)
        lerp = lambda a: (1 - w) * a[i] + w * a[i + 1]  # noqa: E731
        return lerp(self.q), lerp(self.qd), lerp(self.qdd)

    @staticmethod
    def hold(q: np.ndarray, duration: float, dt: float = DT) -> Trajectory:
        """Stationary trajectory at ``q``."""
        n = max(2, int(round(duration / dt)) + 1)
        t = np.linspace(0.0, duration, n)
        z = np.zeros((n, 6))
        return Trajectory(t, np.tile(np.asarray(q, float), (n, 1)), z, z.copy())

    @staticmethod
    def concat(parts: list[Trajectory]) -> Trajectory:
        """Concatenate trajectories in time (each part starts where the previous ended)."""
        ts, qs, qds, qdds = [], [], [], []
        t0 = 0.0
        for k, p in enumerate(parts):
            s = 0 if k == 0 else 1
            ts.append(p.t[s:] - p.t[0] + t0)
            qs.append(p.q[s:])
            qds.append(p.qd[s:])
            qdds.append(p.qdd[s:])
            t0 = ts[-1][-1]
        return Trajectory(np.concatenate(ts), np.concatenate(qs), np.concatenate(qds), np.concatenate(qdds))

    def max_abs(self) -> tuple[np.ndarray, np.ndarray]:
        """Per-joint peak |qd| and |qdd|."""
        return np.abs(self.qd).max(axis=0), np.abs(self.qdd).max(axis=0)


def _trapezoid(tau: np.ndarray, alpha: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Normalised trapezoid s(tau), s'(tau), s''(tau) on tau in [0,1] with blend fraction alpha."""
    c = 1.0 / (alpha * (1.0 - alpha))           # peak s''
    v = 1.0 / (1.0 - alpha)                     # peak s'
    s = np.where(tau < alpha, 0.5 * c * tau ** 2,
                 np.where(tau <= 1 - alpha, 0.5 * c * alpha ** 2 + v * (tau - alpha),
                          1.0 - 0.5 * c * (1.0 - tau) ** 2))
    sd = np.where(tau < alpha, c * tau, np.where(tau <= 1 - alpha, v, c * (1.0 - tau)))
    sdd = np.where(tau < alpha, c, np.where(tau <= 1 - alpha, 0.0, -c))
    return s, sd, sdd


def plan_joint(q0: np.ndarray, q1: np.ndarray, vmax: np.ndarray | None = None, amax: np.ndarray | None = None,
               scale: float = 1.0, dt: float = DT) -> Trajectory:
    """Synchronised trapezoidal move q0 -> q1 within ``scale``*vmax and ``scale``*amax."""
    p = load_params()
    vmax = (p.vmax if vmax is None else np.asarray(vmax)) * scale
    amax = (p.amax if amax is None else np.asarray(amax)) * scale
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    dq = q1 - q0
    adq = np.abs(dq)
    if adq.max() < 1e-9:
        return Trajectory.hold(q1, dt)
    best_T, best_a = np.inf, 0.5
    for alpha in np.linspace(0.05, 0.5, 46):
        T = max(np.max(adq / (vmax * (1 - alpha))), np.sqrt(np.max(adq / (amax * alpha * (1 - alpha)))))
        if T < best_T:
            best_T, best_a = T, alpha
    T = float(np.ceil(best_T / dt) * dt)
    t = np.arange(0.0, T + dt / 2, dt)
    s, sd, sdd = _trapezoid(np.clip(t / T, 0.0, 1.0), best_a)
    return Trajectory(t, q0 + np.outer(s, dq), np.outer(sd / T, dq), np.outer(sdd / T ** 2, dq))


def plan_waypoints(qs: list[np.ndarray], scale: float = 1.0, dwell: float = 0.0, dt: float = DT) -> Trajectory:
    """Chain synchronised joint moves through the waypoints, optionally dwelling at each."""
    parts = []
    for a, b in zip(qs[:-1], qs[1:], strict=True):
        parts.append(plan_joint(a, b, scale=scale, dt=dt))
        if dwell > 0:
            parts.append(Trajectory.hold(b, dwell, dt))
    return Trajectory.concat(parts)


# ----------------------------------------------------------------------------- Cartesian
def _log_rot(R: np.ndarray) -> np.ndarray:
    """Rotation vector of R."""
    c = np.clip((np.trace(R) - 1) / 2, -1.0, 1.0)
    th = np.arccos(c)
    if th < 1e-9:
        return np.zeros(3)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if np.pi - th < 1e-6:
        # 180 deg: axis from the symmetric part
        A = (R + np.eye(3)) / 2
        k = int(np.argmax(np.diag(A)))
        axis = A[:, k] / np.sqrt(A[k, k])
        return axis * th
    return w * th / (2 * np.sin(th))


def _exp_rot(w: np.ndarray) -> np.ndarray:
    """Rotation matrix of rotation vector w (Rodrigues)."""
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def plan_cartesian_line(kin: Kinematics, q0: np.ndarray, p1: np.ndarray, R1: np.ndarray,
                        v: float = 0.10, a: float = 0.40, w: float = 1.0, rate: float = 100.0,
                        dt: float = DT, max_retime: int = 6) -> Trajectory:
    """Straight-line TCP move from FK(q0) to (p1, R1) with orientation slerp.

    The path parameter follows a trapezoid with linear speed ``v`` (m/s), acceleration ``a``
    (m/s^2) and angular speed ``w`` (rad/s). IK runs at ``rate`` Hz seeded with the previous
    sample; a branch jump or a step larger than 1.5*vmax/rate raises :class:`TrajectoryError`.
    The samples are spline-smoothed and the move is slowed until joint vmax/amax hold.
    """
    p = kin.p
    q0 = np.asarray(q0, float)
    p0, R0 = kin.fk(q0)
    p1 = np.asarray(p1, float)
    L = float(np.linalg.norm(p1 - p0))
    wrot = _log_rot(R0.T @ R1)
    ang = float(np.linalg.norm(wrot))
    if L < 1e-6 and ang < 1e-6:
        return Trajectory.hold(q0, dt, dt)
    T = max(L / v + v / a, ang / w + 0.3, 2.0 / rate)
    for _ in range(max_retime):
        n = max(3, int(np.ceil(T * rate)) + 1)
        ts = np.linspace(0.0, T, n)
        alpha = min(0.5, (v / a) / T) if L > 1e-6 else 0.3
        s, _, _ = _trapezoid(ts / T, max(alpha, 0.05))
        qs = [q0]
        step_lim = 1.5 * p.vmax * (T / (n - 1)) + 1e-3
        for si in s[1:]:
            pi = p0 + si * (p1 - p0)
            Ri = R0 @ _exp_rot(si * wrot)
            try:
                qi = kin.ik(pi, Ri, qs[-1])
            except IKError as e:
                raise TrajectoryError(f"line leaves the workspace at s={si:.3f}: {e}") from None
            if np.any(np.abs(qi - qs[-1]) > step_lim):
                raise TrajectoryError(f"joint discontinuity at s={si:.3f} (branch change or singularity)")
            qs.append(qi)
        Q = np.array(qs)
        spl = CubicSpline(ts, Q, bc_type="clamped")
        tt = np.arange(0.0, T + dt / 2, dt)
        tt[-1] = min(tt[-1], T)
        traj = Trajectory(tt, spl(tt), spl(tt, 1), spl(tt, 2))
        vpk, apk = traj.max_abs()
        k = max(np.max(vpk / p.vmax), np.sqrt(np.max(apk / p.amax)))
        if k <= 1.0:
            traj.q[-1] = Q[-1]
            return traj
        T *= k * 1.05
    raise TrajectoryError("could not retime the Cartesian line within joint limits")
