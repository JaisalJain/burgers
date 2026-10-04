"""Forward and inverse kinematics of the Burgers arm.

Kinematic layout (zero pose = arm straight up, "candle"); J4/J5/J6 meet at the wrist centre::

    p_wrist = Rz(q1) [ (0,0,d1) + Ry(q2) (0,0,a2) + Ry(q2+q3) (0,0,a3) ]
    R_tcp   = Rz(q1) Ry(q2+q3) Rz(q4) Ry(q5) Rz(q6)
    p_tcp   = p_wrist + d6 * R_tcp[:, 2]

The closed-form IK returns up to 8 branches (shoulder front/back x elbow up/down x wrist
flip), expanded with +-2pi variants of the roll joints and filtered by joint limits.
"""
from __future__ import annotations

import itertools
from dataclasses import dataclass

import numpy as np

from burgers.params import ArmParams, load_params

TWO_PI = 2.0 * np.pi
SINGULAR_EPS = 1e-6
# per-joint weights for "nearest solution" (big joints cost more to move)
DIST_WEIGHTS = np.array([1.5, 1.5, 1.2, 1.0, 1.0, 0.8])


class IKError(ValueError):
    """Raised when a target is unreachable or no solution respects the joint limits."""


def Rz(t: float) -> np.ndarray:
    """Rotation about z."""
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def Ry(t: float) -> np.ndarray:
    """Rotation about y."""
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def topdown_rot(yaw: float) -> np.ndarray:
    """Tool rotation pointing straight down; finger axis (tool +Y) at ``yaw`` from world +Y.

    With yaw = 0 the tool frame is Ry(pi): x_t = -X, y_t = +Y, z_t = -Z.
    """
    return Rz(yaw) @ np.array([[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]])


def finger_axis_yaw(R: np.ndarray) -> float:
    """Yaw of the finger axis (tool +Y) projected on the world XY plane, measured from +Y."""
    y = R[:, 1]
    return float(np.arctan2(-y[0], y[1]))


def wrap_pi(a: np.ndarray | float) -> np.ndarray | float:
    """Wrap angle(s) to (-pi, pi]."""
    return (np.asarray(a) + np.pi) % TWO_PI - np.pi


def rot_angle(Ra: np.ndarray, Rb: np.ndarray) -> float:
    """Geodesic angle between two rotation matrices (rad)."""
    c = (np.trace(Ra.T @ Rb) - 1.0) / 2.0
    return float(np.arccos(np.clip(c, -1.0, 1.0)))


@dataclass
class Kinematics:
    """FK/IK for one parameter set (defaults to ``docs/design_params.yaml``)."""

    p: ArmParams

    @classmethod
    def default(cls) -> "Kinematics":
        """Kinematics with the design parameters from the yaml."""
        return cls(load_params())

    # ------------------------------------------------------------------ FK
    def fk(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """TCP position (m) and rotation for joint vector ``q`` (rad, 6)."""
        p = self.p
        R = Rz(q[0]) @ Ry(q[1])
        pos = np.array([0.0, 0.0, p.d1]) + R @ np.array([0.0, 0.0, p.a2])
        R = R @ Ry(q[2])
        pos = pos + R @ np.array([0.0, 0.0, p.a3])
        R = R @ Rz(q[3]) @ Ry(q[4]) @ Rz(q[5])
        return pos + p.d6 * R[:, 2], R

    def wrist_centre(self, pos: np.ndarray, R: np.ndarray) -> np.ndarray:
        """Wrist centre for a TCP pose."""
        return pos - self.p.d6 * R[:, 2]

    # ------------------------------------------------------------------ IK
    def _arm_branches(self, pw: np.ndarray) -> list[tuple[float, float, float]]:
        """(q1, q2, q3) solutions placing the wrist centre at ``pw``."""
        p = self.p
        r = np.hypot(pw[0], pw[1])
        s = pw[2] - p.d1
        D = (r * r + s * s - p.a2 ** 2 - p.a3 ** 2) / (2 * p.a2 * p.a3)
        if abs(D) > 1.0 + 1e-12:
            return []
        D = float(np.clip(D, -1.0, 1.0))
        q1_front = np.arctan2(pw[1], pw[0]) if r > 1e-12 else 0.0
        out = []
        for q1, reach in ((q1_front, r), (wrap_pi(q1_front + np.pi), -r)):
            for sign in (1.0, -1.0):        # elbow "up" (q3 > 0, bends toward +X) first
                q3 = sign * np.arccos(D)
                q2 = np.arctan2(reach, s) - np.arctan2(p.a3 * np.sin(q3), p.a2 + p.a3 * np.cos(q3))
                out.append((float(q1), float(wrap_pi(q2)), float(q3)))
        return out

    def _wrist_branches(self, q1: float, q23: float, R: np.ndarray, q4_ref: float) -> list[tuple[float, float, float]]:
        """(q4, q5, q6) solutions for the wrist given the arm angles."""
        R36 = (Rz(q1) @ Ry(q23)).T @ R
        c5 = float(np.clip(R36[2, 2], -1.0, 1.0))
        s5 = np.hypot(R36[0, 2], R36[1, 2])
        if s5 < SINGULAR_EPS:
            # q4 and q6 are coupled (q4 + q6 or q4 - q6 fixed): keep q4 at its reference
            q5 = 0.0 if c5 > 0 else np.pi
            phi = np.arctan2(R36[1, 0], R36[0, 0])
            q4 = q4_ref
            q6 = phi - q4 if c5 > 0 else q4 - phi
            return [(q4, q5, float(wrap_pi(q6)))]
        q5 = np.arctan2(s5, c5)
        q4 = np.arctan2(R36[1, 2], R36[0, 2])
        q6 = np.arctan2(R36[2, 1], -R36[2, 0])
        return [(float(q4), float(q5), float(q6)),
                (float(wrap_pi(q4 + np.pi)), float(-q5), float(wrap_pi(q6 + np.pi)))]

    def ik_all(self, pos: np.ndarray, R: np.ndarray, q_ref: np.ndarray | None = None,
               limits: bool = True) -> list[np.ndarray]:
        """All IK solutions (elbow-up first), with 2pi variants of j1/j4/j6, filtered by limits."""
        q_ref = np.zeros(6) if q_ref is None else np.asarray(q_ref, float)
        pw = self.wrist_centre(np.asarray(pos, float), np.asarray(R, float))
        sols = []
        for q1, q2, q3 in self._arm_branches(pw):
            for q4, q5, q6 in self._wrist_branches(q1, q2 + q3, R, q_ref[3]):
                base = np.array([q1, q2, q3, q4, q5, q6])
                for k1, k4, k6 in itertools.product((0, -1, 1), repeat=3):
                    q = base + TWO_PI * np.array([k1, 0, 0, k4, 0, k6])
                    if not limits or self.p.within_limits(q):
                        sols.append(q)
        uniq: list[np.ndarray] = []
        for q in sols:
            if not any(np.allclose(q, u, atol=1e-9) for u in uniq):
                uniq.append(q)
        return uniq

    def ik(self, pos: np.ndarray, R: np.ndarray, q_ref: np.ndarray | None = None,
           elbow_up_only: bool = False) -> np.ndarray:
        """IK solution closest to ``q_ref`` (weighted joint distance); raises :class:`IKError`."""
        q_ref = np.zeros(6) if q_ref is None else np.asarray(q_ref, float)
        sols = self.ik_all(pos, R, q_ref)
        if elbow_up_only:
            sols = [q for q in sols if q[2] >= 0.0]
        if not sols:
            raise IKError(f"no in-limit IK solution for pos={np.round(pos, 4)}")
        cost = [float(np.sum(DIST_WEIGHTS * (q - q_ref) ** 2)) + (0.0 if q[2] >= 0 else 1e-3) for q in sols]
        return sols[int(np.argmin(cost))].copy()

    # ------------------------------------------------------------- numeric
    def jacobian(self, q: np.ndarray, eps: float = 1e-7) -> np.ndarray:
        """6x6 geometric Jacobian [v; w] of the TCP by finite differences."""
        p0, R0 = self.fk(q)
        J = np.zeros((6, 6))
        for i in range(6):
            dq = np.zeros(6)
            dq[i] = eps
            p1, R1 = self.fk(q + dq)
            J[:3, i] = (p1 - p0) / eps
            dR = R1 @ R0.T
            J[3:, i] = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) / (2 * eps)
        return J

    def ik_dls(self, pos: np.ndarray, R: np.ndarray, q0: np.ndarray, iters: int = 200,
               damping: float = 1e-2, rot_weight: float = 0.1, tol: float = 1e-6) -> tuple[np.ndarray, float]:
        """Damped-least-squares IK from ``q0`` with joint-limit clamping.

        Returns ``(q, residual)`` where the residual is ``|dp| + rot_weight*|dtheta|``. Use it for
        poses the analytic solver cannot reach exactly (best effort, nearest feasible pose).
        """
        q = np.clip(np.asarray(q0, float).copy(), self.p.lower, self.p.upper)
        W = np.diag([1, 1, 1, rot_weight, rot_weight, rot_weight])
        res = np.inf
        for _ in range(iters):
            pc, Rc = self.fk(q)
            dR = R @ Rc.T
            ang = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) / 2.0
            e = np.concatenate([pos - pc, ang])
            res = float(np.linalg.norm(e[:3]) + rot_weight * np.linalg.norm(e[3:]))
            if res < tol:
                break
            J = W @ self.jacobian(q)
            dq = J.T @ np.linalg.solve(J @ J.T + damping ** 2 * np.eye(6), W @ e)
            q = np.clip(q + dq, self.p.lower, self.p.upper)
        return q, res

    def solve(self, pos: np.ndarray, R: np.ndarray, q_ref: np.ndarray | None = None,
              tol: float = 1e-4) -> np.ndarray:
        """Analytic IK, falling back to DLS when no exact in-limit solution exists."""
        try:
            return self.ik(pos, R, q_ref)
        except IKError:
            q, res = self.ik_dls(pos, R, np.zeros(6) if q_ref is None else q_ref)
            if res > tol:
                raise IKError(f"target unreachable (DLS residual {res:.4g})") from None
            return q

    def topdown_ik(self, pos: np.ndarray, yaw: float, q_ref: np.ndarray | None = None,
                   symmetric: int = 2) -> tuple[np.ndarray, float]:
        """Top-down IK; tries yaw + k*2pi/symmetric (gripper is 2-fold symmetric) and returns (q, yaw)."""
        best, best_cost = None, np.inf
        q_ref = self.p.poses["home"] if q_ref is None else np.asarray(q_ref)
        for k in range(symmetric):
            y = float(wrap_pi(yaw + k * TWO_PI / symmetric))
            try:
                q = self.ik(pos, topdown_rot(y), q_ref)
            except IKError:
                continue
            c = float(np.sum(DIST_WEIGHTS * (q - q_ref) ** 2))
            if c < best_cost:
                best, best_cost = (q, y), c
        if best is None:
            raise IKError(f"no top-down solution at {np.round(pos, 4)}")
        return best
