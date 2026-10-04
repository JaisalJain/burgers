"""``BurgersSim``: a small wrapper around the MuJoCo lab scene.

It loads the scene, resets to keyframes, steps, commands joints and the gripper, reads state,
classifies contacts, renders cameras, executes trajectories with tracking/torque reports, and
checks planned paths for collisions before they run.

Servo emulation in :meth:`BurgersSim.execute`: the sim servo is a P controller with damping
(kp, kv) on top of the motor's back-EMF line (joint damping). Pure position commands lag by
``(damping + kv) * qd / kp`` (about 9 deg at 2 rad/s on J1), so the commanded position carries a
velocity/inertia feedforward offset::

    ctrl = q_ref + ((damping + kv) * qd_ref + (M qdd_ref)_i + frictionloss * sign(qd_ref)) / kp

This is the equivalent of the velocity feedforward a servo driver applies; the torque it needs
still passes through the actuator's force limit (stall torque).
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field
from typing import Callable, Iterable

import mujoco
import numpy as np

from burgers.collision_check import ROBOT_BODIES
from burgers.kinematics import Kinematics
from burgers.scene import SceneConfig, SceneInfo, build_model
from burgers.trajectory import Trajectory

ARM_JOINTS = ("j1", "j2", "j3", "j4", "j5", "j6")
PAD_CLOSED_GAP = 0.0004      # m, pad-to-pad gap at finger q = 0
FINGERS = ("finger_l", "finger_r")


def make_renderer(model: mujoco.MjModel, height: int, width: int) -> mujoco.Renderer:
    """Offscreen renderer; on a GL backend failure, raise with a hint on how to fix it."""
    try:
        return mujoco.Renderer(model, height, width)
    except Exception as e:  # backend-specific error types (EGL, OSMesa, GLFW)
        from burgers.runtime import EGL_HINT
        raise RuntimeError(f"{EGL_HINT} (MUJOCO_GL={os.environ.get('MUJOCO_GL', 'unset')}: {e})") from e


@dataclass
class Contact:
    """One contact, by body/geom name, with its class."""

    body1: str
    body2: str
    geom1: str
    geom2: str
    kind: str          # robot-robot | robot-scene | robot-specimen | specimen-scene | specimen-specimen | scene-scene

    @property
    def pair(self) -> tuple[str, str]:
        """Sorted body-name pair."""
        return tuple(sorted((self.body1, self.body2)))


@dataclass
class ExecReport:
    """Tracking and torque statistics of one executed trajectory."""

    duration: float
    rms_err_deg: np.ndarray
    max_err_deg: np.ndarray
    max_torque_frac: np.ndarray          # max |qfrc_actuator| / stall per joint
    unexpected_contacts: list[Contact] = field(default_factory=list)
    aborted: bool = False

    def ok(self, rms_deg: float = 1.0, torque_frac: float = 0.9) -> bool:
        """Gate: RMS tracking and torque margins satisfied, no unexpected contacts."""
        return bool(np.all(self.rms_err_deg <= rms_deg) and np.all(self.max_torque_frac <= torque_frac)
                    and not self.unexpected_contacts and not self.aborted)


class BurgersSim:
    """MuJoCo lab scene with arm/gripper helpers."""

    def __init__(self, cfg: SceneConfig | None = None, model: mujoco.MjModel | None = None,
                 info: SceneInfo | None = None):
        if model is None:
            model, info, _ = build_model(cfg)
        self.m: mujoco.MjModel = model
        self.d = mujoco.MjData(model)
        self.info = info
        self.kin = Kinematics.default()
        m = self.m
        self.qadr = np.array([m.jnt_qposadr[m.joint(j).id] for j in ARM_JOINTS])
        self.dadr = np.array([m.jnt_dofadr[m.joint(j).id] for j in ARM_JOINTS])
        self.act = np.array([m.actuator(f"a_{j}").id for j in ARM_JOINTS])
        self.grip_act = m.actuator("a_grip").id
        self.finger_qadr = np.array([m.jnt_qposadr[m.joint(f).id] for f in FINGERS])
        self.kp = m.actuator_gainprm[self.act, 0].copy()
        self.kv = -m.actuator_biasprm[self.act, 2].copy()
        self.damping = m.dof_damping[self.dadr].copy()
        self.frictionloss = m.dof_frictionloss[self.dadr].copy()
        self.stall = m.actuator_forcerange[self.act, 1].copy()
        self.robot_bodies = {m.body(b).id for b in ROBOT_BODIES}
        self.finger_bodies = {m.body(f).id for f in FINGERS}
        self.specimen_bodies = {i for i in range(m.nbody) if m.body(i).name.startswith("spec_")}
        self.tcp_id = m.body("tcp").id
        self._renderers: dict[tuple[int, int], mujoco.Renderer] = {}
        self._scratch = mujoco.MjData(m)
        self._Mvec = np.zeros(m.nv)
        self.q_cmd = np.zeros(6)
        self.grip_cmd = 0.0

    # ------------------------------------------------------------------ basics
    def reset(self, key: str = "home") -> None:
        """Reset to a keyframe and run forward kinematics."""
        mujoco.mj_resetDataKeyframe(self.m, self.d, self.m.key(key).id)
        mujoco.mj_forward(self.m, self.d)
        self.q_cmd = self.q.copy()
        self.grip_cmd = self.gripper_width

    @property
    def t(self) -> float:
        """Sim time (s)."""
        return float(self.d.time)

    @property
    def q(self) -> np.ndarray:
        """Arm joint positions (rad)."""
        return self.d.qpos[self.qadr].copy()

    @property
    def qd(self) -> np.ndarray:
        """Arm joint velocities (rad/s)."""
        return self.d.qvel[self.dadr].copy()

    @property
    def torques(self) -> np.ndarray:
        """Actuator torque at each arm joint, incl. routed gravity compensation (N*m)."""
        return self.d.qfrc_actuator[self.dadr].copy()

    def tcp_pose(self) -> tuple[np.ndarray, np.ndarray]:
        """TCP position and rotation in the world frame."""
        return self.d.xpos[self.tcp_id].copy(), self.d.xmat[self.tcp_id].reshape(3, 3).copy()

    def set_q_target(self, q: np.ndarray, qd: np.ndarray | None = None, qdd: np.ndarray | None = None) -> None:
        """Command joint targets, with optional velocity/acceleration feedforward."""
        q = np.asarray(q, float)
        self.q_cmd = q.copy()
        ctrl = q.copy()
        if qd is not None:
            qd = np.asarray(qd, float)
            tau = (self.damping + self.kv) * qd + self.frictionloss * np.tanh(qd / 0.05)
            if qdd is not None:
                self._Mvec[:] = 0.0
                self._Mvec[self.dadr] = qdd
                res = np.zeros(self.m.nv)
                mujoco.mj_mulM(self.m, self.d, res, self._Mvec)
                tau = tau + res[self.dadr]
            ctrl = ctrl + tau / self.kp
        lo, hi = self.m.actuator_ctrlrange[self.act].T
        self.d.ctrl[self.act] = np.clip(ctrl, lo, hi)

    # ------------------------------------------------------------------ gripper
    @property
    def gripper_width(self) -> float:
        """Pad-to-pad opening (m)."""
        return float(self.d.qpos[self.finger_qadr].sum() + PAD_CLOSED_GAP)

    def gripper_set(self, width: float) -> None:
        """Command the pad opening (m); closing below an object's width squeezes it with the
        actuator's force limit (20 N)."""
        self.grip_cmd = float(width)
        lo, hi = self.m.actuator_ctrlrange[self.grip_act]
        self.d.ctrl[self.grip_act] = np.clip((width - PAD_CLOSED_GAP) / 2.0, lo, hi)

    def gripper_open(self, width: float = 0.060) -> None:
        """Open the gripper (default fully)."""
        self.gripper_set(width)

    def gripper_close(self, width: float = 0.0) -> None:
        """Close the gripper toward ``width`` (force-limited)."""
        self.gripper_set(width)

    # ------------------------------------------------------------------ stepping
    def step(self, n: int = 1) -> None:
        """Advance the physics by ``n`` steps."""
        mujoco.mj_step(self.m, self.d, nstep=n)

    def settle(self, duration: float, on_step: Callable[["BurgersSim"], None] | None = None) -> None:
        """Hold the current commands for ``duration`` seconds."""
        for _ in range(int(round(duration / self.m.opt.timestep))):
            self.step()
            if on_step is not None:
                on_step(self)

    # ------------------------------------------------------------------ contacts
    def _classify(self, b1: int, b2: int) -> str:
        def cls(b: int) -> str:
            if b in self.robot_bodies:
                return "robot"
            if b in self.specimen_bodies:
                return "specimen"
            return "scene"
        a, b = sorted((cls(b1), cls(b2)), key=["robot", "specimen", "scene"].index)
        return f"{a}-{b}"

    def contacts(self, data: mujoco.MjData | None = None) -> list[Contact]:
        """All current contacts, classified."""
        d = self.d if data is None else data
        m = self.m
        out = []
        for c in d.contact[: d.ncon]:
            b1, b2 = int(m.geom_bodyid[c.geom1]), int(m.geom_bodyid[c.geom2])
            out.append(Contact(m.body(b1).name, m.body(b2).name, m.geom(c.geom1).name, m.geom(c.geom2).name,
                               self._classify(b1, b2)))
        return out

    @staticmethod
    def unexpected(contacts: Iterable[Contact], allowed: set[tuple[str, str]]) -> list[Contact]:
        """Robot contacts (robot-robot, robot-scene, robot-specimen) not in ``allowed`` body pairs."""
        return [c for c in contacts if c.kind.startswith("robot") and c.pair not in allowed]

    # ------------------------------------------------------------------ rendering
    def render(self, camera: str, width: int = 640, height: int = 480) -> np.ndarray:
        """RGB image (H, W, 3) from a named camera."""
        key = (width, height)
        if key not in self._renderers:
            self._renderers[key] = make_renderer(self.m, height, width)
        r = self._renderers[key]
        r.update_scene(self.d, camera=camera)
        return r.render().copy()

    def close(self) -> None:
        """Release GL resources."""
        for r in self._renderers.values():
            r.close()
        self._renderers.clear()

    # ------------------------------------------------------------------ execution
    def execute(self, traj: Trajectory, grip_width: float | None = None,
                allowed: set[tuple[str, str]] | None = None,
                on_step: Callable[["BurgersSim"], None] | None = None,
                abort_on_contact: bool = False, settle: float = 0.0) -> ExecReport:
        """Track ``traj`` (feedforward position servo), then optionally hold for ``settle`` s.

        Unexpected robot contacts (not in ``allowed``) are collected in the report.
        """
        allowed = allowed or set()
        if grip_width is not None:
            self.gripper_set(grip_width)
        dt = self.m.opt.timestep
        n = int(round(traj.duration / dt))
        t0 = self.t
        err = np.zeros((n + 1, 6))
        tq = np.zeros(6)
        bad: dict[tuple[str, str], Contact] = {}
        aborted = False
        for k in range(n + 1):
            q, qd, qdd = traj.sample(k * dt)
            self.set_q_target(q, qd, qdd)
            self.step()
            if on_step is not None:
                on_step(self)
            q_ref, _, _ = traj.sample(self.t - t0)
            err[k] = self.q - q_ref
            tq = np.maximum(tq, np.abs(self.torques) / self.stall)
            if self.d.ncon:
                for c in self.unexpected(self.contacts(), allowed):
                    bad.setdefault(c.pair, c)
                if bad and abort_on_contact:
                    aborted = True
                    break
        if settle > 0 and not aborted:
            self.set_q_target(traj.q[-1])
            for _ in range(int(round(settle / dt))):
                self.step()
                if on_step is not None:
                    on_step(self)
                tq = np.maximum(tq, np.abs(self.torques) / self.stall)
                if self.d.ncon:
                    for c in self.unexpected(self.contacts(), allowed):
                        bad.setdefault(c.pair, c)
        e = np.degrees(err)
        return ExecReport(traj.duration, np.sqrt((e ** 2).mean(axis=0)), np.abs(e).max(axis=0), tq,
                          list(bad.values()), aborted)

    # ------------------------------------------------------------------ path check
    def check_path(self, traj: Trajectory, allowed: set[tuple[str, str]] | None = None,
                   grip_width: float | None = None, attached: str | None = None,
                   rate: float = 50.0) -> list[Contact]:
        """Kinematically sweep ``traj`` on a scratch copy of the current state.

        Returns the unexpected robot contacts (empty list = path is clear). ``attached`` names a
        held specimen body that moves rigidly with the TCP; its contacts with the scene are
        reported unless allowed. ``grip_width`` None keeps the current finger opening. Contact
        pairs already present at the first sample (e.g. a grasped specimen still on its seat) are
        tolerated until they first separate.
        """
        allowed = allowed or set()
        m, s = self.m, self._scratch
        s.qpos[:] = self.d.qpos
        s.qvel[:] = 0
        if grip_width is not None:
            s.qpos[self.finger_qadr] = np.clip((grip_width - PAD_CLOSED_GAP) / 2, 0, 0.03)
        rel = None
        if attached is not None:
            bid = m.body(attached).id
            jadr = m.jnt_qposadr[m.body_jntadr[bid]]
            p_t, R_t = self.tcp_pose()
            p_o = self.d.xpos[bid].copy()
            R_o = self.d.xmat[bid].reshape(3, 3).copy()
            rel = (jadr, R_t.T @ (p_o - p_t), R_t.T @ R_o)
        step = max(1, int(round(1.0 / (rate * m.opt.timestep))))
        idx = list(range(0, len(traj.t), step)) + [len(traj.t) - 1]
        bad: dict[tuple[str, str], Contact] = {}
        initial: set[tuple[str, str]] | None = None
        for i in idx:
            s.qpos[self.qadr] = traj.q[i]
            mujoco.mj_kinematics(m, s)
            if rel is not None:
                jadr, dp, dR = rel
                p_t = s.xpos[self.tcp_id]
                R_t = s.xmat[self.tcp_id].reshape(3, 3)
                s.qpos[jadr:jadr + 3] = p_t + R_t @ dp
                qt = np.zeros(4)
                mujoco.mju_mat2Quat(qt, (R_t @ dR).reshape(9))
                s.qpos[jadr + 3:jadr + 7] = qt
            mujoco.mj_forward(m, s)
            cs = self.contacts(s)
            hits = self.unexpected(cs, allowed)
            if attached is not None:
                hits += [c for c in cs if attached in (c.body1, c.body2) and c.kind == "specimen-scene"
                         and c.pair not in allowed]
            pairs = {c.pair for c in hits}
            if initial is None:
                initial = pairs
            else:
                initial &= pairs                   # an initial pair stops being tolerated once it separates
            for c in hits:
                if c.pair not in initial:
                    bad.setdefault(c.pair, c)
        return list(bad.values())
