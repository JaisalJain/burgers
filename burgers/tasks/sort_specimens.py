"""Scripted "expert" for the anchor task: sort lab specimens via an inspection fixture.

Per specimen (explicit state machine, :class:`Stage`)::

    PREGRASP (80 mm above) -> DESCEND (Cartesian line) -> CLOSE (force-limited)
    -> VERIFY_GRASP (finger gap ~ object width, both fingers touching) -> LIFT -> VERIFY_LIFT
    -> TO_FIXTURE -> PLACE -> RELEASE -> RETREAT -> INSPECT (wrist-camera snapshot)
    -> REGRASP (descend/close/verify/lift at the fixture) -> TO_BIN (PASS/FAIL by label)
    -> LOWER (into the bin, just above the floor or the stack below) -> DROP (gentle release) -> NEXT

A failed grasp verification is retried once (re-open, re-plan from the current object pose);
a second failure skips the specimen and logs the stage. Every motion segment is swept with
:meth:`BurgersSim.check_path` before it runs; unexpected robot contacts during execution are
logged as unintended collisions.

Specimen poses and pass/fail labels come from simulator ground truth (vision is Phase 4).
"""
from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import asdict, dataclass, field
from enum import Enum, auto
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

from burgers.control.kinematics import IKError, topdown_rot, wrap_pi
from burgers.control.trajectory import Trajectory, TrajectoryError, plan_cartesian_line, plan_joint
from burgers.robot import BurgersSim
from burgers.world.scene import SPECIMEN_DIMS

TASK = "Pick each specimen from the tray, inspect it on the fixture, and sort it into the PASS or FAIL bin."


class Stage(Enum):
    """States of the per-specimen sorting state machine."""

    PREGRASP = auto()
    DESCEND = auto()
    CLOSE = auto()
    VERIFY_GRASP = auto()
    LIFT = auto()
    VERIFY_LIFT = auto()
    TO_FIXTURE = auto()
    PLACE = auto()
    RELEASE = auto()
    RETREAT = auto()
    INSPECT = auto()
    REGRASP = auto()
    TO_BIN = auto()
    LOWER = auto()
    DROP = auto()
    NEXT = auto()
    RETRY = auto()
    SKIP = auto()


class PlanError(RuntimeError):
    """A motion segment could not be planned or failed its collision sweep."""


@dataclass
class SortParams:
    """Tunable task parameters (SI units)."""

    approach: float = 0.080            # pre-grasp / lift height above the grasp pose
    open_margin: float = 0.012         # open width = object width + margin
    close_cmd: float = 0.0             # commanded width when closing (force limit does the rest)
    close_time: float = 0.40
    release_time: float = 0.35
    gap_tol: tuple[float, float] = (-0.004, 0.002)   # accepted finger gap - object width
    lift_tol: float = 0.005            # object centre vs TCP after lifting
    place_clear: float = 0.0015        # release height above the seat
    drop_clear: float = 0.025          # object bottom above the bin rim when arriving over the bin
    bin_clearance: float = 0.004       # release gap: object bottom above the bin floor / stack below
    release_margin: float = 0.006      # gripper opening beyond the object width when releasing in a bin
    inspect_height: float = 0.09       # wrist camera above the fixture seat for the snapshot
    line_speed: float = 0.10
    joint_scale: float = 1.0           # fraction of vmax/amax for joint moves
    max_retries: int = 1
    obs_noise: float = 0.0             # std (m) of xy noise on observed specimen positions (perception
                                       # / open-loop error stand-in); 0 = ground truth
    noise_seed: int = 0


@dataclass
class SpecimenResult:
    """Outcome for one specimen."""

    sid: str
    kind: str
    label: str                       # PASS | FAIL (ground truth)
    final_bin: str | None = None     # bin it ended up in (None = elsewhere)
    correct: bool = False
    failed_stage: str | None = None
    retries: int = 0
    cycle_time: float = 0.0
    inspect_image: str | None = None


@dataclass
class EpisodeResult:
    """Outcome and metrics of one episode."""

    index: int
    seed: int
    specimens: list[SpecimenResult]
    unintended_contacts: list[str] = field(default_factory=list)
    max_torque_frac: list[float] = field(default_factory=list)
    duration: float = 0.0
    rms_track_deg: list[float] = field(default_factory=list)

    @property
    def n_correct(self) -> int:
        """Specimens that ended in the correct bin."""
        return sum(s.correct for s in self.specimens)

    @property
    def success(self) -> bool:
        """All specimens sorted correctly with no unintended collisions."""
        return self.n_correct == len(self.specimens) and not self.unintended_contacts

    def to_dict(self) -> dict:
        """JSON-friendly dict."""
        d = asdict(self)
        d.update(n_correct=self.n_correct, success=self.success)
        return d


# ----------------------------------------------------------------------------- randomisation
@dataclass
class EpisodeSetup:
    """Per-episode randomisation outcome."""

    order: list[str]                  # specimen ids in picking order
    labels: dict[str, bool]           # sid -> passed
    placement: dict[str, str]         # sid -> pocket name


def randomize_episode(sim: BurgersSim, rng: np.random.Generator, jitter: dict[str, float] | None = None,
                      yaw_range: float = math.radians(30), min_specimens: int = 6) -> EpisodeSetup:
    """Reset to home and randomise which pockets are filled, poses, labels and order.

    Mounts: +-5 mm xy, yaw +-30 deg (cosmetic for a cylinder); coupons: +-2.5 mm, yaw +-30 deg.
    Unused specimens go to the out-of-reach staging plate.
    """
    jitter = jitter or {"mount": 0.005, "coupon": 0.0025}
    info = sim.info
    sim.reset("home")
    by_kind = {k: [s for s in info.specimens if s.kind == k] for k in ("mount", "coupon")}
    pockets = {k: [p for p in info.pockets if p.kind == k] for k in ("mount", "coupon")}
    while True:
        n = {k: int(rng.integers(max(1, len(v) - 1), len(v) + 1)) for k, v in by_kind.items()}
        if sum(n.values()) >= min(min_specimens, sum(len(v) for v in by_kind.values())):
            break
    placement, used = {}, []
    for k in ("mount", "coupon"):
        specs = list(rng.permutation(len(by_kind[k])))[: n[k]]
        slots = list(rng.permutation(len(pockets[k])))[: n[k]]
        for si, pi in zip(specs, slots, strict=True):
            placement[by_kind[k][si].sid] = pockets[k][pi].name
            used.append(by_kind[k][si].sid)
    staging = iter(info.staging)
    m, d = sim.m, sim.d
    for sp in info.specimens:
        jadr = m.jnt_qposadr[m.joint(f"spec_{sp.sid}_jnt").id]
        h = SPECIMEN_DIMS[sp.kind]["height"]
        if sp.sid in placement:
            seat = info.pocket(placement[sp.sid]).seat
            off = rng.uniform(-jitter[sp.kind], jitter[sp.kind], 2)
            pos = seat + np.array([off[0], off[1], h / 2 + 2e-4])
            yaw = rng.uniform(-yaw_range, yaw_range)
        else:
            pos = next(staging) + np.array([0, 0, h / 2 + 2e-4])
            yaw = 0.0
        d.qpos[jadr:jadr + 3] = pos
        d.qpos[jadr + 3:jadr + 7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        d.qvel[m.jnt_dofadr[m.joint(f"spec_{sp.sid}_jnt").id]:][:6] = 0
    mujoco.mj_forward(m, d)
    sim.settle(0.3)
    labels = {s.sid: bool(rng.random() < 0.5) for s in info.specimens}
    order = [used[i] for i in rng.permutation(len(used))]
    return EpisodeSetup(order, labels, placement)


# ----------------------------------------------------------------------------- expert
class SortExpert:
    """State-machine expert that sorts the specimens of one episode."""

    def __init__(self, sim: BurgersSim, params: SortParams | None = None,
                 on_step: Callable[[BurgersSim], None] | None = None,
                 inspect_dir: Path | None = None,
                 fail_injector: Callable[[Stage, str, int], bool] | None = None):
        self.sim = sim
        self.p = params or SortParams()
        self.on_step = on_step
        self.inspect_dir = inspect_dir
        self.fail_injector = fail_injector
        self.log: list[tuple[float, str, str]] = []          # (t, sid, stage) transitions
        self._contacts: dict[str, str] = {}
        self._torque = np.zeros(6)
        self._sq_err = np.zeros(6)
        self._n_err = 0
        self._noise_rng = np.random.default_rng(self.p.noise_seed)

    # ------------------------------------------------------------------ helpers
    def _spec_pose(self, sid: str) -> tuple[np.ndarray, float]:
        bid = self.sim.m.body(f"spec_{sid}").id
        R = self.sim.d.xmat[bid].reshape(3, 3)
        return self.sim.d.xpos[bid].copy(), float(math.atan2(R[1, 0], R[0, 0]))

    def _observe(self, sid: str) -> np.ndarray:
        """Specimen position as the planner sees it (ground truth + optional xy noise)."""
        p, _ = self._spec_pose(sid)
        if self.p.obs_noise > 0:
            p[:2] += self._noise_rng.normal(0.0, self.p.obs_noise, 2)
        return p

    @staticmethod
    def _allowed(sid: str | None) -> set[tuple[str, str]]:
        if sid is None:
            return set()
        return {tuple(sorted(("finger_l", f"spec_{sid}"))), tuple(sorted(("finger_r", f"spec_{sid}")))}

    def _grasp_yaw(self, sid: str, slot_yaw: float) -> float:
        kind = self.sim.info.specimen(sid).kind
        if kind == "mount":
            return slot_yaw
        _, psi = self._spec_pose(sid)
        return float(slot_yaw + wrap_pi((psi - slot_yaw) * 4) / 4)      # psi + k*90 deg nearest the slot

    def _run(self, traj: Trajectory, sid: str | None, stage: Stage, attached: str | None = None,
             grip: float | None = None, extra_allowed: set[tuple[str, str]] | None = None) -> None:
        allowed = self._allowed(sid) | (extra_allowed or set())
        bad = self.sim.check_path(traj, allowed, grip_width=grip, attached=attached)
        if bad:
            raise PlanError(f"{stage.name}: path blocked by {[c.pair for c in bad]}")
        rep = self.sim.execute(traj, grip_width=grip, allowed=allowed, on_step=self.on_step)
        self._torque = np.maximum(self._torque, rep.max_torque_frac)
        self._sq_err += rep.rms_err_deg ** 2
        self._n_err += 1
        for c in rep.unexpected_contacts:
            self._contacts.setdefault(f"{c.body1}-{c.body2}", f"{stage.name} ({sid})")

    def _joint_to(self, pos: np.ndarray, yaw: float, sid: str | None, stage: Stage, attached: str | None = None,
                  grip: float | None = None, exact_yaw: bool = False) -> float:
        try:
            q, yaw_used = self.sim.kin.topdown_ik(pos, yaw, self.sim.q_cmd, symmetric=1 if exact_yaw else 2)
        except IKError as e:
            raise PlanError(f"{stage.name}: {e}") from None
        tr = plan_joint(self.sim.q_cmd, q, scale=self.p.joint_scale)
        try:
            self._run(tr, sid, stage, attached, grip)
        except PlanError:
            # go via a high waypoint above the start, then above the target
            p_now, _ = self.sim.kin.fk(self.sim.q_cmd)
            for v in (p_now, pos):
                for z in (0.20, 0.17, 0.14):
                    try:
                        qv, _ = self.sim.kin.topdown_ik(np.array([v[0], v[1], max(z, v[2])]), yaw_used, self.sim.q_cmd)
                        break
                    except IKError:
                        continue
                else:
                    raise PlanError(f"{stage.name}: no via point above {np.round(v, 3)}") from None
                self._run(plan_joint(self.sim.q_cmd, qv, scale=self.p.joint_scale), sid, stage, attached, grip)
            self._run(plan_joint(self.sim.q_cmd, q, scale=self.p.joint_scale), sid, stage, attached, grip)
        return yaw_used

    def _line_to(self, pos: np.ndarray, yaw: float, sid: str | None, stage: Stage, attached: str | None = None,
                 extra_allowed: set[tuple[str, str]] | None = None) -> None:
        try:
            tr = plan_cartesian_line(self.sim.kin, self.sim.q_cmd, pos, topdown_rot(yaw), v=self.p.line_speed)
        except TrajectoryError as e:
            raise PlanError(f"{stage.name}: {e}") from None
        self._run(tr, sid, stage, attached, extra_allowed=extra_allowed)

    def _hold(self, duration: float) -> None:
        self.sim.set_q_target(self.sim.q_cmd)
        self.sim.settle(duration, self.on_step)

    def _grip(self, width: float, duration: float) -> None:
        self.sim.gripper_set(width)
        self._hold(duration)

    def _verify_grasp(self, sid: str, attempt: int, stage: Stage) -> bool:
        if self.fail_injector and self.fail_injector(stage, sid, attempt):
            return False
        w = self.sim.info.specimen(sid).width
        gap = self.sim.gripper_width - w
        touching = {c.body1 if c.body2 == f"spec_{sid}" else c.body2
                    for c in self.sim.contacts() if f"spec_{sid}" in (c.body1, c.body2)}
        return self.p.gap_tol[0] <= gap <= self.p.gap_tol[1] and {"finger_l", "finger_r"} <= touching

    def _verify_lift(self, sid: str) -> bool:
        p_obj, _ = self._spec_pose(sid)
        p_tcp, _ = self.sim.tcp_pose()
        return float(np.linalg.norm(p_obj - p_tcp)) < self.p.lift_tol

    def _pick(self, sid: str, seat: np.ndarray, slot_yaw: float, res: SpecimenResult, where: str) -> bool:
        """Grasp-and-lift sub-machine with one retry. Returns True when the object is held."""
        sp = self.sim.info.specimen(sid)
        attempt = 0
        stage = Stage.PREGRASP
        yaw = 0.0
        while True:
            self.log.append((self.sim.t, sid, f"{where}:{stage.name}"))
            if stage is Stage.PREGRASP:
                p_obj = self._observe(sid)
                yaw = self._grasp_yaw(sid, slot_yaw)
                self.sim.gripper_set(sp.width + self.p.open_margin)
                yaw = self._joint_to(p_obj + np.array([0, 0, self.p.approach]), yaw, sid, stage,
                                     grip=sp.width + self.p.open_margin)
                stage = Stage.DESCEND
            elif stage is Stage.DESCEND:
                p_tcp, _ = self.sim.tcp_pose()
                try:
                    self._line_to(p_tcp - np.array([0, 0, self.p.approach]), yaw, sid, stage)
                    stage = Stage.CLOSE
                except PlanError as e:
                    # the collision sweep rejected the descent (pose estimate off): re-observe and retry
                    self.log.append((self.sim.t, sid, f"{where}:DESCEND_REJECTED {e}"))
                    stage = Stage.RETRY
            elif stage is Stage.CLOSE:
                self._grip(self.p.close_cmd, self.p.close_time)
                stage = Stage.VERIFY_GRASP
            elif stage is Stage.VERIFY_GRASP:
                stage = Stage.LIFT if self._verify_grasp(sid, attempt, Stage.VERIFY_GRASP) else Stage.RETRY
            elif stage is Stage.LIFT:
                p_tcp, _ = self.sim.tcp_pose()
                self._line_to(p_tcp + np.array([0, 0, self.p.approach]), yaw, sid, stage, attached=f"spec_{sid}")
                stage = Stage.VERIFY_LIFT
            elif stage is Stage.VERIFY_LIFT:
                ok = self._verify_lift(sid) and not (self.fail_injector and
                                                     self.fail_injector(Stage.VERIFY_LIFT, sid, attempt))
                if ok:
                    return True
                stage = Stage.RETRY
            elif stage is Stage.RETRY:
                if attempt >= self.p.max_retries:
                    res.failed_stage = f"{where}:grasp"
                    self._grip(sp.width + self.p.open_margin, self.p.release_time)
                    p_tcp, _ = self.sim.tcp_pose()
                    self._line_to(p_tcp + np.array([0, 0, max(0.0, seat[2] + self.p.approach - p_tcp[2])]),
                                  yaw, sid, Stage.RETRY)
                    return False
                attempt += 1
                res.retries += 1
                self._grip(sp.width + self.p.open_margin, self.p.release_time)
                p_tcp, _ = self.sim.tcp_pose()
                self._line_to(p_tcp + np.array([0, 0, max(0.0, seat[2] + self.p.approach - p_tcp[2])]),
                              yaw, sid, Stage.RETRY)
                stage = Stage.PREGRASP

    def sort_one(self, sid: str, pocket_name: str, passed: bool, episode: int) -> SpecimenResult:
        """Run the full per-specimen state machine."""
        info, sp = self.sim.info, self.sim.info.specimen(sid)
        res = SpecimenResult(sid, sp.kind, "PASS" if passed else "FAIL")
        t0 = self.sim.t
        pocket = info.pocket(pocket_name)
        h = sp.height
        try:
            if not self._pick(sid, pocket.seat, pocket.slot_yaw, res, "tray"):
                return res
            # --- TO_FIXTURE / PLACE / RELEASE / RETREAT
            fx = info.fixture
            place = fx.seat + np.array([0, 0, h / 2 + self.p.place_clear])
            # the specimen may sit a little higher/lower in the fingers than nominal: correct the
            # height (only) so it lands place_clear above the seat instead of being pushed into it
            p_obj, _ = self._spec_pose(sid)
            p_tcp, _ = self.sim.tcp_pose()
            place[2] -= p_obj[2] - p_tcp[2]
            stage = Stage.TO_FIXTURE
            self.log.append((self.sim.t, sid, stage.name))
            yaw = self._joint_to(place + np.array([0, 0, self.p.approach]), fx.slot_yaw, sid, stage,
                                 attached=f"spec_{sid}")
            stage = Stage.PLACE
            self.log.append((self.sim.t, sid, stage.name))
            self._line_to(place, yaw, sid, stage, attached=f"spec_{sid}",
                          extra_allowed={tuple(sorted((f"spec_{sid}", "fixture")))})
            stage = Stage.RELEASE
            self.log.append((self.sim.t, sid, stage.name))
            self._grip(sp.width + self.p.open_margin, self.p.release_time)
            stage = Stage.RETREAT
            self.log.append((self.sim.t, sid, stage.name))
            self._line_to(place + np.array([0, 0, self.p.approach]), yaw, sid, stage)
            # --- INSPECT: wrist camera centred over the specimen
            stage = Stage.INSPECT
            self.log.append((self.sim.t, sid, stage.name))
            R = topdown_rot(yaw)
            cam_off = R @ np.array([0.035, 0.0, 0.0])
            insp = fx.seat + np.array([0, 0, self.p.inspect_height]) - cam_off
            self._joint_to(insp, yaw, None, stage)
            self._hold(0.2)
            if self.inspect_dir is not None:
                self.inspect_dir.mkdir(parents=True, exist_ok=True)
                path = self.inspect_dir / f"ep{episode:04d}_{sid}.png"
                Image.fromarray(self.sim.render("wrist_cam")).save(path)
                res.inspect_image = str(path)
            # --- REGRASP at the fixture
            if not self._pick(sid, fx.seat, fx.slot_yaw, res, "fixture"):
                return res
            # --- TO_BIN / DROP
            stage = Stage.TO_BIN
            self.log.append((self.sim.t, sid, stage.name))
            label = "PASS" if passed else "FAIL"
            b = info.bins[label]
            # the quadrant with the lowest stack (an empty floor spot first): avoids dropping onto
            # another specimen while free floor is left
            spot = min(b["drops"], key=lambda sp: self._stack_top(sid, sp, b)[0])
            above = spot + np.array([0, 0, b["height"] + self.p.drop_clear + h / 2])
            # wrist camera (tool +x, 35 mm off-axis) points to the bin centre so it clears the walls
            d = spot[:2] - b["centre"][:2]
            yaw = self._joint_to(above, float(math.atan2(d[1], d[0])), sid, stage,
                                 attached=f"spec_{sid}", exact_yaw=True)
            # --- LOWER into the bin: lowest collision-free height above the floor / stack
            stage = Stage.LOWER
            self.log.append((self.sim.t, sid, stage.name))
            self._lower_into_bin(sid, above, spot, b, yaw)
            stage = Stage.DROP
            self.log.append((self.sim.t, sid, stage.name))
            self._grip(sp.width + self.p.release_margin, self.p.release_time + 0.15)
            self._line_to(above, yaw, sid, stage)
        except PlanError as e:
            res.failed_stage = str(e).split(":")[0]
            self.log.append((self.sim.t, sid, f"PLAN_ERROR {e}"))
            self.sim.gripper_set(0.060)
        res.cycle_time = self.sim.t - t0
        self.log.append((self.sim.t, sid, Stage.NEXT.name))
        return res

    def run_episode(self, setup: EpisodeSetup, index: int = 0, seed: int = 0) -> EpisodeResult:
        """Sort every specimen in ``setup.order``, return home and score the episode."""
        self._contacts, self._torque = {}, np.zeros(6)
        self._sq_err, self._n_err = np.zeros(6), 0
        t0 = self.sim.t
        results = [self.sort_one(sid, setup.placement[sid], setup.labels[sid], index) for sid in setup.order]
        try:
            home = self.sim.kin.p.poses["home"]
            self.sim.gripper_set(0.0)
            self._run(plan_joint(self.sim.q_cmd, home, scale=self.p.joint_scale), None, Stage.NEXT)
        except PlanError as e:
            self.log.append((self.sim.t, "-", f"PLAN_ERROR home {e}"))
        self._hold(0.5)
        for r in results:
            r.final_bin = self.bin_of(r.sid)
            r.correct = r.final_bin == r.label
            if not r.correct and r.failed_stage is None:
                r.failed_stage = "drop" if r.final_bin else "lost"
        return EpisodeResult(index, seed, results, [f"{k} @ {v}" for k, v in self._contacts.items()],
                             self._torque.round(4).tolist(), self.sim.t - t0,
                             np.sqrt(self._sq_err / max(1, self._n_err)).round(4).tolist())

    def _stack_top(self, sid: str, spot: np.ndarray, b: dict) -> tuple[float, bool]:
        """Highest point of what already lies at a bin drop spot (floor if empty), and whether any."""
        top, stacked = float(b["floor"]), False
        for other in self.sim.info.specimens:
            if other.sid == sid:
                continue
            p, _ = self._spec_pose(other.sid)
            if np.hypot(*(p[:2] - spot[:2])) < 0.025 and p[2] < b["height"] + 0.05:
                # highest point of a possibly tilted specimen: z + h/2·|cos θ| + w/2·sin θ
                cz = abs(self.sim.d.body(f"spec_{other.sid}").xmat[8])
                top = max(top, p[2] + other.height / 2 * cz + other.width / 2 * np.sqrt(max(0.0, 1 - cz * cz)))
                stacked = True
        return top, stacked

    def _release_height(self, sid: str, spot: np.ndarray, b: dict) -> float:
        """TCP height for a gentle release at a bin drop spot.

        As low as possible, but: the gripper body (25 mm behind the TCP) stays 6 mm above the
        rim, the fingertips (20.9 mm past the TCP) stay above whatever already lies at the spot,
        and the specimen's bottom ends ``bin_clearance`` above the floor or that stack.
        """
        h = self.sim.info.specimen(sid).height
        top, stacked = self._stack_top(sid, spot, b)
        finger_gap = self.p.bin_clearance + (0.002 if stacked else 0.0)
        return max(b["height"] + 0.006 - 0.025,
                   top + 0.0209 + finger_gap,
                   top + h / 2 + self.p.bin_clearance)

    def _lower_into_bin(self, sid: str, above: np.ndarray, spot: np.ndarray, b: dict, yaw: float) -> None:
        """Lower the held specimen to the lowest collision-free release height (3 mm search steps)."""
        z = self._release_height(sid, spot, b)
        while z < above[2] - 1e-3:
            target = np.array([above[0], above[1], z])
            try:
                tr = plan_cartesian_line(self.sim.kin, self.sim.q_cmd, target, topdown_rot(yaw), v=self.p.line_speed)
            except TrajectoryError:
                z += 0.003
                continue
            if not self.sim.check_path(tr, self._allowed(sid), attached=f"spec_{sid}"):
                self._run(tr, sid, Stage.LOWER, attached=f"spec_{sid}")
                return
            z += 0.003
        self.log.append((self.sim.t, sid, "LOWER_SKIPPED (no collision-free lower height)"))

    def bin_of(self, sid: str) -> str | None:
        """Which bin the specimen is resting in (None if neither)."""
        p, _ = self._spec_pose(sid)
        for name, b in self.sim.info.bins.items():
            c = b["centre"]
            if abs(p[0] - c[0]) < b["half"] and abs(p[1] - c[1]) < b["half"] and p[2] < b["height"]:
                return name
        return None
