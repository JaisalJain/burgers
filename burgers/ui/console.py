"""Persistent sim session: one world, one viewer window, many commands.

:class:`Console` interprets text commands (``home``, ``move 0.2 0.1 0.12``, ``close``,
``sort 2`` …) against a single :class:`~burgers.robot.BurgersSim`. It is front-end agnostic:

* :class:`ViewerSession` opens the MuJoCo viewer once and keeps the physics running in a
  background thread (the arm holds its pose between commands), while the terminal prompt
  runs in the main thread. Ctrl+C cancels the running command; ``quit`` or closing the
  window ends the session.
* Headless use (tests, SSH, scripting) calls :meth:`Console.execute` directly.
"""
from __future__ import annotations

import math
import queue
import shlex
import sys
import threading
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from burgers.control.kinematics import IKError, topdown_rot
from burgers.control.trajectory import Trajectory, TrajectoryError, plan_cartesian_line, plan_joint
from burgers.robot import ARM_JOINTS, BurgersSim
from burgers.tasks.sort_specimens import EpisodeSetup, SortExpert, randomize_episode
from burgers.ui.narrate import StageNarrator

PROMPT = "burgers> "


class CommandError(Exception):
    """A command could not be carried out (bad arguments, unreachable, collision)."""


class Cancelled(Exception):
    """The running command was cancelled (Ctrl+C)."""


@dataclass
class Command:
    """One console command."""

    usage: str
    help: str
    fn: Callable[[list[str]], None]


class Console:
    """Command interpreter over one simulator."""

    def __init__(self, sim: BurgersSim, hook: Callable[[BurgersSim], None] | None = None,
                 out: Callable[[str], None] | None = None, frontend: ViewerSession | None = None):
        self.sim = sim
        self.hook = hook                       # physics-step hook: live viewer pacing + cancel check
        self.out = out or (lambda s: print(s, flush=True))
        self.frontend = frontend
        self._shuffle_seed = 0
        self.errors = 0                        # failed commands (scripted runs exit non-zero)
        self.commands: dict[str, Command] = {
            "home": Command("home", "move to the home pose (gripper down over the tray)",
                            lambda a: self._pose("home", a)),
            "rest": Command("rest", "move to the rest pose (folded)", lambda a: self._pose("rest", a)),
            "zero": Command("zero", "move to the zero pose (arm straight up)", lambda a: self._pose("zero", a)),
            "move": Command("move X Y Z [YAW]", "TCP to (X, Y, Z) m with the gripper pointing down; finger yaw in deg",
                            self._move),
            "line": Command("line X Y Z [YAW]", "like move, but along a straight Cartesian line", self._line),
            "joints": Command("joints J1 J2 J3 J4 J5 J6", "move to absolute joint angles [deg]", self._joints),
            "jog": Command("jog JOINT DEG", "move one joint by DEG, e.g. 'jog j1 30' or 'jog 5 -10'", self._jog),
            "open": Command("open [MM]", "open the gripper (default fully, 60 mm)", self._open),
            "close": Command("close", "close the gripper (force-limited to 20 N)", lambda a: self._grip_to(0.0)),
            "grip": Command("grip MM", "set the gripper opening [mm]", self._grip),
            "sort": Command("sort [N]", "sort N (default: all remaining) specimens: tray → inspect → PASS/FAIL bin",
                            self._sort),
            "shuffle": Command("shuffle [SEED]", "new random tray: which pockets, poses, labels (resets the arm)",
                               self._shuffle),
            "reset": Command("reset", "reset the world: home pose, default tray", self._reset),
            "status": Command("status", "joint angles, TCP pose, gripper, contacts", self._status),
            "speed": Command("speed X", "viewer playback speed (1 = real time)", self._speed),
            "view": Command("view free|front|top|wrist", "viewer camera", self._view),
            "help": Command("help [COMMAND]", "list commands, or show one", self._help),
        }
        self._reset([], announce=False)

    # ------------------------------------------------------------------ dispatch
    def execute(self, line: str) -> bool:
        """Run one input line (commands separated by ';'). Returns False if the user asked to quit."""
        for part in line.split(";"):
            words = shlex.split(part.strip(), comments=True)
            if not words:
                continue
            name, args = words[0].lower(), words[1:]
            if name in ("quit", "exit", "q"):
                return False
            cmd = self.commands.get(name)
            if cmd is None:
                self.errors += 1
                self.out(f"unknown command '{name}' - type 'help'")
                return True
            try:
                cmd.fn(args)
            except CommandError as e:
                self.errors += 1
                self.out(f"error: {e}")
                return True
            except Cancelled:
                self.sim.set_q_target(self.sim.q)
                self.out("cancelled - holding the current pose")
                return True
        return True

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def _floats(args: list[str], n_min: int, n_max: int, usage: str) -> list[float]:
        if not n_min <= len(args) <= n_max:
            raise CommandError(f"usage: {usage}")
        try:
            return [float(a) for a in args]
        except ValueError:
            raise CommandError(f"usage: {usage} (numbers expected)") from None

    def _held(self) -> str | None:
        """Specimen currently gripped (touching both fingers), if any."""
        touching: dict[str, set[str]] = {}
        for c in self.sim.contacts():
            for a, b in ((c.body1, c.body2), (c.body2, c.body1)):
                if a.startswith("spec_") and b in ("finger_l", "finger_r"):
                    touching.setdefault(a, set()).add(b)
        held = [s for s, f in touching.items() if len(f) == 2]
        return held[0] if held else None

    def _execute(self, traj: Trajectory, what: str, target: np.ndarray | None = None) -> None:
        held = self._held()
        allowed = {tuple(sorted((f, held))) for f in ("finger_l", "finger_r")} if held else set()
        hits = self.sim.check_path(traj, allowed, attached=held)
        if hits:
            raise CommandError(f"path to {what} would collide: "
                               + ", ".join(f"{a}-{b}" for a, b in sorted({c.pair for c in hits})))
        self.sim.execute(traj, allowed=allowed, on_step=self.hook, settle=0.2)
        p, _ = self.sim.tcp_pose()
        msg = f"{what}: {traj.duration:.2f} s, TCP ({p[0]*1e3:.1f}, {p[1]*1e3:.1f}, {p[2]*1e3:.1f}) mm"
        if target is not None:
            msg += f", error {np.linalg.norm(p - target) * 1e3:.2f} mm"
        if held:
            msg += f", holding {held[5:]}"
        self.out(msg)

    def _goto_q(self, q: np.ndarray, what: str, target: np.ndarray | None = None) -> None:
        if not self.sim.kin.p.within_limits(q):
            lo, hi = np.degrees(self.sim.kin.p.lower), np.degrees(self.sim.kin.p.upper)
            raise CommandError("outside the joint limits: " + ", ".join(
                f"j{i + 1} {lo[i]:.0f}..{hi[i]:.0f}" for i in range(6)))
        self._execute(plan_joint(self.sim.q, q), what, target)

    def _settle(self, seconds: float) -> None:
        self.sim.set_q_target(self.sim.q_cmd)
        self.sim.settle(seconds, self.hook)

    # ------------------------------------------------------------------ motion
    def _pose(self, name: str, args: list[str]) -> None:
        q = self.sim.kin.p.poses[name]
        self._goto_q(q, name, self.sim.kin.fk(q)[0])

    def _target(self, args: list[str], usage: str) -> tuple[np.ndarray, float]:
        v = self._floats(args, 3, 4, usage)
        p = np.array(v[:3])
        if np.abs(p).max() > 1.0:
            raise CommandError("X Y Z are in metres (e.g. 'move 0.2 0.1 0.12')")
        return p, math.radians(v[3]) if len(v) == 4 else 0.0

    def _move(self, args: list[str]) -> None:
        p, yaw = self._target(args, self.commands["move"].usage)
        try:
            q, _ = self.sim.kin.topdown_ik(p, yaw, q_ref=self.sim.q)
        except IKError:
            raise CommandError("unreachable with the gripper pointing down: keep 0.12-0.31 m from the "
                               "base axis and a sensible height") from None
        self._goto_q(q, f"move to ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f})", p)

    def _line(self, args: list[str]) -> None:
        p, yaw = self._target(args, self.commands["line"].usage)
        try:
            traj = plan_cartesian_line(self.sim.kin, self.sim.q, p, topdown_rot(yaw))
        except TrajectoryError as e:
            raise CommandError(f"no straight line from the current pose ({e}); use 'move' instead") from None
        self._execute(traj, f"line to ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f})", p)

    def _joints(self, args: list[str]) -> None:
        q = np.radians(self._floats(args, 6, 6, self.commands["joints"].usage))
        self._goto_q(q, "joints")

    def _jog(self, args: list[str]) -> None:
        if len(args) != 2:
            raise CommandError(f"usage: {self.commands['jog'].usage}")
        j = args[0].lower().lstrip("j")
        if j not in {"1", "2", "3", "4", "5", "6"}:
            raise CommandError("JOINT is j1..j6")
        delta = self._floats(args[1:], 1, 1, self.commands["jog"].usage)[0]
        q = self.sim.q.copy()
        q[int(j) - 1] += math.radians(delta)
        self._goto_q(q, f"jog {ARM_JOINTS[int(j) - 1]} {delta:+.1f} deg")

    # ------------------------------------------------------------------ gripper
    def _grip_to(self, width: float) -> None:
        self.sim.gripper_set(width)
        last = self.sim.gripper_width
        for _ in range(30):                      # until the fingers stop moving (max 3 s)
            self._settle(0.1)
            w = self.sim.gripper_width
            if abs(w - last) < 2e-4:
                break
            last = w
        held = self._held()
        self.out(f"gripper {self.sim.gripper_width * 1e3:.1f} mm" + (f", holding {held[5:]}" if held else ""))

    def _open(self, args: list[str]) -> None:
        mm = self._floats(args, 0, 1, self.commands["open"].usage)
        self._grip_to(mm[0] * 1e-3 if mm else 0.060)

    def _grip(self, args: list[str]) -> None:
        mm = self._floats(args, 1, 1, self.commands["grip"].usage)[0]
        if not 0 <= mm <= 60:
            raise CommandError("the gripper opens 0-60 mm")
        self._grip_to(mm * 1e-3)

    # ------------------------------------------------------------------ task
    def _sort(self, args: list[str]) -> None:
        n = int(self._floats(args, 0, 1, self.commands["sort"].usage)[0]) if args else len(self.pending)
        if not self.pending:
            raise CommandError("the tray is empty - use 'shuffle' or 'reset' for a new tray")
        if self._held():
            raise CommandError("the gripper is holding a specimen - 'open' it first")
        batch = self.pending[:n]
        setup = EpisodeSetup(batch, self.setup.labels, self.setup.placement)
        expert = SortExpert(self.sim)
        narrator = StageNarrator(expert, setup, write=lambda s: print(s, end="", flush=True))
        hook = self.hook
        expert.on_step = (lambda s: (narrator(s), hook(s))) if hook else narrator
        try:
            res = expert.run_episode(setup)
        except Cancelled:
            if narrator.mid_line:
                print(flush=True)
            self.out("(the tray is now partly sorted - 'reset' or 'shuffle' for a clean start)")
            raise
        self.pending = [s for s in self.pending if s not in batch]
        self.out(f"sorted {res.n_correct}/{len(res.specimens)} correctly, "
                 f"{len(res.unintended_contacts)} unintended collisions; {len(self.pending)} left on the tray")

    def _shuffle(self, args: list[str]) -> None:
        if args:
            self._shuffle_seed = int(self._floats(args, 1, 1, self.commands["shuffle"].usage)[0])
        else:
            self._shuffle_seed += 1
        self.setup = randomize_episode(self.sim, np.random.default_rng(self._shuffle_seed))
        self.pending = list(self.setup.order)
        self._settle(0.2)
        self.out(f"new tray (seed {self._shuffle_seed}): {len(self.pending)} specimens - "
                 + ", ".join(f"{s} {'PASS' if self.setup.labels[s] else 'FAIL'}" for s in self.pending))

    def _reset(self, args: list[str], announce: bool = True) -> None:
        self.sim.reset("home")
        info = self.sim.info
        self.setup = EpisodeSetup([s.sid for s in info.specimens if s.sid in info.default_assignment],
                                  {s.sid: s.passed for s in info.specimens}, dict(info.default_assignment))
        self.pending = list(self.setup.order)
        if announce:
            self._settle(0.2)
            self.out("world reset: home pose, default tray")

    # ------------------------------------------------------------------ info / view
    def _status(self, args: list[str]) -> None:
        q = np.degrees(self.sim.q)
        p, R = self.sim.tcp_pose()
        yaw = math.degrees(math.atan2(-R[0, 1], R[1, 1]))
        down = math.degrees(math.acos(np.clip(-R[2, 2], -1, 1)))
        robot = sorted({f"{c.body1}-{c.body2}" for c in self.sim.contacts() if c.kind.startswith("robot")})
        self.out("joints [deg]  " + "  ".join(f"j{i + 1} {v:7.2f}" for i, v in enumerate(q)))
        self.out(f"TCP [mm]      ({p[0]*1e3:.1f}, {p[1]*1e3:.1f}, {p[2]*1e3:.1f}), tilt from down {down:.1f} deg, "
                 f"finger yaw {yaw:.1f} deg")
        self.out(f"gripper       {self.sim.gripper_width * 1e3:.1f} mm" +
                 (f", holding {self._held()[5:]}" if self._held() else ""))
        self.out(f"tray          {len(self.pending)} specimen(s) left: {', '.join(self.pending) or '-'}")
        self.out(f"contacts      {', '.join(robot) if robot else 'none (robot)'}")

    def _speed(self, args: list[str]) -> None:
        v = self._floats(args, 1, 1, self.commands["speed"].usage)[0]
        if self.frontend is None:
            raise CommandError("speed only applies with the viewer")
        if v <= 0:
            raise CommandError("speed must be > 0")
        self.frontend.set_speed(v)
        self.out(f"playback speed {v:g}x")

    def _view(self, args: list[str]) -> None:
        if len(args) != 1 or args[0] not in ("free", "front", "top", "wrist"):
            raise CommandError(f"usage: {self.commands['view'].usage}")
        if self.frontend is None:
            raise CommandError("view only applies with the viewer")
        self.frontend.set_camera(args[0])
        self.out(f"camera: {args[0]}")

    def _help(self, args: list[str]) -> None:
        if args and args[0] in self.commands:
            c = self.commands[args[0]]
            self.out(f"{c.usage}\n    {c.help}")
            return
        groups = [("Motion", ["home", "rest", "zero", "move", "line", "joints", "jog"]),
                  ("Gripper", ["open", "close", "grip"]),
                  ("Task", ["sort", "shuffle", "reset"]),
                  ("Info / viewer", ["status", "speed", "view", "help"])]
        for title, names in groups:
            self.out(title)
            for n in names:
                c = self.commands[n]
                self.out(f"  {c.usage:<26} {c.help}")
        self.out("Separate several commands with ';'. Ctrl+C cancels a running command; 'quit' exits.")


class ViewerSession:
    """The console with a live viewer: physics in a background thread, prompt in the main thread."""

    CAMERAS = {"front": "front_cam", "top": "top_cam", "wrist": "wrist_cam"}

    def __init__(self, sim: BurgersSim, speed: float = 1.0):
        self.sim = sim
        self.speed = speed
        self.inbox: queue.Queue[str] = queue.Queue()
        self.done = threading.Event()
        self.cancel = threading.Event()
        self.closed = threading.Event()
        self.quit = threading.Event()
        self.keep_going = True

    # frontend API used by Console
    def set_speed(self, v: float) -> None:
        self.live.speed = v

    def set_camera(self, name: str) -> None:
        import mujoco
        with self.viewer.lock():
            cam = self.viewer.cam
            if name == "free":
                cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            else:
                cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
                cam.fixedcamid = self.sim.m.camera(self.CAMERAS[name]).id

    def _hook(self, sim: BurgersSim) -> None:
        if self.cancel.is_set():
            raise Cancelled
        self.live(sim)

    def _physics(self) -> None:
        from burgers.ui.live import ViewerClosed
        try:
            while not self.quit.is_set():
                try:
                    line = self.inbox.get(timeout=0.01)
                except queue.Empty:
                    self.sim.settle(1.0 / 60, self.live)            # idle: keep the world running
                    continue
                try:
                    self.keep_going = self.console.execute(line)
                finally:
                    self.done.set()
        except ViewerClosed:
            self.closed.set()
            self.done.set()

    def submit(self, line: str) -> bool:
        """Run a line in the physics thread and wait; Ctrl+C cancels it. Returns False to quit."""
        self.done.clear()
        self.inbox.put(line)
        while True:
            try:
                while not self.done.wait(0.1):
                    pass
                break
            except KeyboardInterrupt:
                self.cancel.set()
        self.cancel.clear()
        return self.keep_going and not self.closed.is_set()

    def run(self, commands: list[str], interactive: bool = True) -> None:
        """Open the viewer, run ``commands``, then (optionally) take commands from the terminal."""
        import mujoco.viewer

        from burgers.ui.live import LiveView, set_view
        with mujoco.viewer.launch_passive(self.sim.m, self.sim.d, show_left_ui=False, show_right_ui=False) as viewer:
            self.viewer = viewer
            set_view(viewer)
            self.live = LiveView(viewer, speed=self.speed)
            self.console = Console(self.sim, hook=self._hook, frontend=self)
            worker = threading.Thread(target=self._physics, name="physics", daemon=True)
            worker.start()
            print("Burgers sim: the lab world is open in the viewer. Type 'help' for commands, 'quit' to exit.")
            go = all(self.submit(c) for c in commands)
            if go and interactive:
                go = self._repl()
            self.quit.set()
            worker.join(timeout=2)
        if self.closed.is_set():
            print("viewer closed")

    def _repl(self) -> bool:
        try:
            import readline  # noqa: F401  (line editing + history)
        except ImportError:
            pass
        while not self.closed.is_set():
            try:
                line = input(PROMPT)
            except KeyboardInterrupt:
                print("\n(type 'quit' to exit)")
                continue
            except EOFError:
                print()
                return False
            if self.closed.is_set():
                return False
            if not self.submit(line):
                return False
        return False


def run_headless(commands: list[str], interactive: bool) -> int:
    """Console without a viewer (scripting, SSH). Returns a process exit code."""
    sim = BurgersSim()
    con = Console(sim)
    for c in commands:
        if not con.execute(c):
            return 1 if con.errors else 0
    if interactive and sys.stdin.isatty():
        try:
            import readline  # noqa: F401
        except ImportError:
            pass
        while True:
            try:
                line = input(PROMPT)
            except (EOFError, KeyboardInterrupt):
                print()
                return 0
            if not con.execute(line):
                return 0
    return 1 if con.errors else 0


__all__ = ["Console", "ViewerSession", "run_headless", "CommandError", "Cancelled"]
