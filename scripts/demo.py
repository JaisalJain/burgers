"""Watch the robot sort specimens live: the scripted expert runs in the MuJoCo viewer in real time.

Each episode randomises the tray; the robot picks every specimen, places it on the inspection
fixture, "inspects" it with the wrist camera, and drops it into the PASS or FAIL bin. Episodes
loop until you close the window (or until --episodes are done).

Usage:  python scripts/demo.py [--seed 0] [--specimens N] [--speed 1] [--episodes N] [--smoke]
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from burgers import runtime  # noqa: E402


class StagePrinter:
    """Step hook that prints the expert's stage transitions as they happen."""

    ARROWS = {"TO_FIXTURE": "fixture", "INSPECT": "inspect", "fixture:PREGRASP": "regrasp"}

    def __init__(self, expert, setup):
        self.expert, self.setup = expert, setup
        self.n = 0
        self.t_start: dict[str, float] = {}

    def __call__(self, sim) -> None:
        log = self.expert.log
        while self.n < len(log):
            t, sid, stage = log[self.n]
            self.n += 1
            self.emit(t, sid, stage)

    def emit(self, t: float, sid: str, stage: str) -> None:
        info = self.expert.sim.info
        label = "PASS" if self.setup.labels.get(sid) else "FAIL"
        if stage == "tray:PREGRASP" and sid not in self.t_start:
            self.t_start[sid] = t
            kind = info.specimen(sid).kind
            print(f"  pick {kind} {sid} ({label}) from {self.setup.placement[sid]}", end="", flush=True)
        elif stage.endswith(":RETRY"):
            print(" → retry", end="", flush=True)
        elif stage in self.ARROWS:
            print(f" → {self.ARROWS[stage]}", end="", flush=True)
        elif stage == "TO_BIN":
            print(f" → {label} bin", end="", flush=True)
        elif stage.startswith("PLAN_ERROR"):
            print(f" ✗ ({stage.split(':')[0].replace('PLAN_ERROR ', '')})", end="", flush=True)
        elif stage == "NEXT":
            print(f"  [{t - self.t_start.get(sid, t):.1f} s]", flush=True)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seed", type=int, default=0, help="randomisation seed of the first episode")
    ap.add_argument("--specimens", type=int, default=0, help="sort at most N specimens per episode (0 = all)")
    ap.add_argument("--speed", type=float, default=1.0, help="playback speed, e.g. 0.5, 1, 2")
    ap.add_argument("--episodes", type=int, default=0, help="number of episodes (0 = loop until closed)")
    ap.add_argument("--smoke", action="store_true", help="build the scene and exit without opening a window")
    args = ap.parse_args()
    runtime.interactive(require_display=not args.smoke)

    import mujoco.viewer
    import numpy as np

    from burgers.live import LiveView, ViewerClosed, chain, set_view
    from burgers.robot import BurgersSim
    from burgers.tasks.sort_specimens import EpisodeSetup, SortExpert, randomize_episode

    sim = BurgersSim()
    sim.reset("home")
    if args.smoke:
        print(f"demo smoke OK: lab scene built, {len(sim.info.specimens)} specimens, expert ready")
        return

    with mujoco.viewer.launch_passive(sim.m, sim.d) as viewer:
        set_view(viewer)
        live = LiveView(viewer, speed=args.speed)
        ep = 0
        try:
            while viewer.is_running() and (args.episodes == 0 or ep < args.episodes):
                setup = randomize_episode(sim, np.random.default_rng(args.seed + ep))
                if args.specimens > 0:
                    setup = EpisodeSetup(setup.order[: args.specimens], setup.labels, setup.placement)
                print(f"\nepisode {ep} (seed {args.seed + ep}): {len(setup.order)} specimens")
                expert = SortExpert(sim)
                expert.on_step = chain(StagePrinter(expert, setup), live)
                res = expert.run_episode(setup, index=ep, seed=args.seed + ep)
                print(f"episode {ep}: {res.n_correct}/{len(res.specimens)} sorted correctly, "
                      f"{len(res.unintended_contacts)} unintended collisions, {res.duration:.0f} s sim time")
                ep += 1
            print("\ndone - close the viewer window to exit")
            while viewer.is_running():                      # keep the final scene alive
                sim.settle(1.0 / 60, live)
        except ViewerClosed:
            pass
        except KeyboardInterrupt:
            print()
    time.sleep(0.1)


if __name__ == "__main__":
    main()
