"""Turn the sorting expert's stage log into a one-line-per-specimen narration."""
from __future__ import annotations

from collections.abc import Callable
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from burgers.robot import BurgersSim
    from burgers.tasks.sort_specimens import EpisodeSetup, SortExpert


class StageNarrator:
    """Physics-step hook that prints stage transitions as they happen, e.g.

    ``pick mount M1 (PASS) from tray_m4 → fixture → inspect → regrasp → PASS bin  [13.4 s]``
    """

    ARROWS = {"TO_FIXTURE": "fixture", "INSPECT": "inspect", "fixture:PREGRASP": "regrasp"}

    def __init__(self, expert: SortExpert, setup: EpisodeSetup, write: Callable[[str], None] | None = None):
        self.expert, self.setup = expert, setup
        self.write = write or (lambda s: print(s, end="", flush=True))
        self.n = 0
        self.t_start: dict[str, float] = {}
        self.mid_line = False                   # a narration line is open (no newline yet)

    def __call__(self, sim: BurgersSim) -> None:
        log = self.expert.log
        while self.n < len(log):
            t, sid, stage = log[self.n]
            self.n += 1
            self.emit(t, sid, stage)

    def emit(self, t: float, sid: str, stage: str) -> None:
        """Print the fragment for one log entry."""
        label = "PASS" if self.setup.labels.get(sid) else "FAIL"
        if stage == "tray:PREGRASP" and sid not in self.t_start:
            self.t_start[sid] = t
            kind = self.expert.sim.info.specimen(sid).kind
            self.write(f"  pick {kind} {sid} ({label}) from {self.setup.placement[sid]}")
            self.mid_line = True
        elif stage.endswith(":RETRY"):
            self.write(" → retry")
        elif stage in self.ARROWS:
            self.write(f" → {self.ARROWS[stage]}")
        elif stage == "TO_BIN":
            self.write(f" → {label} bin")
        elif stage.startswith("PLAN_ERROR"):
            self.write(f" ✗ ({stage.split(':')[0].replace('PLAN_ERROR ', '')})")
        elif stage == "NEXT":
            self.write(f"  [{t - self.t_start.get(sid, t):.1f} s]\n")
            self.mid_line = False
