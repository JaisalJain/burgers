"""Live demo: the scripted expert sorts randomised trays in the viewer, episode after episode."""
from __future__ import annotations

import numpy as np


def run_demo(seed: int = 0, specimens: int = 0, speed: float = 1.0, episodes: int = 0) -> None:
    """Open the viewer and loop sorting episodes until the window is closed (or ``episodes`` are done)."""
    import mujoco.viewer

    from burgers.robot import BurgersSim
    from burgers.tasks.sort_specimens import EpisodeSetup, SortExpert, randomize_episode
    from burgers.ui.live import LiveView, ViewerClosed, chain, set_view
    from burgers.ui.narrate import StageNarrator

    sim = BurgersSim()
    sim.reset("home")
    with mujoco.viewer.launch_passive(sim.m, sim.d, show_left_ui=False, show_right_ui=False) as viewer:
        set_view(viewer)
        live = LiveView(viewer, speed=speed)
        ep = 0
        try:
            while viewer.is_running() and (episodes == 0 or ep < episodes):
                setup = randomize_episode(sim, np.random.default_rng(seed + ep))
                if specimens > 0:
                    setup = EpisodeSetup(setup.order[:specimens], setup.labels, setup.placement)
                print(f"\nepisode {ep} (seed {seed + ep}): {len(setup.order)} specimens")
                expert = SortExpert(sim)
                expert.on_step = chain(StageNarrator(expert, setup), live)
                res = expert.run_episode(setup, index=ep, seed=seed + ep)
                print(f"episode {ep}: {res.n_correct}/{len(res.specimens)} sorted correctly, "
                      f"{len(res.unintended_contacts)} unintended collisions, {res.duration:.0f} s sim time")
                ep += 1
            print("\ndone - close the viewer window to exit")
            while viewer.is_running():                      # keep the final scene alive
                sim.settle(1.0 / 60, live)
        except ViewerClosed:
            pass
