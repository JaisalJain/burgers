"""Batch runner for the sorting task: evaluation metrics, videos and demonstration recording.

Each episode runs in its own process (``spawn``) with its own simulator, seeded with
``seed + index``, so results are reproducible and independent of ``workers``.
Used by ``burgers eval`` (metrics, optional videos) and ``burgers record`` (demonstrations).
"""
from __future__ import annotations

import json
import multiprocessing as mp
import time
from collections import Counter
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from burgers.paths import OUTPUTS


@dataclass(frozen=True)
class RunOptions:
    """What to run and what to save."""

    episodes: int = 1
    seed: int = 0
    workers: int = 1
    video_episodes: int = 0              # write front|wrist mp4 for the first N episodes
    record: bool = False                 # save LeRobot-style demonstrations (outputs/demos)
    image_size: tuple[int, int] = (320, 240)
    obs_noise_mm: float = 0.0            # perception-noise robustness mode
    out: Path = OUTPUTS
    inspect_images: bool = True          # wrist-camera snapshot per specimen (outputs/inspect)


def run_episode_job(job: tuple[int, RunOptions]) -> dict:
    """Run one episode (in a worker process); returns the JSON-friendly result."""
    index, o = job
    import imageio.v2 as imageio

    from burgers.recorder import EpisodeRecorder
    from burgers.robot import BurgersSim
    from burgers.tasks.sort_specimens import TASK, SortExpert, SortParams, randomize_episode

    video = index < o.video_episodes
    sim = BurgersSim()
    setup = randomize_episode(sim, np.random.default_rng(o.seed + index))
    rec = EpisodeRecorder(image_size=o.image_size, record_images=o.record,
                          video_size=(640, 480) if video else None, enabled=video or o.record)
    rec.start(sim, TASK, index)
    params = SortParams(obs_noise=o.obs_noise_mm * 1e-3, noise_seed=o.seed + index)
    expert = SortExpert(sim, params, on_step=rec if rec.enabled else None,
                        inspect_dir=o.out / "inspect" if o.inspect_images else None)
    t0 = time.time()
    res = expert.run_episode(setup, index=index, seed=o.seed + index)
    d = res.to_dict()
    d["wall_time"] = round(time.time() - t0, 2)
    if o.record:
        d["demo"] = str(rec.save(res.success, o.out / "demos", sorted_correct=res.n_correct,
                                 n_specimens=len(res.specimens)))
    if video and rec.video:
        path = o.out / f"sort_ep{index:04d}.mp4"
        imageio.mimwrite(path, rec.video, fps=rec.fps, quality=7, macro_block_size=8)
        d["video"] = str(path)
    sim.close()
    return d


def summarize(eps: list[dict]) -> dict:
    """Aggregate metrics over episodes."""
    specs = [s for e in eps for s in e["specimens"]]
    n = len(specs)
    correct = sum(s["correct"] for s in specs)
    fails = Counter(s["failed_stage"] or ("wrong_bin" if not s["correct"] else "ok") for s in specs)
    fails.pop("ok", None)
    cyc = [s["cycle_time"] for s in specs if s["correct"]]
    torque = np.max([e["max_torque_frac"] for e in eps], axis=0)
    return {
        "episodes": len(eps),
        "specimens": n,
        "sorted_correctly": correct,
        "sorted_correctly_pct": round(100.0 * correct / max(1, n), 2),
        "episodes_fully_successful": sum(e["success"] for e in eps),
        "failure_breakdown": dict(fails),
        "retries": sum(s["retries"] for s in specs),
        "unintended_collisions": sum(len(e["unintended_contacts"]) for e in eps),
        "unintended_collision_list": [c for e in eps for c in e["unintended_contacts"]],
        "max_torque_frac_per_joint": torque.round(3).tolist(),
        "torque_saturation": bool(np.any(torque > 0.9)),
        "mean_cycle_time_s": round(float(np.mean(cyc)), 2) if cyc else None,
        "mean_rms_tracking_deg": np.mean([e["rms_track_deg"] for e in eps], axis=0).round(4).tolist(),
    }


def run(o: RunOptions, progress: Callable[[dict], None] | None = None) -> tuple[dict, list[dict]]:
    """Run ``o.episodes`` episodes; writes ``<out>/sort_summary.json``; returns (summary, episodes)."""
    o.out.mkdir(parents=True, exist_ok=True)
    jobs = [(i, o) for i in range(o.episodes)]
    t0 = time.time()
    eps: list[dict] = []
    if o.workers > 1:
        with mp.get_context("spawn").Pool(o.workers) as pool:
            for d in pool.imap(run_episode_job, jobs):
                eps.append(d)
                if progress:
                    progress(d)
    else:
        for j in jobs:
            eps.append(run_episode_job(j))
            if progress:
                progress(eps[-1])
    summary = summarize(eps)
    summary.update(wall_time_s=round(time.time() - t0, 1), seed=o.seed, obs_noise_mm=o.obs_noise_mm)
    (o.out / "sort_summary.json").write_text(json.dumps({"summary": summary, "episodes": eps}, indent=1))
    return summary, eps


def format_summary(summary: dict, eps: list[dict], out: Path) -> str:
    """Human-readable summary for the terminal."""
    tq = summary["max_torque_frac_per_joint"]
    j = int(np.argmax(tq))
    lines = [
        f"Sorted correctly      : {summary['sorted_correctly']}/{summary['specimens']} "
        f"({summary['sorted_correctly_pct']} %) in {summary['episodes']} episode(s)",
        f"Unintended collisions : {summary['unintended_collisions']}",
        f"Max torque / stall    : {tq[j]:.2f} (J{j + 1}); saturation limit 0.90",
        f"Mean cycle time       : {summary['mean_cycle_time_s']} s per specimen",
        f"Failures by stage     : {summary['failure_breakdown'] or 'none'} (retries {summary['retries']})",
        f"Wall time             : {summary['wall_time_s']} s",
        f"Summary JSON          : {out / 'sort_summary.json'}",
    ]
    if any(e.get("video") for e in eps):
        lines.append(f"Videos                : {out}/sort_ep*.mp4")
    if any(e.get("demo") for e in eps):
        lines.append(f"Demonstrations        : {out}/demos/episode_*.npz")
    return "\n".join(lines)


def episode_line(d: dict) -> str:
    """One progress line per finished episode."""
    return (f"episode {d['index']:3d}: {d['n_correct']}/{len(d['specimens'])} correct, "
            f"contacts {len(d['unintended_contacts'])}, sim {d['duration']:.1f} s")
