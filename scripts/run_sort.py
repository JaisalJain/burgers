"""Run randomised specimen-sorting episodes with the scripted expert.

Writes ``outputs/sort_summary.json`` (per-episode and aggregate metrics), optional mp4 videos
(front | wrist side by side, 30 fps) and optional LeRobot-style demo files.

Usage:
    python scripts/run_sort.py                                # 1 episode, ~15 s, metrics in the terminal
    python scripts/run_sort.py --episodes 50 --workers 8      # evaluation
    python scripts/run_sort.py --episodes 3 --video --record  # videos + demonstration data
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # run from anywhere, even without install
from burgers import runtime  # noqa: E402

runtime.headless()

import argparse  # noqa: E402
import json  # noqa: E402
import multiprocessing as mp  # noqa: E402
import os  # noqa: E402
import time  # noqa: E402
from collections import Counter  # noqa: E402

import numpy as np  # noqa: E402

from burgers.paths import OUTPUTS  # noqa: E402


def run_one(args: tuple[int, int, bool, bool, tuple[int, int], Path, float]) -> dict:
    """Run episode ``index`` (seeded with ``seed + index``); returns the result dict."""
    index, seed, video, record, img_size, out, obs_noise = args
    os.environ.setdefault("MUJOCO_GL", "egl")
    import imageio.v2 as imageio

    from burgers.recorder import EpisodeRecorder
    from burgers.robot import BurgersSim
    from burgers.tasks.sort_specimens import TASK, SortExpert, SortParams, randomize_episode

    sim = BurgersSim()
    rng = np.random.default_rng(seed + index)
    setup = randomize_episode(sim, rng)
    rec = EpisodeRecorder(image_size=img_size, record_images=record, video_size=(640, 480) if video else None,
                          enabled=video or record)
    rec.start(sim, TASK, index)
    params = SortParams(obs_noise=obs_noise, noise_seed=seed + index)
    expert = SortExpert(sim, params, on_step=rec if (video or record) else None, inspect_dir=out / "inspect")
    t0 = time.time()
    res = expert.run_episode(setup, index=index, seed=seed + index)
    d = res.to_dict()
    d["wall_time"] = round(time.time() - t0, 2)
    if record:
        d["demo"] = str(rec.save(res.success, out / "demos", sorted_correct=res.n_correct,
                                 n_specimens=len(res.specimens)))
    if video and rec.video:
        path = out / f"sort_ep{index:04d}.mp4"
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


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--episodes", type=int, default=1)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--workers", type=int, default=1)
    ap.add_argument("--video", action="store_true", help="write mp4 for the first --video-episodes episodes")
    ap.add_argument("--video-episodes", type=int, default=3)
    ap.add_argument("--record", action="store_true", help="save LeRobot-style demos (outputs/demos)")
    ap.add_argument("--img", type=int, nargs=2, default=(320, 240), metavar=("W", "H"))
    ap.add_argument("--out", type=Path, default=OUTPUTS)
    ap.add_argument("--obs-noise-mm", type=float, default=0.0,
                    help="std of xy noise on observed specimen positions (robustness test)")
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    jobs = [(i, args.seed, args.video and i < args.video_episodes, args.record, tuple(args.img), args.out,
             args.obs_noise_mm * 1e-3) for i in range(args.episodes)]
    t0 = time.time()
    if args.workers > 1:
        with mp.get_context("spawn").Pool(args.workers) as pool:
            eps = []
            for d in pool.imap(run_one, jobs):
                eps.append(d)
                print(f"episode {d['index']:3d}: {d['n_correct']}/{len(d['specimens'])} correct, "
                      f"contacts {len(d['unintended_contacts'])}, sim {d['duration']:.1f}s", flush=True)
    else:
        eps = []
        for j in jobs:
            d = run_one(j)
            eps.append(d)
            print(f"episode {d['index']:3d}: {d['n_correct']}/{len(d['specimens'])} correct, "
                  f"contacts {len(d['unintended_contacts'])}, sim {d['duration']:.1f}s", flush=True)
    summary = summarize(eps)
    summary["wall_time_s"] = round(time.time() - t0, 1)
    summary["seed"] = args.seed
    summary["obs_noise_mm"] = args.obs_noise_mm
    out_json = args.out / "sort_summary.json"
    out_json.write_text(json.dumps({"summary": summary, "episodes": eps}, indent=1))
    tq = summary["max_torque_frac_per_joint"]
    j = int(np.argmax(tq))
    print()
    print(f"Sorted correctly      : {summary['sorted_correctly']}/{summary['specimens']} "
          f"({summary['sorted_correctly_pct']} %) in {summary['episodes']} episode(s)")
    print(f"Unintended collisions : {summary['unintended_collisions']}")
    print(f"Max torque / stall    : {tq[j]:.2f} (J{j + 1}); saturation limit 0.90")
    print(f"Mean cycle time       : {summary['mean_cycle_time_s']} s per specimen")
    print(f"Failures by stage     : {summary['failure_breakdown'] or 'none'} (retries {summary['retries']})")
    print(f"Wall time             : {summary['wall_time_s']} s")
    print(f"Summary JSON          : {out_json}")
    if any(e.get("video") for e in eps):
        print(f"Videos                : {args.out}/sort_ep*.mp4")
    if any(e.get("demo") for e in eps):
        print(f"Demonstrations        : {args.out}/demos/episode_*.npz")


if __name__ == "__main__":
    main()
