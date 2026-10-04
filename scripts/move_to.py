"""Move the arm to a named pose or an XYZ target (gripper pointing down), live in the viewer.

A small example of driving the arm from code: inverse kinematics -> collision check ->
time-optimal joint trajectory -> servo execution, then it reports where the TCP ended up.

Usage:
    python scripts/move_to.py --pose home              # named pose: home | rest | zero
    python scripts/move_to.py --xyz 0.2 0 0.1          # TCP target in metres (bench top is z = 0)
    python scripts/move_to.py --xyz 0.2 0.1 0.12 --yaw 30 --headless   # no window, just print
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from burgers import runtime  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    tgt = ap.add_mutually_exclusive_group(required=True)
    tgt.add_argument("--pose", choices=["home", "rest", "zero"])
    tgt.add_argument("--xyz", type=float, nargs=3, metavar=("X", "Y", "Z"), help="TCP target [m], tool down")
    ap.add_argument("--yaw", type=float, default=0.0, help="finger-axis yaw for --xyz [deg]")
    ap.add_argument("--start", default=None, choices=["home", "rest"],
                    help="start keyframe (default: rest for --pose home, else home)")
    ap.add_argument("--speed", type=float, default=1.0, help="viewer playback speed")
    ap.add_argument("--headless", action="store_true", help="run without a window and print the result")
    ap.add_argument("--smoke", action="store_true", help="plan only, no motion, no window")
    args = ap.parse_args()
    if args.headless or args.smoke:
        runtime.headless()
    else:
        runtime.interactive()

    import numpy as np

    from burgers.kinematics import IKError
    from burgers.robot import BurgersSim
    from burgers.trajectory import plan_joint

    sim = BurgersSim()
    start = args.start or ("rest" if args.pose == "home" else "home")
    sim.reset(start)
    k = sim.kin
    if args.pose:
        q_goal = k.p.poses[args.pose]
        p_goal, _ = k.fk(q_goal)
        what = f"pose '{args.pose}'"
    else:
        p_goal = np.array(args.xyz)
        try:
            q_goal, _ = k.topdown_ik(p_goal, np.radians(args.yaw), q_ref=sim.q)
        except IKError as e:
            sys.exit(f"error: {e}. Top-down targets need radius 0.12-0.31 m from the base and a sensible height.")
        what = f"TCP ({p_goal[0]:.3f}, {p_goal[1]:.3f}, {p_goal[2]:.3f}) m"
    traj = plan_joint(sim.q, q_goal)
    hits = sim.check_path(traj)
    if hits:
        sys.exit(f"error: path to {what} collides: {[c.pair for c in hits]}")
    print(f"{start} -> {what}: joints {np.round(np.degrees(q_goal), 1)} deg, move {traj.duration:.2f} s")
    if args.smoke:
        print("move_to smoke OK: target reachable and path collision-free")
        return

    def report(rep) -> None:
        p, _ = sim.tcp_pose()
        err = np.linalg.norm(p - p_goal) * 1000
        print(f"TCP now ({p[0]*1000:.1f}, {p[1]*1000:.1f}, {p[2]*1000:.1f}) mm, error {err:.2f} mm; "
              f"tracking RMS max {rep.rms_err_deg.max():.3f} deg, peak torque {rep.max_torque_frac.max():.0%} of stall")

    if args.headless:
        report(sim.execute(traj, settle=0.3))
        return

    import mujoco.viewer

    from burgers.live import LiveView, ViewerClosed, set_view
    with mujoco.viewer.launch_passive(sim.m, sim.d) as viewer:
        set_view(viewer)
        live = LiveView(viewer, speed=args.speed)
        try:
            sim.settle(0.5, live)
            report(sim.execute(traj, settle=0.3, on_step=live))
            print("holding - close the viewer window to exit")
            while viewer.is_running():
                sim.settle(1.0 / 60, live)
        except (ViewerClosed, KeyboardInterrupt):
            pass


if __name__ == "__main__":
    main()
