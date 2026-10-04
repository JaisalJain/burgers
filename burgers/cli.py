"""``burgers`` command-line interface.

    burgers sim        persistent sim: open the lab world once, then type commands
    burgers demo       watch the expert sort specimens, episode after episode
    burgers eval       headless evaluation of the sorting task (metrics, optional videos)
    burgers record     record demonstrations for policy learning (Phase 4)
    burgers build      regenerate sim/burgers.xml and sim/lab.xml from the CAD export
    burgers validate   collision model, servo model and reachability checks
    burgers render     camera stills of the lab scene

Every subcommand sets up the rendering backend (``burgers.runtime``) before MuJoCo is
imported, so ``MUJOCO_GL`` never needs to be exported by hand.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

from burgers import __version__, runtime


# ----------------------------------------------------------------------------- sim / demo
def cmd_sim(a: argparse.Namespace) -> int:
    commands = [a.command] if a.command else []
    if a.headless or a.smoke:
        runtime.headless()
        if a.smoke:
            from burgers.robot import BurgersSim
            from burgers.ui.console import Console
            Console(BurgersSim(), out=lambda s: None)
            print("sim smoke OK: lab world built, console ready")
            return 0
        from burgers.ui.console import run_headless
        return run_headless(commands, interactive=not a.exit)
    runtime.interactive(default_sigint=False)
    from burgers.robot import BurgersSim
    from burgers.ui.console import ViewerSession
    ViewerSession(BurgersSim(), speed=a.speed).run(commands, interactive=not a.exit)
    runtime.hard_exit(0)
    return 0


def cmd_demo(a: argparse.Namespace) -> int:
    if a.smoke:
        runtime.headless()
        from burgers.robot import BurgersSim
        sim = BurgersSim()
        print(f"demo smoke OK: lab scene built, {len(sim.info.specimens)} specimens")
        return 0
    runtime.interactive()
    from burgers.ui.demo import run_demo
    run_demo(seed=a.seed, specimens=a.specimens, speed=a.speed, episodes=a.episodes)
    runtime.hard_exit(0)
    return 0


# ----------------------------------------------------------------------------- eval / record
def _run_episodes(a: argparse.Namespace, record: bool) -> int:
    runtime.headless()
    from burgers.tasks.evaluate import RunOptions, episode_line, format_summary, run
    o = RunOptions(episodes=a.episodes, seed=a.seed, workers=a.workers, video_episodes=a.video,
                   record=record, image_size=tuple(getattr(a, "img", (320, 240))),
                   obs_noise_mm=getattr(a, "obs_noise_mm", 0.0), out=a.out)
    summary, eps = run(o, progress=lambda d: print(episode_line(d), flush=True))
    print()
    print(format_summary(summary, eps, a.out))
    return 0


def cmd_eval(a: argparse.Namespace) -> int:
    return _run_episodes(a, record=False)


def cmd_record(a: argparse.Namespace) -> int:
    return _run_episodes(a, record=True)


# ----------------------------------------------------------------------------- build / validate / render
def cmd_build(a: argparse.Namespace) -> int:
    runtime.headless()
    from burgers.model.build import build_robot_model
    from burgers.paths import LAB_XML, ROBOT_XML, SIM_DIR
    from burgers.world.scene import export_lab_xml
    if a.check:
        tmp_robot, tmp_lab = SIM_DIR / "_check_burgers.xml", SIM_DIR / "_check_lab.xml"
        try:
            build_robot_model(tmp_robot, a.extra_mass_g, verbose=False)
            export_lab_xml(tmp_lab)
            pairs = ((ROBOT_XML, tmp_robot), (LAB_XML, tmp_lab))
            stale = [p.name for p, t in pairs if p.read_bytes() != t.read_bytes()]
        finally:
            tmp_robot.unlink(missing_ok=True)
            tmp_lab.unlink(missing_ok=True)
        if stale:
            print(f"stale generated files: {', '.join(stale)} - run `burgers build`")
            return 1
        print("generated files are up to date")
        return 0
    build_robot_model(ROBOT_XML, a.extra_mass_g, recompute=a.recompute)
    print("wrote", export_lab_xml(LAB_XML))
    return 0


def cmd_validate(a: argparse.Namespace) -> int:
    runtime.headless()
    import numpy as np

    from burgers.control.kinematics import IKError, Kinematics
    from burgers.model.collision import named_pose_contacts, validate
    from burgers.model.servo import step_response
    from burgers.world.scene import build_spec
    ok = True
    print("Self-collision model vs the Fusion CAD map")
    rep = validate()
    print(rep.table())
    ok &= rep.recall >= 0.95 and rep.fp_rate <= 0.05
    named = named_pose_contacts()
    print(f"  named poses, robot contacts: {named}")
    ok &= not any(named.values())
    print("\nServo step response")
    for r in step_response():
        print(" ", r)
        ok &= r.overshoot_pct <= 2.0 and r.peak_speed < r.noload_speed
    print("\nTop-down reachability of every task target")
    _, info = build_spec()
    k = Kinematics.default()
    fails = 0
    targets = info.reach_targets()
    for _, pos, yaw in targets:
        try:
            k.topdown_ik(pos, yaw)
        except IKError:
            fails += 1
    radii = [np.hypot(p[0], p[1]) * 1e3 for _, p, _ in targets]
    print(f"  {len(targets) - fails}/{len(targets)} reachable, radius {min(radii):.0f}-{max(radii):.0f} mm")
    ok &= fails == 0
    print("\nALL CHECKS PASSED" if ok else "\nSOME CHECKS FAILED")
    return 0 if ok else 1


def cmd_render(a: argparse.Namespace) -> int:
    runtime.headless()
    from burgers.world.render import render_stills, save_stills
    for p in save_stills(render_stills(a.key), a.out, docs=a.docs):
        print("saved", p)
    return 0


# ----------------------------------------------------------------------------- parser
def build_parser() -> argparse.ArgumentParser:
    from burgers.paths import OUTPUTS
    p = argparse.ArgumentParser(prog="burgers", description="Burgers 6-DOF arm: simulation, control and tasks.")
    p.add_argument("--version", action="version", version=f"burgers {__version__}")
    sub = p.add_subparsers(dest="cmd", required=True, metavar="COMMAND")

    s = sub.add_parser("sim", help="persistent sim: open the lab world once, then type commands",
                       description="Open the lab world in the viewer once and drive the arm with commands "
                                   "(type 'help' at the prompt).")
    s.add_argument("-c", "--command", help="commands to run first, separated by ';' (e.g. \"home; close\")")
    s.add_argument("--exit", action="store_true", help="exit after --command instead of prompting")
    s.add_argument("--headless", action="store_true", help="no viewer (SSH, scripting); runs as fast as possible")
    s.add_argument("--speed", type=float, default=1.0, help="viewer playback speed (1 = real time)")
    s.add_argument("--smoke", action="store_true", help=argparse.SUPPRESS)
    s.set_defaults(fn=cmd_sim)

    s = sub.add_parser("demo", help="watch the expert sort specimens, episode after episode")
    s.add_argument("--seed", type=int, default=0, help="tray randomisation seed of the first episode")
    s.add_argument("--specimens", type=int, default=0, help="at most N specimens per episode (0 = all)")
    s.add_argument("--speed", type=float, default=1.0, help="playback speed, e.g. 0.5, 1, 2")
    s.add_argument("--episodes", type=int, default=0, help="number of episodes (0 = until the window is closed)")
    s.add_argument("--smoke", action="store_true", help=argparse.SUPPRESS)
    s.set_defaults(fn=cmd_demo)

    for name, fn, helptext in (("eval", cmd_eval, "headless evaluation of the sorting task"),
                               ("record", cmd_record, "record demonstrations (state, action, images) for Phase 4")):
        s = sub.add_parser(name, help=helptext)
        s.add_argument("--episodes", type=int, default=1)
        s.add_argument("--seed", type=int, default=0, help="episode i uses seed + i")
        s.add_argument("--workers", type=int, default=1, help="parallel processes")
        s.add_argument("--video", type=int, nargs="?", const=3, default=0, metavar="N",
                       help="write front|wrist mp4s for the first N episodes (default 3 when given)")
        s.add_argument("--out", type=Path, default=OUTPUTS, help="output folder (default: outputs/)")
        if name == "eval":
            s.add_argument("--obs-noise-mm", type=float, default=0.0,
                           help="std of xy noise on perceived specimen positions (robustness study)")
        else:
            s.add_argument("--img", type=int, nargs=2, default=(320, 240), metavar=("W", "H"),
                           help="recorded image size (default 320 240)")
        s.set_defaults(fn=fn)

    s = sub.add_parser("build", help="regenerate sim/burgers.xml and sim/lab.xml from the CAD export")
    s.add_argument("--recompute", action="store_true", help="force CoACD convex decomposition (~3.5 min)")
    s.add_argument("--extra-mass-g", type=float, default=60.0, help="unmodelled mass allowance [g]")
    s.add_argument("--check", action="store_true", help="only verify that the generated files are up to date")
    s.set_defaults(fn=cmd_build)

    s = sub.add_parser("validate", help="collision model, servo model and reachability checks")
    s.set_defaults(fn=cmd_validate)

    s = sub.add_parser("render", help="camera stills of the lab scene (outputs/)")
    s.add_argument("--key", default="home", choices=["home", "rest"])
    s.add_argument("--out", type=Path, default=OUTPUTS)
    s.add_argument("--docs", action="store_true", help="also refresh the images in docs/media")
    s.set_defaults(fn=cmd_render)
    return p


def main(argv: list[str] | None = None) -> int:
    """Entry point of the ``burgers`` command."""
    args = build_parser().parse_args(argv)
    return args.fn(args)


if __name__ == "__main__":
    sys.exit(main())
