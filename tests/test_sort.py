"""M3: the sorting state machine on a fixed seed, the retry -> skip path, and the recorder schema."""
import numpy as np
import pytest

from burgers.recorder import EpisodeRecorder, load_episode
from burgers.robot import BurgersSim
from burgers.tasks.sort_specimens import TASK, EpisodeSetup, SortExpert, Stage, randomize_episode


@pytest.fixture(scope="module")
def sim() -> BurgersSim:
    s = BurgersSim()
    yield s
    s.close()


def _small_setup(sim: BurgersSim, seed: int, n: int) -> EpisodeSetup:
    setup = randomize_episode(sim, np.random.default_rng(seed))
    kinds = {sim.info.specimen(s).kind for s in setup.order[:n]}
    order = setup.order[:n]
    if len(kinds) < 2:                                          # make sure both kinds are covered
        other = next(s for s in setup.order if sim.info.specimen(s).kind not in kinds)
        order = order[:-1] + [other]
    labels = dict(setup.labels)
    labels[order[0]], labels[order[1]] = True, False           # both bins exercised
    return EpisodeSetup(order, labels, setup.placement)


def test_randomization_is_seeded_and_valid(sim: BurgersSim) -> None:
    a = randomize_episode(sim, np.random.default_rng(5))
    pos_a = {s: sim.d.body(f"spec_{s}").xpos.copy() for s in a.order}
    b = randomize_episode(sim, np.random.default_rng(5))
    assert a == b
    assert all(np.allclose(pos_a[s], sim.d.body(f"spec_{s}").xpos, atol=1e-6) for s in a.order)
    assert len(a.order) >= 6 and len(set(a.placement.values())) == len(a.placement)
    for sid, pocket in a.placement.items():
        assert sim.info.pocket(pocket).kind == sim.info.specimen(sid).kind


def test_fixed_seed_episode_sorts_everything(sim: BurgersSim) -> None:
    setup = _small_setup(sim, seed=42, n=3)
    rec = EpisodeRecorder(record_images=False)
    rec.start(sim, TASK, 0)
    expert = SortExpert(sim, on_step=rec)
    res = expert.run_episode(setup, index=0, seed=42)
    for s in res.specimens:
        print(s)
    assert res.n_correct == 3, [s.failed_stage for s in res.specimens]
    assert not res.unintended_contacts
    assert max(res.max_torque_frac) <= 0.9
    assert all(s.retries == 0 for s in res.specimens)
    # every stage of the state machine was visited, in order, for the first specimen
    first = [st for _, sid, st in expert.log if sid == setup.order[0]]
    expected = ["tray:PREGRASP", "tray:DESCEND", "tray:CLOSE", "tray:VERIFY_GRASP", "tray:LIFT", "tray:VERIFY_LIFT",
                "TO_FIXTURE", "PLACE", "RELEASE", "RETREAT", "INSPECT", "fixture:PREGRASP", "fixture:DESCEND",
                "fixture:CLOSE", "fixture:VERIFY_GRASP", "fixture:LIFT", "fixture:VERIFY_LIFT", "TO_BIN", "LOWER",
                "DROP", "NEXT"]
    assert first == expected
    assert len(rec) > 0.9 * res.duration * 30                 # 30 Hz samples over the episode
    # gentle drop: every specimen was released low inside its bin, not from above the rim
    lowered = [sid for _, sid, st in expert.log if st == "LOWER"]
    assert sorted(lowered) == sorted(setup.order)
    assert not [st for _, _, st in expert.log if st.startswith("LOWER_SKIPPED")]


def test_failed_grasp_retries_once_then_skips(sim: BurgersSim) -> None:
    setup = _small_setup(sim, seed=7, n=2)
    victim = setup.order[0]
    expert = SortExpert(sim, fail_injector=lambda stage, sid, attempt: stage is Stage.VERIFY_GRASP and sid == victim)
    res = expert.run_episode(EpisodeSetup(setup.order, setup.labels, setup.placement))
    r0, r1 = res.specimens
    assert r0.retries == 1 and r0.failed_stage == "tray:grasp" and not r0.correct
    assert r1.correct and r1.retries == 0                          # the next specimen is unaffected
    assert not res.unintended_contacts
    states = [st for _, sid, st in expert.log if sid == victim]
    assert states.count("tray:RETRY") == 2 and states.count("tray:PREGRASP") == 2


def test_recorder_schema(sim: BurgersSim, tmp_path) -> None:
    sim.reset("home")
    rec = EpisodeRecorder(image_size=(160, 120))
    rec.start(sim, TASK, 3)
    sim.gripper_set(0.03)
    sim.settle(0.5, rec)
    path = rec.save(True, tmp_path, sorted_correct=1, n_specimens=1)
    d = load_episode(path)
    T = len(d["timestamp"])
    assert path.name == "episode_0003.npz" and 15 <= T <= 17
    assert d["observation.state"].shape == (T, 7) and d["action"].shape == (T, 7)
    assert d["observation.images.front"].shape == (T, 120, 160, 3)
    assert d["observation.images.wrist"].dtype == np.uint8
    assert np.allclose(d["timestamp"], np.arange(T) / 30.0)
    assert np.abs(d["sim_time"] - d["timestamp"]).max() <= 2e-3 + 1e-6      # within one physics step
    assert str(d["task"]) == TASK and bool(d["success"]) and int(d["fps"]) == 30
