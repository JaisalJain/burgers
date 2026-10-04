"""Validate the sim self-collision model against the Fusion B-rep ground truth.

``arm6/description/selfcollision_map.json`` lists 1350 grid poses (j1 = 0, fingers closed)
with the link pairs that interfere in CAD. Each pose is set in MuJoCo, ``mj_forward`` runs,
and the pose is counted as colliding if any contact joins two robot bodies.
"""
from __future__ import annotations

import json
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path

import mujoco
import numpy as np

from burgers.paths import ROBOT_XML, SELFCOLLISION_MAP

ROBOT_BODIES: tuple[str, ...] = (
    "base_link", "link1", "link2", "link3", "link4", "link5", "link6", "finger_l", "finger_r",
)


@dataclass
class CollisionReport:
    """Confusion matrix of sim self-collision vs. the CAD ground truth."""

    tp: int = 0
    fn: int = 0
    fp: int = 0
    tn: int = 0
    missed: list[int] = field(default_factory=list)        # pose indices (false negatives)
    false_alarms: list[int] = field(default_factory=list)  # pose indices (false positives)
    fn_pairs: Counter = field(default_factory=Counter)     # GT link pairs in missed poses
    fp_pairs: Counter = field(default_factory=Counter)     # sim link pairs in false alarms

    @property
    def recall(self) -> float:
        """Fraction of CAD-colliding poses the sim also flags."""
        return self.tp / max(1, self.tp + self.fn)

    @property
    def fp_rate(self) -> float:
        """Fraction of CAD-free poses the sim wrongly flags."""
        return self.fp / max(1, self.fp + self.tn)

    def table(self) -> str:
        """Human-readable confusion matrix."""
        return (
            "                 sim collide   sim free\n"
            f"  CAD collide   {self.tp:11d} {self.fn:10d}\n"
            f"  CAD free      {self.fp:11d} {self.tn:10d}\n"
            f"  recall {100 * self.recall:.1f} %   false-positive rate {100 * self.fp_rate:.2f} %"
        )


def robot_body_ids(m: mujoco.MjModel) -> set[int]:
    """Body ids belonging to the arm (base to fingers)."""
    return {m.body(n).id for n in ROBOT_BODIES}


def robot_contact_pairs(m: mujoco.MjModel, d: mujoco.MjData, robot: set[int] | None = None) -> set[tuple[str, str]]:
    """Sorted body-name pairs of all current robot-robot contacts (after ``mj_forward``)."""
    robot = robot_body_ids(m) if robot is None else robot
    out = set()
    for c in d.contact[: d.ncon]:
        b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
        if b1 in robot and b2 in robot:
            out.add(tuple(sorted((m.body(b1).name, m.body(b2).name))))
    return out


def set_pose_deg(m: mujoco.MjModel, d: mujoco.MjData, q_deg: dict[str, float]) -> None:
    """Zero the arm, then set the named joints (degrees)."""
    for j in ("j1", "j2", "j3", "j4", "j5", "j6", "finger_l", "finger_r"):
        d.qpos[m.jnt_qposadr[m.joint(j).id]] = 0.0
    for j, v in q_deg.items():
        d.qpos[m.jnt_qposadr[m.joint(j).id]] = np.radians(v)


def validate(model_path: Path | str = ROBOT_XML, map_path: Path | str = SELFCOLLISION_MAP) -> CollisionReport:
    """Run all ground-truth poses through MuJoCo and return the confusion matrix."""
    gt = json.loads(Path(map_path).read_text())
    m = mujoco.MjModel.from_xml_path(str(model_path))
    d = mujoco.MjData(m)
    robot = robot_body_ids(m)
    rep = CollisionReport()
    for pose in gt["poses"]:
        set_pose_deg(m, d, pose["q"])
        mujoco.mj_forward(m, d)
        sim_pairs = robot_contact_pairs(m, d, robot)
        cad = len(pose["pairs"]) > 0
        if cad and sim_pairs:
            rep.tp += 1
        elif cad:
            rep.fn += 1
            rep.missed.append(pose["i"])
            rep.fn_pairs.update({"-".join(sorted(p[:2])) for p in pose["pairs"]})
        elif sim_pairs:
            rep.fp += 1
            rep.false_alarms.append(pose["i"])
            rep.fp_pairs.update({"-".join(p) for p in sim_pairs})
        else:
            rep.tn += 1
    return rep


def named_pose_contacts(model_path: Path | str = ROBOT_XML) -> dict[str, int]:
    """Number of robot-robot contacts at the zero pose and every keyframe."""
    m = mujoco.MjModel.from_xml_path(str(model_path))
    d = mujoco.MjData(m)
    out = {}
    mujoco.mj_resetData(m, d)
    mujoco.mj_forward(m, d)
    out["zero"] = len(robot_contact_pairs(m, d))
    for k in range(m.nkey):
        mujoco.mj_resetDataKeyframe(m, d, k)
        mujoco.mj_forward(m, d)
        out[m.key(k).name] = len(robot_contact_pairs(m, d))
    return out
