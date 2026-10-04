"""M1 gate: CoACD collision model vs. the Fusion self-collision ground truth."""
from burgers.model.collision import named_pose_contacts, validate


def test_selfcollision_confusion_matrix() -> None:
    rep = validate()
    print("\n" + rep.table())
    assert rep.tp + rep.fn == 132 and rep.tp + rep.fn + rep.fp + rep.tn == 1350
    assert rep.recall >= 0.95
    assert rep.fp_rate <= 0.05


def test_named_poses_contact_free() -> None:
    assert named_pose_contacts() == {"zero": 0, "home": 0, "rest": 0}
