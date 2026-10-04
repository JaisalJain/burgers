"""Shared pytest setup: offscreen rendering and access to tools/ scripts."""
import importlib.util
import os

os.environ.setdefault("MUJOCO_GL", "egl")

import pytest  # noqa: E402

from burgers.paths import ROOT  # noqa: E402


@pytest.fixture(scope="session")
def make_sim_model():
    """The tools/make_sim_model.py module."""
    spec = importlib.util.spec_from_file_location("make_sim_model", ROOT / "tools" / "make_sim_model.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod
