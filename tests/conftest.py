"""Shared pytest setup: offscreen rendering before MuJoCo is imported anywhere."""
import os

os.environ.setdefault("MUJOCO_GL", "egl")
