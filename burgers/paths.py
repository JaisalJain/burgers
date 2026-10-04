"""Repository paths, resolved relative to this package (no absolute paths)."""
from __future__ import annotations

from pathlib import Path

ROOT: Path = Path(__file__).resolve().parents[1]
SIM_DIR: Path = ROOT / "sim"
ASSETS_DIR: Path = SIM_DIR / "assets"
EXPORT_MJCF: Path = ROOT / "arm6" / "description" / "urdf" / "arm6_mujoco.xml"
MESH_DIR: Path = ROOT / "arm6" / "description" / "meshes"
SELFCOLLISION_MAP: Path = ROOT / "arm6" / "description" / "selfcollision_map.json"
DESIGN_PARAMS: Path = ROOT / "docs" / "design" / "design_params.yaml"
ROBOT_XML: Path = SIM_DIR / "burgers.xml"
SCENE_XML: Path = SIM_DIR / "scene.xml"
LAB_XML: Path = SIM_DIR / "lab.xml"
OUTPUTS: Path = ROOT / "outputs"
MEDIA: Path = ROOT / "docs" / "media"
