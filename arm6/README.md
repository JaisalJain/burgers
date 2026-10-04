# Burgers (arm6): 6-DOF arm, CAD v2.2

| Folder | Contents |
|---|---|
| `cad/` | `arm6.step` (neutral CAD) |
| `description/urdf/` | `arm6.urdf`, `arm6_mujoco.xml` (actuators, keyframes `home` and `rest`, contact excludes), `arm6_inertials.json` |
| `description/meshes/` | per link: `*_shell` (white), `*_joint` (graphite), `*_accent` (blue) visual meshes, and `*_col` collision meshes (STL, mm) |
| `description/selfcollision_map.json` | colliding poses from Fusion, used as ground truth for the sim collision model |
| `fusion_scripts/` | the generating scripts (`01_skeleton.py` and `02_servos.py` are not included) |
| `renders/` | Fusion renders, plus one MuJoCo render |

Zero pose = arm straight up ("candle"). Named poses: home = [0,15,80,0,85,0]°, rest = [0,-30,130,0,60,0]°.

## View it on Ubuntu 24.04
```bash
sudo apt install -y python3-venv
python3 -m venv ~/venvs/arm6 && source ~/venvs/arm6/bin/activate
pip install mujoco
python -m mujoco.viewer --mjcf=description/urdf/arm6_mujoco.xml
```
In the viewer, open **Simulation → Key**, pick 0 (home) or 1 (rest), and press **Load key**. Use the **Control** sliders to move joints.
