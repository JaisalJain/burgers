# Burgers: 6-DOF 3D-printed AI-assisted arm

| Path | What |
|---|---|
| `arm6/` | CAD v2.2 bundle: `cad/` (step), `description/` (exported URDF/MJCF + meshes), `fusion_scripts/`, `renders/` |
| `sim/burgers.xml` | **generated** sim model: export + servo model (run `tools/make_sim_model.py`; don't hand-edit) |
| `sim/scene.xml` | scene: lights, floor, includes `burgers.xml` |
| `tools/make_sim_model.py` | rebuilds `sim/burgers.xml` from the export (rerun after every CAD re-export) |
| `tools/step_test.py` | step-response check of the servo model |

## Setup (Ubuntu 24.04)
```bash
cd ~/burgers
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python tools/make_sim_model.py
python -m mujoco.viewer --mjcf=sim/scene.xml
```
In the viewer, use **Simulation → Key** (0 = home, 1 = rest) → **Load key**, then move the **Control** sliders.

## Servo model (sim/burgers.xml)
- **kp:** the joint reaches stall torque at 5° of position error.
- **Joint damping:** stall torque / no-load speed. This is the motor's torque-speed line, so a joint can't move faster than the real servo.
- **Actuator kv:** about critical damping (ζ 0.9) at each joint's worst-case inertia.
- **Gravity compensation:** routed through the actuators (`actuatorgravcomp`). It stands in for the servo's internal integral action and still counts against the torque limit.
- **Estimates still to identify on hardware:** armature (reflected rotor inertia) and frictionloss.
