# Documentation

| Document | For | Contents |
|---|---|---|
| [architecture.md](architecture.md) | everyone | System overview, package layers, control loop, sorting state machine, sim-session threading, data products, extension points |
| [development.md](development.md) | contributors | Setup, layout, everyday commands, model pipeline, tests, CI, conventions, known gotchas |
| [dataset.md](dataset.md) | Phase 4 | Recording demonstrations, the npz format, LeRobot conversion |
| [reports/phase3_report.md](reports/phase3_report.md) | reviewers | What Phase 3 built, gate results, design decisions, sim-to-real risks, Phase 4 plan |
| [design/design_params.yaml](design/design_params.yaml) | everyone | **Source of truth** for kinematics, limits, actuators, gripper, named poses and cameras (read by `burgers.params`) |
| [design/phase1_physics_design.md](design/phase1_physics_design.md) | design | Phase 1 physics study: architecture, link lengths, torque budget, accuracy budget |
| [design/arm_model.py](design/arm_model.py) | design | Phase 1 reference FK/IK model (NumPy) |
| [dev/progress.md](dev/progress.md) | maintainers | Chronological development log with gate numbers per milestone |
| [dev/readme_audit.md](dev/readme_audit.md) | maintainers | Audit of the original README commands (historical, pre-0.4 layout) |
