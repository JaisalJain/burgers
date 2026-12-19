# System architecture

Burgers is organised as a pipeline from CAD to a simulated lab, with a layered Python package on top. This page covers:
- how the pieces fit together
- what runs at every physics step
- where to extend the system

For the numbers behind the design, see [`design/design_params.yaml`](design/design_params.yaml) and the [Phase 3 report](reports/phase3_report.md).

## 1. Overview

```mermaid
flowchart LR
    subgraph CAD["CAD (Fusion 360)"]
        F[Fusion 360 design] --> X["Export<br/>arm6/description<br/>MJCF + meshes + self-collision map"]
    end
    subgraph MODEL["burgers.model"]
        B["build.py<br/>servo model · CoACD hulls ·<br/>finger pads · mass allowance"]
        V["collision.py · servo.py<br/>validation"]
    end
    subgraph WORLD["burgers.world"]
        S["scene.py (MjSpec)<br/>bench · tray · fixture · bins ·<br/>specimens · cameras · decor"]
    end
    X --> B --> R[(sim/burgers.xml)]
    R --> V
    R --> S --> L[(sim/lab.xml)]
    S --> SIM["burgers.robot.BurgersSim<br/>MjModel + MjData"]
    C["burgers.control<br/>kinematics · trajectory"] --> SIM
    T["burgers.tasks<br/>sorting expert · evaluation"] --> SIM
    T --> C
    UI["burgers.ui<br/>sim console · demo · live viewer"] --> T
    CLI(["burgers CLI"]) --> UI
    CLI --> T
    CLI --> B
    T --> O[(outputs/<br/>metrics · videos · demos)]
```

- **CAD is the source of truth for the arm.** The Fusion export in `arm6/` is never edited.
- **Everything simulation-specific is generated from it, deterministically:**
  - `burgers build` writes `sim/burgers.xml`, the arm with its servo and collision models.
  - It then writes `sim/lab.xml`, a static export of the lab scene, for inspection.
- **At run time the lab world is built in memory** from `SceneConfig` (`burgers.world.scene.build_model`). That is the hook for Phase 4 domain randomisation.

## 2. Package layers

| Layer | Modules | Responsibility | May import |
|---|---|---|---|
| Foundation | `paths`, `params`, `runtime` | Repo paths; design parameters from the yaml; rendering backend, ROS check, offscreen renderer | stdlib, NumPy, PyYAML |
| Control | `control.kinematics`, `control.trajectory` | Closed-form FK/IK (all branches, DLS fallback), synchronised trapezoid profiles, Cartesian lines. **Pure NumPy/SciPy, no MuJoCo.** | Foundation |
| Model | `model.build`, `model.collision`, `model.servo` | Build `sim/burgers.xml` from the export; validate self-collision and servo response | Foundation, MuJoCo |
| World | `world.scene`, `world.textures`, `world.render` | Lab scene from `SceneConfig` (MjSpec); procedural label textures; camera stills | Foundation, MuJoCo |
| Robot | `robot` | `BurgersSim`: reset, step, servo feedforward, gripper, contacts, collision-aware path check, rendering | Control, Model, World |
| Tasks | `tasks.sort_specimens`, `tasks.evaluate`, `recorder` | Sorting state machine; batch evaluation; demonstration recording | Robot, Control |
| UI | `ui.console`, `ui.demo`, `ui.live`, `ui.narrate` | Persistent sim session; live demo; real-time viewer pacing; stage narration | Tasks, Robot |
| Entry | `cli` (`burgers` command), `__main__` | Argument parsing; selects the rendering backend **before** importing MuJoCo | everything, lazily |

Rules:
1. **Imports point down the table only.**
2. **`import burgers` never imports MuJoCo.** `burgers.runtime` must be able to set `MUJOCO_GL` first: EGL for headless work, GLFW for the viewer.
3. **Generated files** (`sim/*.xml`) are only written by `burgers build`.

## 3. Simulation and control loop

The physics runs at 500 Hz (`timestep = 2 ms`, implicitfast integrator, elliptic friction cone).

**Servo model.** Each joint is a position servo modelled on the Feetech STS3215 / STS3250:
- **kp:** stall torque at 5° of error.
- **Joint damping:** the motor's back-EMF line (stall torque / no-load speed). This caps the speed like the real servo does.
- **kv:** set for ζ 0.9 at worst-case inertia.
- **Gravity compensation:** routed through the actuators (`actuatorgravcomp`), so it counts against the stall-torque limit.
- **Gripper:** one actuator with a 20 N force limit, driving a rigid rack (finger equality).

Every motion runs through `BurgersSim.execute()`:

```mermaid
sequenceDiagram
    participant Task as Task / console
    participant K as control.kinematics
    participant P as control.trajectory
    participant R as BurgersSim
    participant M as MuJoCo
    Task->>K: topdown_ik(target, yaw, q_ref)
    K-->>Task: q_goal (nearest in-limit branch)
    Task->>P: plan_joint(q, q_goal) / plan_cartesian_line(...)
    P-->>Task: Trajectory (t, q, qd, qdd @ 500 Hz)
    Task->>R: check_path(traj, allowed, attached)
    R->>M: kinematic sweep @ 50 Hz on a scratch MjData
    R-->>Task: unexpected contacts (empty = clear)
    loop every 2 ms
        Task->>R: execute(traj)
        R->>R: ctrl = q_ref + ((damping+kv)·qd + M·qdd + friction)/kp
        R->>M: mj_step
        R-->>Task: on_step hook (viewer sync · narration · recorder)
    end
    R-->>Task: ExecReport (RMS tracking, max torque/stall, contacts)
```

- **Feedforward.** It is needed because a pure P servo lags about 9° at 2 rad/s. The torque it asks for still passes through the stall-torque clamp. With it, tracking is ≤ 0.05° RMS at the full trajectory limits.
- **Collision checks.**
  - **Planning:** `check_path` sweeps the plan, with fingers at the commanded width and a held specimen attached rigidly to the TCP, and rejects any robot–robot or robot–scene contact that isn't explicitly allowed.
  - **Execution:** the same classification is logged as unintended collisions.
- **Step hooks** (`on_step`) are the single extension point inside the loop. The live viewer, the narrator and the recorder all plug in there. `burgers.ui.live.chain` combines several.

## 4. The sorting task

`burgers.tasks.sort_specimens.SortExpert` is an explicit state machine (`Stage` enum) run once per specimen. Specimen poses and pass/fail labels currently come from simulator ground truth; Phase 4 replaces them with wrist-camera perception.

```mermaid
stateDiagram-v2
    direction LR
    state "Pick (tray, then again at the fixture)" as Pick {
        PREGRASP --> DESCEND
        DESCEND --> CLOSE
        CLOSE --> VERIFY_GRASP
        VERIFY_GRASP --> LIFT
        LIFT --> VERIFY_LIFT
        VERIFY_GRASP --> RETRY: gap / contact check fails
        VERIFY_LIFT --> RETRY: object not following the TCP
        DESCEND --> RETRY: collision sweep rejects the descent
        RETRY --> PREGRASP: first failure
        RETRY --> SKIP: second failure
    }
    state "Inspect" as Inspect {
        TO_FIXTURE --> PLACE
        PLACE --> RELEASE
        RELEASE --> RETREAT
        RETREAT --> INSPECT
    }
    state "Sort" as Sort {
        TO_BIN --> LOWER
        LOWER --> DROP
    }
    [*] --> Pick
    Pick --> Inspect: held (tray)
    Inspect --> Pick: regrasp at the fixture
    Pick --> Sort: held (fixture)
    Sort --> [*]
```

- **Grasp verification:** the finger gap must be within −4/+2 mm of the object width, and both pads must touch.
- **Lift verification:** the object must follow the TCP within 5 mm.
- **Retry:** a failed check, or a descent rejected by the collision sweep, re-opens, re-observes and retries once. A second failure skips the specimen and logs the stage.
- **Gentle drop:**
  - The arm arrives above a free quadrant of the PASS/FAIL bin, with the wrist camera facing the bin centre so the off-axis camera housing clears the walls.
  - It lowers on a straight line to the lowest collision-free height: the specimen ends about 4 mm above the floor or the stack below.
  - It opens by only 3 mm per side and retreats.
- **Per-episode randomisation** (`randomize_episode`, seeded):
  - which pockets are filled
  - the picking order
  - pose jitter: mounts ±5 mm, coupons ±2.5 mm; ±30° yaw
  - pass/fail labels
- **Batch runs:** `burgers.tasks.evaluate` runs one process per episode (`spawn`), seeded `seed + index`. The results are independent of the worker count.

## 5. The persistent sim session (`burgers sim`)

One lab world and one viewer window serve many commands. Physics never stops between commands, so the arm holds its pose under gravity, as on the real robot.

```mermaid
sequenceDiagram
    participant U as Terminal (main thread)
    participant Q as Command queue
    participant P as Physics thread
    participant V as Viewer (render thread)
    U->>Q: "move 0.2 0.1 0.12"
    loop idle
        P->>P: settle 1/60 s (hold pose)
        P->>V: sync (≈60 fps, paced to wall clock)
    end
    Q->>P: next command
    P->>P: Console.execute → IK → plan → check → execute
    P->>V: sync every frame
    P-->>U: result line ("TCP … error 0.05 mm")
    Note over U,P: Ctrl+C in the terminal sets a cancel flag;<br/>the step hook raises Cancelled and the arm holds its pose
```

- **`Console`** (`burgers.ui.console`) is front-end agnostic: it maps text commands to robot actions, prints results and counts errors.
- **`ViewerSession`** adds the viewer, the physics thread and Ctrl+C cancellation.
- **`--headless`** runs the same console without a window, for SSH, scripts and tests (`tests/test_console.py`).

## 6. Data products

| Output | Produced by | Contents |
|---|---|---|
| `outputs/sort_summary.json` | `burgers eval`, `burgers record` | per-episode and aggregate metrics: sorted correctly, failure stage, retries, unintended contacts, max torque/stall, cycle time, RMS tracking |
| `outputs/sort_ep*.mp4` | `--video N` | front and wrist camera side by side, 30 fps |
| `outputs/demos/episode_*.npz` | `burgers record` | 30 Hz state, action, front and wrist images, task string, success. Schema in [dataset.md](dataset.md). |
| `outputs/inspect/*.png` | every sorting run | wrist-camera snapshot of each specimen on the inspection fixture |
| `docs/media/*` | `burgers render --docs` | camera grid and scene overview for the docs |

## 7. Frames and conventions
- **Frames:** Z up; the bench top is z = 0, and the arm base sits at the origin facing +X.
- **Zero pose:** arm straight up ("candle").
- **Joint axes:** pitch joints j2, j3, j5 rotate about +Y (positive bends toward +X); roll joints j1, j4, j6 rotate about +Z.
- **TCP** = the middle of the finger pads, 100 mm past the wrist centre. The fingertips extend 20.9 mm further.
- **Top-down tool frame:** `topdown_rot(yaw)` has the tool z pointing down. The finger axis (tool y) is at `yaw` from world +Y. The wrist camera sits on tool +x, 35 mm off-axis.
- **Units:** SI inside the code (m, rad, kg). Millimetres and degrees appear only in user-facing text and the design yaml.

## 8. Extension points (Phase 4)
| Need | Where |
|---|---|
| Domain randomisation | `SceneConfig` fields: colours, lighting, layout, specimens, cameras. Pass the config to `BurgersSim(cfg)`. |
| Perception instead of ground truth | `SortExpert._observe()`: replace it with a wrist-camera estimate. `SortParams.obs_noise` already models the error. |
| New task | a module in `burgers/tasks/` using `BurgersSim.execute` / `check_path`, plus a CLI subcommand |
| Learned policy | an `on_step` hook or a control loop that sets `BurgersSim.set_q_target` / `gripper_set` from the policy at 30 Hz; recordings come from `burgers record` |
| Hardware | the same `control` layer. The servo parameters to identify are listed in the Phase 3 report's sim-to-real section. |
