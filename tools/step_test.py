"""Step-response test: command each joint 0 -> target from the home pose, report overshoot and settling."""
import sys, numpy as np, mujoco
path = sys.argv[1]
m = mujoco.MjModel.from_xml_path(path); d = mujoco.MjData(m)
home = m.key("home").id
tests = {"j2": 0.6, "j3": -0.8, "j5": -0.8, "j1": 1.0}
for jn, delta in tests.items():
    mujoco.mj_resetDataKeyframe(m, d, home); mujoco.mj_forward(m, d)
    qa = m.jnt_qposadr[m.joint(jn).id]; ai = m.actuator("a_" + jn).id
    q0 = d.qpos[qa]; tgt = q0 + delta; d.ctrl[ai] = tgt
    traj = []; vmax = 0
    for k in range(int(3.0 / m.opt.timestep)):
        mujoco.mj_step(m, d); traj.append(d.qpos[qa]); vmax = max(vmax, abs(d.qvel[m.jnt_dofadr[m.joint(jn).id]]))
    traj = np.array(traj); err = (traj - tgt) / delta
    over = max(0.0, -err.min()) * 100 if delta > 0 else max(0.0, -err.min()) * 100
    over = (np.max((traj - tgt) * np.sign(delta)) / abs(delta)) * 100
    band = np.abs(traj - tgt) > 0.02 * abs(delta)
    settle = (np.where(band)[0].max() + 1) * m.opt.timestep if band.any() else 0
    # count oscillations (zero crossings of error)
    zc = np.sum(np.diff(np.sign(traj - tgt)) != 0)
    print(f"{jn}: step {np.degrees(delta):+.0f} deg | overshoot {max(over,0):5.1f}% | settle(2%) {settle:4.2f}s | "
          f"crossings {zc:3d} | peak speed {vmax:4.1f} rad/s | final err {np.degrees(traj[-1]-tgt):+.2f} deg")
