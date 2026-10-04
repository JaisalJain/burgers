# Demonstration dataset schema (Phase 3 recorder → Phase 4 LeRobot)

`scripts/run_sort.py --record` writes one file per episode: `outputs/demos/episode_XXXX.npz` (`np.savez_compressed`). The recorder is `burgers/recorder.py` (`EpisodeRecorder`). It samples the sim at **30 Hz**, triggering on the first 2 ms physics step at or after each 1/30 s tick.

| Key | Shape / dtype | Meaning |
|---|---|---|
| `observation.state` | (T, 7) float32 | measured q1..q6 [rad], gripper pad opening [m] |
| `action` | (T, 7) float32 | commanded q1..q6 [rad], plus the commanded gripper opening [m]. These are the position targets sent to the servos, before the feedforward offset. |
| `observation.images.front` | (T, H, W, 3) uint8 | `front_cam` RGB. Default 320×240 (`--img W H`); 640×480 is possible. |
| `observation.images.wrist` | (T, H, W, 3) uint8 | `wrist_cam` RGB (link6, looking along the approach axis; fingertips at the image edge) |
| `timestamp` | (T,) float32 | nominal time = `frame_index / fps` (the value LeRobot uses to check sync) |
| `sim_time` | (T,) float32 | actual sim time of each sample, within one 2 ms physics step of `timestamp` |
| `frame_index` | (T,) int32 | 0 … T−1 |
| `episode_index` | () int32 | episode number |
| `task` | () str | "Pick each specimen from the tray, inspect it on the fixture, and sort it into the PASS or FAIL bin." |
| `success` | () bool | every specimen sorted correctly and no unintended collisions |
| `fps` | () int32 | 30 |
| `sorted_correct`, `n_specimens` | () int32 | episode metrics |

**Size:** a full episode (7–8 specimens, about 100 s, about 3000 frames) at 320×240 is about 200–240 MB compressed. Use `--img 160 120` for smaller files, or record only a subset of episodes.

`outputs/sort_summary.json` holds the per-episode metrics: correct/failed stage per specimen, retries, cycle time, unintended contacts, max torque/stall and RMS tracking.

## Converting to LeRobot (Phase 4; not implemented yet)
1. Create the dataset with `LeRobotDataset.create(repo_id, fps=30, features=...)`:
   - `observation.state` and `action`: float32 (7,), names `[j1..j6, gripper]`
   - both image keys: `video` (or `image`) features, (H, W, 3)
2. For each npz: `add_frame({...})` for t in 0..T−1, with the frame's state, action, both images and the `task` string. Then call `save_episode()`.
   - LeRobot generates `timestamp`, `frame_index` and `episode_index` itself.
   - Ours already match its conventions, so they can be used to cross-check.
3. Optional: filter on `success`, or keep failed episodes with a flag for recovery training.

## Notes for policy learning
- The action space is absolute joint targets (like the real STS servos). The sim's velocity feedforward is an execution detail of `BurgersSim.execute`. A learned policy outputs the targets, and the same streamer adds the lead compensation.
- The gripper action is a width command. Commanding below the object width squeezes it at the 20 N force limit.
- Specimen poses and labels in the scripted demos come from sim ground truth. The policy sees only the images and the proprioceptive state.
