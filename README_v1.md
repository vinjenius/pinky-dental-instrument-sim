# Pinky-cued 2-DOF cable-driven dental neck: concept sim v1

Files
- `make_urdf.py` → regenerates `dental_instrument.urdf` (masses and inertias computed from the geometry)
- `dental_neck_sim.py`: the simulation (GUI by default, `--direct` for headless, `--optimize` runs the Evaluator-Optimizer)
- `best_config.json`, `iterations.json`, `metrics_best.json`, `run_log.txt` (optimizer run), `run_best_log.txt`
- `neck_tracking.png` (pinky signal / filtered target / actual angle / error / torque), `frame_*.png`, `frames_montage.png`

Setup: `uv venv --python 3.11 .venv && uv pip install pybullet numpy matplotlib`
(pybullet has no prebuilt wheel for Python 3.13, so it needs 3.11)

Joint layout (base = handle, fixed = held in the hand; +X runs toward the patient)
| idx | joint | type / axis | location | limits |
|---|---|---|---|---|
| -1 | handle | base link | Al Ø9 × 135 mm, 45 g incl. motors | n/a |
| 0 | neck_roll | revolute, X (handle axis) | x = 135 mm | ±90°, 20 mN·m, 3 rad/s |
| 1 | neck_bend | revolute, Y (pitch, + = tip down) | x = 147 mm, pulley centre, r = 2.5 mm | ±45°, 30 mN·m, 3 rad/s |
| 2 | tip_point_joint | fixed | end of the 18 mm tip, 25° down | n/a |

Best config (v4, chosen by grid search): two notch filters at 8.8 and 11.2 Hz (Q 1.5), no low-pass, no deadband, Kp 0.3 / Kd 1.0.
Results: bend RMS 0.73° (max 1.73°), roll RMS 0.79° (max 1.77°), tip RMS 0.30 mm (max 0.63 mm),
tremor attenuation 21 dB (bend) and 20 dB (roll), peak torque 9.6 of 30 mN·m (bend) and 5.7 of 20 mN·m (roll) under a 0.5 N probing load,
0 joint-limit hits, 0 self-contacts, 7.6 mm minimum clearance between tip and handle.
Tendon: 3.8 N net tension, 2.9 N preload per strand, 4.8 N peak strand tension, 5.8 N tensioner force, 7.7 mN·m on a 2 mm drum.
Cable compliance (0.3 mm wire rope, 140 mm long) adds about 2.1° of extra deflection under load. The sim does NOT include it (the joint servo is modelled as rigid).
