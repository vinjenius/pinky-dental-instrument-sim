# v2: roll + cable bend + telescoping tip extension (v1 files are unchanged)

Run: `.venv/bin/python dental_neck_sim_v2.py --direct [--optimize]` (needs Python 3.11; build the venv with `uv venv --python 3.11 .venv && uv pip install pybullet numpy matplotlib`)

| idx | joint | type and axis | location | limits |
|---|---|---|---|---|
| -1 | handle | base (fixed grip) | Al Ø9 × 135 mm, 51 g | n/a |
| 0 | neck_roll | revolute, X | x = 135 mm | ±90°, 20 mN·m, 3 rad/s |
| 1 | neck_bend | revolute, Y (+ = down), pulley r = 2.5 mm | x = 147 mm | ±45°, 30 mN·m, 3 rad/s |
| 2 | tip_extend | prismatic along the 25° tip axis | sleeve entry, 4 mm past the pulley | 0–9 mm (0.5–8.5 mm commanded), 3 N, 20 mm/s |
| 3 | tip_point | fixed | rod end | n/a |

Files: make_urdf_v2.py, dental_instrument_v2.urdf, dental_neck_sim_v2.py, best_config_v2.json, iterations_v2.json,
metrics_best_v2.json, run_log_v2.txt, v2_neck_tracking.png, v2_frame_*.png, v2_frames_montage.png
