# Pinky-cued dental instrument simulation

A practising dentist's PyBullet study of a slim hand instrument whose neck bends and rolls with the pinky, and whose tip can extend a few millimetres to reach — then retract flush if anything goes wrong.

[![Open In Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/vinjenius/pinky-dental-instrument-sim/blob/main/pinky_sim_colab.ipynb)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![Python 3.11](https://img.shields.io/badge/python-3.11-blue.svg)](https://www.python.org/downloads/)
[![PyBullet 3.2.7](https://img.shields.io/badge/PyBullet-3.2.7-orange.svg)](https://pybullet.org/)

![A gloved hand holds the v6 handle in a modified pen grasp while the free pinky flexes and extends: the neck bends, rolls, the tip extends, then a safety retract parks it flush](hero.gif)

*The animation (rendered in Blender, gloved hand; [higher-quality MP4](hero.mp4)): thumb and index pinch the handle, the middle finger supports it and the ring finger is the fulcrum. **The pinky stays free** and steers the tip. Pinky flexion bends the neck, pinky extension straightens it, sideways pinky abduction rolls it, and pressing a small pad on the pinky extends the tip 0-5 mm. Releasing the pad triggers the safety retract (parks in 8-34 ms). The inset shows the tip close up. The hand and the pad position are illustrative; the cue-to-motion mapping is the one used in `dental_neck_sim_v6.py`.*

![v6 summary: tracking, retract trips, mass and in-mouth envelope](v6_summary.png)

## Why this exists

<!-- Vinamra: please edit this section into your own words. This is only a draft, written in your voice as a practising dentist in Vidisha so you can rewrite the phrasing while keeping the clinical point. -->

I practise dentistry in Vidisha, and some of the most awkward work I do is on the distal surfaces of second molars. A straight handpiece or excavator makes me crank my wrist just to see and reach the far wall, especially when I am bevelling enamel or excavating caries in a tight opening. That strain adds up over a clinic day, and it also makes it harder to be gentle and precise.

This project explores a different idea: a slim hand instrument whose neck bends and rolls when I move my pinky, with a tip that can extend a few millimetres to reach deeper and then retract flush if anything goes wrong. What you will find here is a physics simulation and design study, not a finished device, but it is aimed at a problem I meet in the chair.

## How the pinky steers the tip (v6 simulation mapping)

| Pinky cue | Neck / tip response |
|---|---|
| Flexion (neutral about 10°) | Neck **bend**: 1.5° per degree of flexion; extension back to neutral straightens it |
| Abduction (sideways) | Neck **roll**: 4° per degree |
| Pad pressure, about 0.45 to 3 N | Tip **extends** 0 to 5 mm |
| Pad released (below about 0.4 N), or signal, power or air loss | **Safety retract**: the tip parks flush |

## Key results (v6, simulated)

| Item | Value |
|---|---|
| Handle | **41.3 g**, **Ø10.5 × 135 mm** (in the hand) |
| Motor pod | **~103 g**, ~60 × 30 × 22 mm, on a short cord with a **0.3 m Bowden** (worn on the forearm or sleeve) |
| Worst tip error under load | **0.35 mm** (4 N pull-out; budget ≤ 0.4 mm) |
| Safety retract | All **26** trip cases park in **8–34 ms** |
| Collisions | **0** contacts in **250** poses |
| Neck / reach | Neck **Ø7 mm**; reach **30 mm** parked, **34.5 mm** at 5 mm extension |
| In-mouth height | 10.4 mm at 0° bend, 19.1 mm at +20°, 25.1 mm at +45°. Fits molars up to about a **20°** bend; 45° is tight at a second molar. |

Working loads used in the later models: **4 N** side and **3 N** axial at the tip (estimates). Drive and locks: a double-acting air piston for the 0–5 mm tip stroke, an air-applied rod clamp, and wrap-spring neck locks, with a fail-safe park on air or power loss. See [`README_v6.md`](README_v6.md) for the full test table, bill of materials and bench-test list.

## Quick start

**In the browser:** open the [Colab notebook](https://colab.research.google.com/github/vinjenius/pinky-dental-instrument-sim/blob/main/pinky_sim_colab.ipynb). It installs the dependencies, clones this repo, runs the v6 suite and shows the figures and key metrics.

**On your machine:** Python **3.11** is required (`pybullet` has no official wheel for 3.13+).

```bash
git clone https://github.com/vinjenius/pinky-dental-instrument-sim.git
cd pinky-dental-instrument-sim
python3.11 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

Headless (DIRECT mode, the default; about 40 s on an 8-core machine):

```bash
python dental_neck_sim_v6.py
```

Interactive GUI (watch the main 10 s scenario):

```bash
python dental_neck_sim_v6.py --gui
```

`--quick` runs only the main scenario. `--drive arm` compares a 1.0 m chair-arm Bowden against the chosen 0.3 m forearm-pod drive. The full run writes `metrics_v6.json`, `v6_summary.png` and `bom_v6.csv`.

Earlier versions follow the same pattern (these scripts take `--direct` for headless):

```bash
python dental_neck_sim.py --direct          # v1; add --optimize for the tuner
python dental_neck_sim_v2.py --direct
python dental_neck_sim_v3.py --direct
python dental_neck_sim_v4.py --direct
python dental_neck_sim_v5.py
python footprint_v5.py
python weak_link_study.py
```

Scripts use gravity −9.81 m/s², `pybullet_data`, and `setJointMotorControl2` (POSITION / VELOCITY). Joint indices, link transforms and limits are commented in each script and URDF.

## How the design evolved

- **v1** — 2-DOF cable-driven neck: roll ±90° and bend ±45°. Pinky flexion maps to bend, abduction to roll. Tremor notches at 8.8 and 11.2 Hz. Handle about Ø9 mm, 45 g. Rigid joint servos; no tip extension. Details: [`README_v1.md`](README_v1.md).
- **v2** — Adds a prismatic tip, 0–9 mm, along the angled tip axis. Handle about 51 g. The extension never parks fully flush. Details: [`README_v2.md`](README_v2.md).
- **Weak-link study** — Error budget under load: cable stretch and gearbox play dominate. A closed-loop joint encoder is the main fix. Details: [`weak_link_study.md`](weak_link_study.md).
- **v3** — Closed-loop cable bend plus a 0–14 mm telescopic tip that parks flush, with safety retract. Handle about 54 g. Built for probing loads (~0.5 N), not cutting. Details: [`README_v3.md`](README_v3.md).
- **v4** — Sized for enamel bevels and caries excavation. Self-locking lead screw, spring-applied brakes, 0–5 mm stroke. Handle grows to about **Ø13 mm, 95 g** because the motors, brakes and electronics sit in the handle. Details: [`README_v4.md`](README_v4.md).
- **v5** — Air does extension and locking. Two layouts: motors in the handle (v5a, still ~102 g) versus motors and valves at the chair (v5b, **Ø10.5 mm / 40 g**) with a long Bowden. The long cables add slack; loaded error can exceed 0.4 mm. Details: [`README_v5.md`](README_v5.md).
- **v6 (current)** — Finalised v5b: motors in a forearm pod, short 0.3 m Bowden, double-acting piston, faster valves. Handle **Ø10.5 mm, 41.3 g**. Worst loaded error **0.35 mm**. Details: [`README_v6.md`](README_v6.md).

## File map

| Version | Scripts | Model | Notes and results |
|---|---|---|---|
| v1 | `make_urdf.py`, `dental_neck_sim.py` | `dental_instrument.urdf` | `README_v1.md`, `best_config.json`, `iterations.json`, `metrics_best.json`, `run_log.txt`, `run_best_log.txt`, `neck_tracking.png`, `frames_montage.png` |
| v2 | `make_urdf_v2.py`, `dental_neck_sim_v2.py` | `dental_instrument_v2.urdf` | `README_v2.md`, `best_config_v2.json`, `iterations_v2.json`, `metrics_best_v2.json`, `run_log_v2.txt`, `v2_neck_tracking.png`, `v2_frames_montage.png` |
| Weak-link | `weak_link_study.py` | (uses v2 model) | `weak_link_study.md`, `weak_link_results.json`, `weak_link_log.txt`, `weak_link_error_budget.png`, `weak_link_fix_comparison.png` |
| v3 | `make_urdf_v3.py`, `dental_neck_sim_v3.py` | `dental_instrument_v3.urdf` | `README_v3.md`, `best_config_v3.json`, `metrics_v3.json`, `run_log_v3.txt`, `run_best_log_v3.txt`, `v3_tracking.png`, `v3_retract_events.png`, `v3_frames_montage.png` |
| v4 | `make_urdf_v4.py`, `dental_neck_sim_v4.py` | `dental_instrument_v4.urdf` | `README_v4.md`, `best_config_v4.json`, `iterations_v4.json`, `metrics_v4.json`, `run_log_v4.txt`, `v4_tracking.png`, `v4_retract_events.png`, `v4_frames_montage.png` |
| v5 | `make_urdf_v5.py`, `dental_neck_sim_v5.py`, `footprint_v5.py` | `dental_instrument_v5a.urdf`, `dental_instrument_v5b.urdf` | `README_v5.md`, `metrics_v5.json`, `footprint_v5.json`, `run_log_v5.txt`, `v5_tracking_retract.png`, `v5_handle_mouth_compare.png` |
| v6 | `dental_neck_sim_v6.py` (builds its own URDF) | `dental_instrument_v6.urdf` | `README_v6.md`, `metrics_v6.json`, `run_log_v6.txt`, `bom_v6.csv`, `v6_summary.png` |

The Colab notebook is [`pinky_sim_colab.ipynb`](pinky_sim_colab.ipynb). Raw per-frame renderer dumps (`frame_*.png`, `v2_frame_*.png`) are omitted; use the montage and tracking plots instead.

## Limitations

These are **simulation estimates, not bench-tested hardware numbers**. Handle masses, dimensions, force ratings, lock stiffnesses, retract times and tip-error figures all need to be confirmed on a physical prototype. Lock stiffness in particular sets the loaded error: the v6 model assumes 15 N·m/rad; at the earlier 10 N·m/rad estimate the 4 N pull-out error exceeds the 0.4 mm budget. The 103 g motor pod must be clipped to the forearm or sleeve, or the cord will tug the handle. See the eleven-item bench-test list at the end of [`README_v6.md`](README_v6.md).

## Licence

This project is released under the [MIT License](LICENSE).

The hand in `hero.gif` / `hero.mp4` is the `generic-hand` model from [WebXR Input Profiles](https://github.com/immersive-web/webxr-input-profiles) (MIT License, © 2019 Amazon), re-posed and rendered; see [CREDITS.md](CREDITS.md).

## Contact and feedback

Comments, issues and collaborators are welcome — from dentists, robotics people, and anyone who has built clinical tools. Please open a GitHub issue on this repository, or get in touch.
