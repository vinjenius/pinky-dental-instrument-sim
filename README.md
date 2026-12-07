# Pinky-controlled dental instrument simulation

PyBullet models and tests of a pinky-cued dental hand instrument with an articulating neck and a retractable tip. The work runs from a first 2-DOF cable-driven neck (v1) through a weak-link study and several hardware revisions, ending at **v6**.

This repository is a **simulation and design study**, not a finished device. All handle masses, dimensions, force ratings, lock stiffnesses, retract times and tip-error figures are **simulation estimates** pending bench tests on real hardware. See the bench-test list in [`README_v6.md`](README_v6.md).

## Final design (v6)

| Item | Value |
|---|---|
| Handle | **41 g**, **Ø10.5 mm** × 135 mm (in the hand) |
| Drive | Bend and roll motors in a **forearm / sleeve pod** (~103 g, ~60 × 30 × 22 mm), **0.3 m Bowden** cables |
| Extension and locks | **Pneumatic**: double-acting piston, rod clamp, wrap-spring neck locks; fail-safe park on air or power loss |
| Tip stroke | **0–5 mm**, parks flush |
| Neck / head | Ø7 × 12 mm neck; reach 30 mm parked, 34.5 mm at full extension |
| Worst tip error under cutting load | **0.35 mm** (4 N pull-out; budget ≤ 0.4 mm) |
| Safety retract | Parks in 8–34 ms across the tested trip cases |

Working loads used in the later models: **4 N** side and **3 N** axial at the tip (estimates; see [`README_v4.md`](README_v4.md)). In-mouth height is about 10–12 mm at 0° bend, 19 mm at +20°, and 25 mm at +45°. Bends up to about 20° fit a typical second-molar opening; a 45° bend there is tight.

## Design evolution

| Version | What it is | Handle (sim.) | Notes |
|---|---|---|---|
| **v1** | 2-DOF cable-driven neck: roll ±90° and bend ±45°. Pinky flexion → bend, abduction → roll. Tremor notches at 8.8 and 11.2 Hz. | Ø9 mm, ~45 g | Rigid joint servos; no tip extension. |
| **v2** | Adds a prismatic tip, 0–9 mm, along the angled tip axis. | Ø9 mm, ~51 g | Extension never parks fully flush. |
| **Weak-link study** | Error budget under load: cable stretch and gearbox play dominate. | — | Closed-loop joint encoder is the main fix. See [`weak_link_study.md`](weak_link_study.md). |
| **v3** | Closed-loop cable bend plus a 0–14 mm telescopic tip that parks flush, with safety retract. | Ø9 mm, ~54 g | Built for probing loads (~0.5 N), not cutting. |
| **v4** | Sized for enamel bevels and caries excavation. Self-locking lead screw, spring-applied brakes, 0–5 mm stroke. | **Ø13 mm, ~95 g** | Motors, brakes and electronics in the handle. |
| **v5** | Air does extension and locking. Two layouts: motors in the handle (v5a) vs motors and valves at the chair (v5b, long Bowden). | v5a Ø13 mm / 102 g; v5b Ø10.5 mm / 40 g | Long (1 m-class) cables add slack; loaded error can exceed 0.4 mm. |
| **v6** | **Finalised v5b**: motors in a forearm pod, short 0.3 m Bowden, double-acting piston, faster valves. | **Ø10.5 mm, 41 g** | Worst loaded error **0.35 mm**. Chosen after the 40 g cord layout was accepted at 0.3–0.4 mm. |

Earlier version files are kept as-is. Each `README_vN.md` has the numbers, tests and open weak points for that step.

## How to run

Python **3.11** is required (`pybullet` has no prebuilt wheel for 3.13).

```bash
python3.11 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

Headless (DIRECT mode, recommended for the full test suite):

```bash
python dental_neck_sim_v6.py --direct
```

Interactive GUI:

```bash
python dental_neck_sim_v6.py --gui
```

v6 also accepts `--quick` and `--drive arm`. The full DIRECT run takes on the order of 40 s on an 8-core machine and writes `metrics_v6.json`, `run_log_v6.txt`, `v6_summary.png` and `bom_v6.csv`.

Earlier versions follow the same pattern, for example:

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

Raw per-frame renderer dumps (`frame_*.png`, `v2_frame_*.png`) are omitted; use the montage and tracking plots instead.

## Licence and use

Private design study. A public release should be considered against any patent plans before the visibility is changed.
