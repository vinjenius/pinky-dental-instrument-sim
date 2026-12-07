# v3: closed-loop cable bend + 14 mm parking telescopic tip with safe retract

Run: `.venv/bin/python dental_neck_sim_v3.py [--optimize]` (DIRECT; main run, retract tests, collision sweep, plots).
Earlier v1, v2 and weak-link files are unchanged.

Files: `make_urdf_v3.py`, `dental_instrument_v3.urdf`, `dental_neck_sim_v3.py`, `best_config_v3.json`, `metrics_v3.json`,
`run_log_v3.txt` (optimisation grid), `v3_tracking.png`, `v3_retract_events.png`, `v3_frames_montage.png`

## Joints
| idx | joint | type and axis | location | limits and drive |
|---|---|---|---|---|
| -1 | handle | fixed base | Al Ø9 × 135 mm, 54 g | n/a |
| 0 | neck_roll | revolute, X | x = 135 mm | ±90°, 20 mN·m, position servo |
| 1 | neck_bend | revolute, Y (+ = down) | x = 147 mm, pulley r = 2.5 mm | ±45°, 40 mN·m motor; 0.45 mm cable locked at 8 N/strand, 0.8° gearhead play, 14-bit magnetic encoder, closed loop |
| 2 | tip_extend | prismatic, 25° tip axis | 5 mm past the pulley | 0 = parked flush, 14 mm working (14.5 mm stop), 5 N, 0.3 m/s; return spring 1.0 N + 0.05 N/mm |
| 3 | tip_point | fixed | rod end | n/a |

Sleeve 20 mm × Ø2.0 mm, rod 20 mm × Ø1.2 mm. Guide overlap at full reach: 6 mm (5 × d). Reach from the bend axis: 25 mm parked, 39 mm at full.

## v2 vs weak-link G vs v3
| metric | v2 | weak-link G (v2 hardware + encoder) | v3 |
|---|---|---|---|
| bend model | rigid servo | cable + play + motor, encoder loop | same as G, 0.45 mm cable |
| stroke / parked | 0–9 mm, never flush | same as v2 | 0–14 mm, parks flush |
| guide overlap at full reach | 3 mm (2.5 d) | 3 mm | 6 mm (5 d) |
| rod–neck gap (worst) | 0.26 mm | 0.26 mm | 1.06 mm |
| tip tracking RMS, free motion | 0.39 mm (0.52 with compliance) | 0.33 mm | 0.47 mm (39 mm reach, includes extension) |
| tip error under 0.5 N side load, max | 1.51 mm at 8.2 mm reach (weak-link baseline A) | 0.25 mm at 8.2 mm | 0.27 mm at 13.4 mm |
| bend / roll RMS | 0.76° / 0.78° | n/a | 0.70° / 0.71° |
| extension RMS | 0.10 mm | n/a | 0.26 mm |
| peak bend torque / limit | 9 / 30 mN·m | 18 / 30 mN·m | 26 / 40 mN·m (33 at the 1 N over-force trip) |
| peak strand tension | 6.3 N | 7.2 N net | 13.3 N (about 14.6 N at the trip) |
| safety retract | none | none | 6 triggers plus a passive spring |

## Retract events (event at full reach 13.9 mm, bend 20 deg; parked = tip within 0.2 mm of flush)
| event | detected [ms] | trigger | parked after event [ms] | parked after threshold [ms] | retract stroke [ms] | peak rod speed [mm/s] | peak motor [N] |
|---|---|---|---|---|---|---|---|
| release | 31 | release | 97 | 97 | 66 | 306 | 2.1 |
| side_ramp | 89 | axial_overforce | 150 | 50 | 61 | 581 | 2.2 |
| axial_ramp | 111 | force_spike | 161 | 65 | 50 | 314 | 3.5 |
| spike | 2 | side_overforce | 65 | 65 | 63 | 594 | 2.1 |
| signal_loss | 20 | signal_loss | 90 | 90 | 70 | 305 | 2.1 |
| power_loss | 0 | power_loss | 86 | 86 | 86 | 204 | 2.1 |
| power_loss+0.5N_side | 0 | power_loss | 74 | 74 | 74 | 352 | 2.2 |

Self-collision sweep: 300 poses (roll ±90, bend ±45, extension 0–14.5 mm), 0 contacts, min clearance rod-handle 12.97 mm, rod-neck 1.06 mm, tiplink-handle 7.50 mm.
