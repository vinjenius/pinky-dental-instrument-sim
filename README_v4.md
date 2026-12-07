# v4: neck that can take cutting loads (enamel bevels, caries excavation), 0–5 mm parking tip

Files (new; v1–v3 files are unchanged, md5 verified): `make_urdf_v4.py` → `dental_instrument_v4.urdf`, `dental_neck_sim_v4.py`,
`best_config_v4.json`, `iterations_v4.json`, `metrics_v4.json`, `run_log_v4.txt`, `v4_tracking.png`, `v4_retract_events.png`,
`v4_frames_montage.png`. Re-run: `.venv/bin/python dental_neck_sim_v4.py [--optimize]` (PyBullet DIRECT, 20 kHz physics, 1 kHz supervisor).

## Design loads: what was found, what was estimated
| load | value used | basis |
|---|---|---|
| side load at the tip, working | **4 N** | ESTIMATE. Closest measured data: curette scaling in vivo averaged 5.7 N (range 1–10.4 N, dentists), root planing 4.6 N (Zappa et al. 1991, J Periodontol 62:335, doi 10.1902/jop.1991.62.5.335). Rotary enamel cutting is only ~0.3 N and cavity prep ~1.0–1.4 N (Cresswell-Boyes et al., J Dent Educ, doi 10.1002/jdd.13749). I found no measured force for a spoon excavator or an enamel hatchet or chisel. |
| axial push at the tip, working | **3 N** | ESTIMATE (bevelling or planing stroke along the blade) |
| electronic trips | side **6 N**, axial **5 N**, spike **>3 N rise within 20 ms** | 1.5× side and 1.7× axial above the working loads. v3 trips were 1.0, 1.2 and 0.8 N. |
| mechanical axial fuse | coupling breaks away at **9 N wire force ≈ 6.2 N tip push** at 5 mm | measured in the sim (`axial_breakaway`) |

## Hardware changes from v3
| item | v3 | v4 |
|---|---|---|
| stroke | 0–14 mm, parks flush | **0–5 mm**, parks flush (5.5 mm hard stop) |
| guide | sleeve 20 × Ø2.0, rod Ø1.2; 6 mm overlap at full reach | sleeve **14 × Ø2.4 (ID 1.65)**, rod **Ø1.6 × 14 mm**; **9 mm overlap at full reach (5.6 d)**, pinch ratio (2L+a)/a = 2.1 |
| reach from the bend axis | 25 mm parked, 39 mm full | about 19 mm parked, **about 24 mm full** |
| bend drive | 40 mN·m, 0.45 mm cable on a 2.5 mm pulley, 8 N per strand | **150 mN·m**, 0.45 mm 7×19 cable on a **3.0 mm** pulley, **15 N** preload per strand (optimiser choice; 0.6 mm on 3.5 mm scored almost the same with SF 8.4) |
| roll drive | 20 mN·m | **150 mN·m** (a lateral load acting through the tip offset puts up to about 130 mN·m on the roll axis) |
| brakes | none | **spring-applied brakes on bend and roll** (estimated 200 mN·m slip, 15 N·m/rad locked stiffness). They engage after the command stays within ±0.5° for 0.1 s, release on a command change of 0.25° in free air or 1.5° in contact, and engage on any fault or power loss. |
| extension drive | 5 N backdrivable carriage | **self-locking 0.5 mm-lead screw** (about 5° lead angle, below the friction angle for μ ≥ 0.15, so it does not back-drive), 0.1 m/s. Push-pull wire through a **power-held coupling** (fail-safe release, 9 N breakaway) plus a **one-way pull shoulder** (0.3 mm gap) so a powered retract drags the rod home. |
| return spring | 1.0 N + 0.05 N/mm | **2.0 N + 0.10 N/mm** (2.5 N at 5 mm), eddy damper 20 N·s/m |
| tip force sensing | estimated from the drive | **strain-gauge shank sensor**, 3 axes, 1 kHz, 0.05 N noise |
| handle | Ø9 mm, 54 g | **Ø13 mm, about 95 g** (two 10 mm geared motors, two brakes, a 6–8 mm screw motor, electronics) |
| neck | | Ø8 mm (could shrink to about 7 mm with the 3 mm pulley; the URDF still draws the 3.5 mm pulley) |

Sizing (estimates):
- Bend joint torque at a 4 N side load is about 89 mN·m quasi-static, or about 133 mN·m at the 6 N trip. With the brake engaged the cable does not carry this.
- In servo-only mode, the 0.45 mm cable with 15 N preload goes slack above 90 mN·m. That is why the servo-only results below are worse.
- The rope breaks at about 146 N against a peak strand tension of 25.5 N, giving **SF 5.7**. Pulley D/d is 13.3.
- Screw motor torque is about 9 N × 0.5 mm / (2π × 0.3) ≈ 2.4 mN·m at about 12,000 rpm.

## Results (DIRECT, best config = brake mode, 0.45 mm cable)
| metric | v3 | **v4 (brake)** | v4 servo-only |
|---|---|---|---|
| tip RMS error, free motion | 0.47 mm | **0.34 mm** | 0.33 mm |
| tip max, free motion (fast pinky moves) | 1.45 mm | 1.05 mm | 1.03 mm |
| tip error under side load | 0.27 mm at **0.5 N**, 13.4 mm reach | **0.15 mm (Z) / 0.19 mm (Y) at 4 N**, 5 mm reach | 0.62 / 0.33 mm |
| tip error under 3 N axial load | n/a | **0.17 mm** | 0.29 mm |
| extension RMS | 0.26 mm | 0.09 mm (4.94 mm held under load) | same |
| peak bend / roll torque against the limit | 26 / 40 mN·m | 63 / 150 and 53 / 150 mN·m in the main run; up to 155 mN·m held by the brake (200 mN·m) at 5.9 N in the fault tests | |
| peak push-wire force against the coupling | 2.5 N | 6.2 N / 9 N | |
| cable SF | | 5.7 | |
| false trips in 10 s with cutting strokes | 0 | 0 | 0 |
| rod–neck clearance (250-pose sweep, 0–5.5 mm) | 1.06 mm | 0.78 mm, 0 contacts | |

The target was under 0.3 mm at the 4 N side and 3 N axial loads, and the brake mode meets it. Servo-only mode does not meet it with this cable. The quick optimisation pass compared 8 candidates (servo or brake × two cable/pulley pairs × two encoder gains); see `run_log_v4.txt`.

## Retract tests (event at full 5 mm, bend 20°, roll 30°; parked = within 0.2 mm of flush)
| event | trigger | detected [ms] | parked after the trigger [ms] |
|---|---|---|---|
| pad release | release | 31 | 29 |
| signal loss | watchdog | 20 | 43 |
| power loss | spring | 0 | 43 |
| power loss with 4 N side load (pushing in) | spring | 0 | 24 |
| power loss with 5.9 N side load (pushing in) | spring | 0 | 20 |
| release with 4 N side load (pushing in) | release | 31 | 16 |
| release with 4 N / 5.9 N side load (**pulling out**) | release, carriage pull shoulder | 31 | 35 / 36 |
| **power loss with 4 N pull-out load** | spring | 0 | **not parked**. The spring (2.5 N) cannot overcome a pull-out load plus friction. The self-locking carriage and shoulder limit outward creep to +0.3 mm, the brakes hold bend and roll, and the spring parks the tip once the load drops. |
| side ramp at 20 N/s | side over-force at 7.4 N world-Z (6.0 N normal to the tip) | 370 | 18 |
| axial ramp at 20 N/s | axial over-force at 5.0 N | 250 | 13 |
| axial ramp with the electronic trip disabled | mechanical coupling breakaway at 6.24 N | 312 | 11 |
| 4 N step | spike | 0 | 25 |

Every case except the power-loss pull-out case parks within 13–67 ms of the event or trip, which is well inside the 100–150 ms goal.

Rod pinch: at the 4 N side load the guide reaction is about 8.4 N and sleeve friction about 1.3 N at μ 0.15. At 6 N it is about 1.9 N, against a spring force of 2.0–2.5 N. The margin is thin under a side load at power loss, so a DLC- or PTFE-coated rod (μ ≈ 0.08) is advised.

## Concerns
1. The handle is Ø13 mm and about 95 g, against roughly 15–20 g and 8–11 mm for a manual instrument (estimate). This is a fatigue and control issue for the clinician.
2. All brake values are estimates (200 mN·m, 15 N·m/rad). The brake's locked stiffness drives the under-load result. By hand calculation, a 5 N·m/rad brake would give about 0.4 mm at 4 N (0.089 N·m ÷ 5 × 24 mm); this was not simulated.
3. Power loss while the tip is hooked under a pull-out load leaves the tip out until the load relaxes. This is physically unavoidable with a 2.5 N spring.
4. The cutting forces are estimates. If excavation proves closer to the 10–15 N seen in scaling, both the trip levels and the brakes have to rise.
5. The cable preload (15 N per strand, about 30 N on the pivot) adds bearing friction. Use a ceramic or jewel pivot.
6. Free-motion tip error still peaks at about 1 mm during fast pinky moves. Under load the tip holds well; in transit it is the same as v3.
