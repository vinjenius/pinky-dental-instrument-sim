# v5: pneumatic tip extension and pivot locks, two handle layouts, and the in-mouth footprint

**Files.** All new; the v1–v4 files are unchanged. The v1–v3 files pass their checksums (23/23). The v4 files have not been modified since 02:33 IST.
- `make_urdf_v5.py` writes `dental_instrument_v5a.urdf` and `dental_instrument_v5b.urdf`.
- `dental_neck_sim_v5.py` writes `metrics_v5.json`, `run_log_v5.txt` and `v5_tracking_retract.png`.
- `footprint_v5.py` writes `footprint_v5.json` and `v5_handle_mouth_compare.png`.
- To re-run: `.venv/bin/python make_urdf_v5.py && .venv/bin/python dental_neck_sim_v5.py && .venv/bin/python footprint_v5.py` (PyBullet DIRECT).

**URDF fix.** The pulley is now a 3.0 mm wrap radius (the v4 URDF had carried over 3.5 mm). The neck shrinks from Ø8 to Ø7 mm.

[S] = sourced figure, [E] = estimate.

## 1. Pneumatic sizing (both layouts)
| part | choice | why |
|---|---|---|
| supply | **2.5 bar g, regulated** from the unit's drive-air line | Dental units supply handpieces at about 2.5–4 bar [S: BPR Swiss unit specs]. An air motor runs on 2.2–2.7 bar drive pressure [S: KaVo INTRA LUX 181 L IFU]. The design is checked at 2.2 bar minimum. |
| extension piston | **Ø7 mm bore** (38.5 mm²), 6 mm stroke, PTFE seal; cylinder OD 9 mm, about 3 g | Required push = spring 2.5 N at 5 mm + 3 N axial cut + 1.3 N sleeve friction at 4 N side load + 0.25 N seal = **7.05 N**. Available: 9.6 N at 2.5 bar, 8.5 N at 2.2 bar. |
| return spring | 2.0 N + 0.1 N/mm, eddy damper 20 N·s/m (as v4) | retracts the tip whenever the chamber vents |
| chamber relief valve | **1.6 bar g** | A passive axial cap: the piston cannot push harder than about 6.2 N. |
| rod clamp | air-applied wedge collet on the piston rod, Ø5 mm annular piston (3.1 N), **slips at 3.5 N** [E] | Air alone is soft, about 1.2 N/mm (γPA²/V), so 3 N of axial load would push the tip back about 2.3 mm. The clamp holds the piston whenever the extension command is steady. It needs air to grip, so losing air releases it and lets the tip retract. |
| pivot locks | **wrap-spring locks**, spring-engaged and released by a Ø3 mm air piston (1.8 N at 2.5 bar). About 200 mN·m holding and 10 N·m/rad stiffness [E]. | A friction disc that holds 130–200 mN·m needs 130+ N of clamping, which does not fit a Ø7 mm neck. A wrap spring holds with almost no actuation force and locks at any angle. Losing air or power engages them. |
| valves, layout a | **4 × 3-way micro solenoid valves** (Lee LHD class: Ø7 mm, ≤4.5 g [S]): fill, vent (normally open), clamp, locks | Venting is the unpowered state, so the tip retracts on power loss. |
| valves, layout b | valves in the console; **3 quick-exhaust valves** in the handle (about 1 g each [E]) | Venting happens locally in the handle, so retract does not have to wait for the 1.8 m line. |
| air lines | a: one PU line, OD 2.5 / ID 1.5 mm. b: three lines, 1.8 m (piston ID 1.2 mm; clamp and locks ID 0.8 mm). | Air use is tiny: **0.009 Nl (a) and 0.03 Nl (b) per 10 s of use**, against 35–60 Nl/min for an air handpiece [S]. Line size is set by response time, not flow. |
| air into the head | the bend lock sits past the roll joint, so it needs a micro-tube (OD 1.0 / ID 0.5 mm) with a service loop across roll ±90° | **new weak point**: leaks, sterilisation, kinking |

## 2. Handle mass and diameter
| layout | total | Ø | what dominates the mass |
|---|---|---|---|
| v4 (recounted with the same method) | **93 g** (v4 README said ~95) | 13 mm | 2 motors 42 g, screw drive 8 g, electric brakes 6 g |
| **v5a**: motors in the handle | **102 g** | **13 mm** (set by the Ø10 mm motors) | 2 motors 42.4 g [S: maxon DCX10L 11 g + GPX10 4-stage 8.2 g + encoder about 2 g], 4 valves 18 g [S], piston, clamp and wire 5.6 g, PCB 7.5 g, neck and head 9.1 g |
| **v5b**: motors and valves in the console, Bowden drive | **40 g** + cord | **10.5 mm** (set by the Ø9 mm cylinder) | neck and head 9.1 g, shell 9.4 g, piston and clamp 5.6 g, Bowden ends and roll drum 5 g, QEVs and manifold 4 g |
| v5b with the valves kept in the handle | about 56 g | 10.5 mm | +16 g |
| double-acting piston (recommended, below) | +4.5 g (a) / +1 g (b) | – | one extra valve or line |
| reference: manual hand instruments | 10–25 g, Ø6.5–11 mm; ergonomic target ≤15 g and about Ø10 mm [S: PubMed 20448326; Dong et al., CDC stacks 188348] | | |
| reference: contra-angle handpiece (no motor) | 66–98 g, head Ø8.7–9.8 mm [S: Bien-Air CA 1:5 / EVO.15 / CA 20:1; Sirona K150750] | | |

The itemised budget is in `footprint_v5.json`.
- **v5a is no lighter than v4.** The valves weigh about as much as the screw drive and electric brakes they replace.
- **v5b is 2.3× lighter** and close to an ergonomic hand-instrument diameter, but still 2–3× the mass of a manual excavator.
- v5b also adds a cord of about Ø8–9 mm carrying 3 air lines, 4 Bowden cables and the wires. I estimate 60–80 g/m, which drags on the hand.

## 3. In-mouth footprint (identical for v5a and v5b; from the URDF meshes)
| | v4 | **v5** |
|---|---|---|
| neck Ø × length / head width | 8 × 12 mm / 7.8 mm | **7 × 12 mm / 7.0 mm** |
| reach beyond the handle, parked / at 5 mm (bend 0) | 30.1 / 34.5 mm | **30.1 / 34.5 mm** |
| tip position, parked / 5 mm (ahead of the handle, below its axis) | 29.7 & 5.9 / 34.2 & 8.0 mm | same |
| vertical height of the in-mouth part: bend 0 parked / 5 mm | 10.9 / 12.7 mm | **10.4 / 12.2 mm** |
| same at bend +20° / +45° (5 mm) | 19.6 / 25.6 mm | **19.1 / 25.1 mm** |
| swept volume, bend ±45 × roll ±90 × 0–5 mm | 10.4 cm³ | **10.2 cm³**, box 35.5 L × 43.3 W × 32.2 H mm (z from −21.8 to +10.5) |
| contra-angle head, for comparison | head Ø9.4–9.8, height 13.5–15.5 mm; **21.5–22.9 mm with a 19 mm bur** [S: Bien-Air] | |
| hand excavator | in-mouth shank about Ø1.5–2.5 mm with a 1–2 mm spoon [E] | |

**Fit in the mouth.** Mean maximum opening is **35.1 ± 4.9 mm at the 1st molar and 29.2 ± 4.7 mm at the 2nd molar** (incisal 51.0 mm; n = 100) [S: Int J Prosthodont, doi 10.11607/ijp.9815]. Indian adults average 51.3 mm (men) and 44.3 mm (women) at the incisors [S: PMC3428458].
- At bend 0–20°, the 12–19 mm height is less than a contra-angle with a bur (21.5–22.9 mm) and fits the mean 2nd-molar space with 10–17 mm to spare.
- At bend +20°, it is at the limit for small openings (mean − 2SD at the 2nd molar is 19.8 mm).
- At **bend +45° (25 mm) it does not fit a small 2nd-molar opening**, so near-vertical approaches at 2nd molars need a smaller bend or a more open mouth.
- The 7 mm neck is about 3–4× the cross-section of an excavator shank, but slimmer than a contra-angle head (9.4–9.8 mm).

## 4. PyBullet re-run
Settings: DIRECT, 20 kHz physics. The extension is modelled as compressible air: adiabatic chamber, ISO-6358 orifice flows, valve lag, and for layout b the hose volume, a 5 ms acoustic delay and the QEV. It also includes piston seal friction, the clamp, the wire and the rod. Brake mode is used.

Layout b also models Bowden lost motion of 4.3° at bend and 3.2° at roll. This comes from capstan friction (μ 0.06 over 270°, 4 N preload [E]), drifts ±40% as the cord moves, and is cancelled by feed-forward at its nominal value. b uses retuned air-loop gains (Kp 800 N/m against 6000 N/m for a). The main run adds a 4 N **pull-out** stroke, as when the spoon pulls.

| metric | v4 (brake) | **v5a** | **v5b** |
|---|---|---|---|
| tip RMS, free motion (max) | 0.34 (1.05) mm | **0.35 (1.05) mm** | **0.48 (1.93) mm**; spikes at direction reversals and lock releases |
| 4 N side load, Z / Y | 0.15 / 0.19 mm | **0.19 / 0.29 mm** | **0.27 / 0.38 mm** |
| 3 N axial | 0.17 mm | **0.13 mm** | **0.36 mm** |
| 4 N pull-out | n/a | **0.32 mm** (rod to 5.16 mm) | **0.40 mm** (5.13 mm) |
| extension RMS | 0.09 mm | 0.14 mm | 0.18 mm |
| peak bend / roll torque | 63 / 53 mN·m | 63 / 53 | 74 / 53 |
| peak chamber pressure / clamp force | – | 1.13 bar g / 2.9 N | 1.18 bar g / 2.9 N |
| false trips (10 s with cutting strokes) | 0 | 0 | 0 |
| collision sweep, 250 poses | 0 contacts, 0.78 mm | **0 contacts**, rod–neck 0.80 mm | same |

**Retract tests**, at full 5 mm, bend 20° and roll 30°. Times are milliseconds from the trigger until the tip is parked within 0.2 mm of flush.

| event | v5a | v5b |
|---|---|---|
| pad release (detected after 31 ms) | 39 | 62 |
| signal loss (20 ms watchdog) | 55 | 73 |
| power loss | 54 | 72 |
| **air-supply loss** (detected after 12 ms; locks engage) | 55 | 74 |
| power loss / release with 4 N pushing in | 31 / 26 | 45 / 43 |
| power loss with 5.9 N pushing in | 22 | (tripped on position fault before the event; see the weak points) |
| side trip (6.0 N normal to the tip) / axial trip (5.0 N) | 23 / 17 | 29 / 20 |
| axial overload with the electronic trip off: tip yields through the clamp and relief valve, then the position-fault trip fires | at 8.0 N, 12 | at 5.3 N, 20 |
| 4 N step (spike) | 32 | 40 |
| **pull-out 4 N / 5.9 N, single-acting** | **not parked**: pulled to the 5.5 mm stop | **not parked** |
| pull-out 4 N / 5.9 N, **double-acting** | **21 / 28** | **23 / 28** |
| power loss during pull-out (any variant, as v4) | not parked; parks when the load lets go | same |

Every parked case is under 100 ms after the trigger: a takes 17–55 ms and b takes 20–74 ms. v4 took 11–43 ms.

## 5. Weak points the air introduced
1. **No powered pull-back with a single-acting piston.** v4's screw and shoulder could pull the tip home against a pulling load; a spring-only return cannot beat a 4 N spoon pull. A **double-acting piston** fixes this (parks in 21–28 ms) for one more valve or line.
2. **Air is soft.** Without the clamp the tip would give way about 2.3 mm under a 3 N axial load. Stiffness under load now depends on a new clamp part with estimated values. In b the clamp and locks take about 35 ms to engage, so loads applied before they engage are held only by the air loop. That is why b tripped on a position fault with 5.9 N applied from the start.
3. **The mechanical axial breakaway is gone.** It is replaced by the 1.6 bar relief valve and the position-fault trip. Yield is at 5.3–8 N, above the 5 N electronic axial trip.
4. **Air has to reach the head.** The bend lock needs a micro-tube across the roll joint. Air quality must meet ISO 7494-2 (dry, oil-free) [S: KaVo IFU].
5. **Layout b only: the Bowden drive costs accuracy.** Lost motion drifts with cord posture, giving tracking spikes up to about 1.9 mm and 0.27–0.40 mm under load, above the 0.3 mm target for side Y, axial and pull-out. Retract is also slower through the QEVs.
6. A new **dependence on chair air**. Air loss is detected in 12 ms, and the tip retracts and the locks engage.

## 6. Recommendation
- Layout a has no ergonomic benefit: it is 102 g and Ø13 mm.
- Layout b gives the user what they asked for (40 g, Ø10.5 mm, about 2.3× lighter than v4) with the same in-mouth size. But it loses some accuracy to the Bowden drive.
- **Recommended: v5b with a double-acting piston, and the Bowden run shortened or stiffened** (console on the chair arm with a run of about 1 m or less, or a motor pod about 25 cm back on the cord). Measure the real Bowden friction on a bench rig before committing.
- If 0.3 mm under load is non-negotiable, use v5a, or v4 with the screw, and accept about 100 g.
