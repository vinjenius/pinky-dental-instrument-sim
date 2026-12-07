#!/usr/bin/env python3
"""
v2 concept sim: pinky-cued 3-DOF dental neck/tip (roll + cable bend + telescoping tip extension).

  pinky flexion   -> neck_bend  (J1, cable pulley, rotation motor drum at the rear of the handle)
  pinky abduction -> neck_roll  (J0)
  pinky PAD PRESSURE (force pad under the pinky) -> tip_extend (J2, translation motor, push-pull wire)

Usage:  python dental_neck_sim_v2.py [--direct] [--optimize] [--duration 10]

Joint indices in dental_instrument_v2.urdf (base = handle, fixed = hand grip):
  -1 handle      origin at the back end of the handle, +X toward patient, +Z up
   0 neck_roll   REVOLUTE  axis +X at x = 135 mm         +/-90 deg, 20 mN*m, 3 rad/s
   1 neck_bend   REVOLUTE  axis +Y at x = 147 mm (pulley) +/-45 deg, 30 mN*m, 3 rad/s, + = tip down
   2 tip_extend  PRISMATIC along the 25-deg tip axis, origin 4 mm past the pulley centre
                 0..9 mm hardware (0.5..8.5 mm commanded), 3 N, 20 mm/s
   3 tip_point   FIXED at the end of the telescoping rod
"""
import argparse, json, os, time
import numpy as np
import pybullet as p
import pybullet_data
from dental_neck_sim import TremorFilter, band_rms     # v1 filter blocks, reused unchanged

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, "dental_instrument_v2.urdf")
J_ROLL, J_BEND, J_EXT, L_TIP = 0, 1, 2, 3
DT = 1.0 / 1000.0
JOINT_DAMPING = {J_ROLL: 5e-6, J_BEND: 5e-6, J_EXT: 0.01}  # explicit damping must stay < 2*m_eff/dt

# ---------------- bend tendon + PASSIVE tensioner ----------------
PULLEY_R, DRUM_R = 0.0025, 0.0020
CABLE_D, CABLE_E_EFF, CABLE_L, CABLE_FILL = 0.00030, 70e9, 0.140, 0.60
K_CABLE = CABLE_E_EFF * CABLE_FILL * np.pi * (CABLE_D / 2) ** 2 / CABLE_L     # N/m per strand (~21 N/mm)
# Passive tensioner options (no motor):
#  "lock":   compression spring sets preload at assembly/cassette clip-in, then a wedge/set-screw clamps the
#            tensioner block -> loop stays rigid, joint stiffness 2*k*r^2 (same as v1)
#  "spring": spring stays live on the return strand -> soft path in series, roughly halves joint stiffness
TENSIONER = "lock"
K_SPRING = 500.0            # N/m (0.5 N/mm) tensioner spring; soft so preload barely changes with creep/thermal
SPRING_PRELOAD = 4.5        # N per strand; must exceed the peak net tension to stop the slack strand going slack
def bend_joint_stiffness(mode=TENSIONER):
    k1 = K_CABLE
    k2 = K_CABLE if mode == "lock" else 1 / (1 / K_CABLE + 1 / K_SPRING)
    return (k1 + k2) * PULLEY_R ** 2                       # N*m/rad

# ---------------- extension transmission: push-pull wire through the neck ----------------
WIRE_D, WIRE_E, WIRE_L = 0.0004, 60e9, 0.150   # 0.4 mm superelastic NiTi push-pull wire in a PTFE-lined coil sheath
K_SHEATH = 40e3                                # N/m, sheath compression/settling, in series
K_WIRE = 1 / (1 / (WIRE_E * np.pi * (WIRE_D / 2) ** 2 / WIRE_L) + 1 / K_SHEATH)
WIRE_OFFSET = 0.0005   # m: wire crosses the bend pivot 0.5 mm off the pin axis -> path length changes by d*theta
MU_SHEATH = 0.20       # capstan friction in the bent sheath: F_motor = F_rod * exp(mu*|theta|) + F0
F0_SHEATH = 0.15       # N, static drag of the wire in the sheath
# sign: positive bend shortens the wire path on the tip side -> rod is pushed out by d*theta
COUPLING_SIGN = +1.0

# ---------------- loads ----------------
LOAD_LATERAL = dict(F=0.5, window=(3.8, 5.3))   # N, tooth reaction +Z (world) at the tip
LOAD_AXIAL = dict(F=0.5, window=(6.6, 7.6))     # N, end-on probing: reaction along -tip axis

# ---------------- pinky signals ----------------
FLEX_NEUTRAL, GAIN_BEND, GAIN_ROLL, SOFT_BEND, SOFT_ROLL = 10.0, 1.5, 4.0, 40.0, 85.0
P_REST, P_DB, P_MAX = 0.30, 0.45, 3.0          # N: resting contact, deadband edge, full-stroke pressure
EXT_MIN, EXT_MAX = 0.0005, 0.0085              # m, commanded extension range inside the 0..9 mm stroke
CROSSTALK = 1.2                                # deg of extra pinky flexion per N of pad pressure (pressing curls the pinky)

def smoothstep(t, t0, dur):
    x = np.clip((t - t0) / dur, 0, 1); return x * x * (3 - 2 * x)

def pinky_signals(t, seed=1):
    rng = np.random.default_rng(seed)
    def tremor(amp):
        x = np.zeros_like(t)
        for f in rng.uniform(8.0, 12.0, 6):
            x += np.sin(2 * np.pi * f * t + rng.uniform(0, 2 * np.pi))
        return amp * x * (1 + 0.3 * np.sin(2 * np.pi * 0.4 * t)) / np.sqrt(3)
    flex_int = 10 + 15 * np.sin(2 * np.pi * 0.25 * t) + 5 * np.sin(2 * np.pi * 0.6 * t + 1.0)
    abd_int = 12 * np.sin(2 * np.pi * 0.15 * t + 0.5)
    # pad pressure: deliberate dwell levels (retracted -> mid -> full -> partial -> retracted)
    pr_int = (P_REST + 1.2 * smoothstep(t, 1.2, 0.6) + 1.5 * smoothstep(t, 5.4, 0.6)
              - 2.0 * smoothstep(t, 8.0, 0.6) - 0.7 * smoothstep(t, 9.2, 0.5))
    pr_meas = pr_int + tremor(0.06) + rng.normal(0, 0.01, t.size)
    flex_meas = flex_int + CROSSTALK * (pr_int - P_REST) + tremor(0.8) + rng.normal(0, 0.05, t.size)
    abd_meas = abd_int + tremor(0.5) + rng.normal(0, 0.05, t.size)
    return dict(flex_int=flex_int, flex_meas=flex_meas, abd_int=abd_int, abd_meas=abd_meas, pr_int=pr_int, pr_meas=pr_meas)

map_bend = lambda f: np.clip(GAIN_BEND * (f - FLEX_NEUTRAL), -SOFT_BEND, SOFT_BEND)
map_roll = lambda a: np.clip(GAIN_ROLL * a, -SOFT_ROLL, SOFT_ROLL)
def map_ext(pr):
    """Pressure -> extension (m). Below P_DB (resting contact) the tip stays retracted."""
    return EXT_MIN + (EXT_MAX - EXT_MIN) * np.clip((pr - P_DB) / (P_MAX - P_DB), 0, 1)

# ---------------- controller configs ----------------
V1_BEST = dict(notch=[8.8, 11.2], notch_q=1.5, lpf_order=0, fc=None, deadband_deg=0.0, kp=0.3, kd=1.0)
CONFIGS = {
    # v2a: v1 best for bend/roll, extension through a 2 Hz LPF, no compensation of anything
    "v2a_naive": dict(**V1_BEST, ext_order=2, ext_fc=2.0, ext_kp=0.3, ext_kd=1.0, decouple="none", xtalk_comp=False),
    # v2b: + feed-forward bend->extension decoupling (wire path change d*theta) + pressure->flexion cross-talk removal
    "v2b_decoupled": dict(**V1_BEST, ext_order=2, ext_fc=2.0, ext_kp=0.3, ext_kd=1.0, decouple="measured", xtalk_comp=True),
}
BEST_FILE = os.path.join(HERE, "best_config_v2.json")


def setup(gui):
    cid = p.connect(p.GUI if gui else p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81); p.setTimeStep(DT)
    p.setPhysicsEngineParameter(numSolverIterations=100)
    flags = p.URDF_USE_SELF_COLLISION | p.URDF_USE_SELF_COLLISION_EXCLUDE_PARENT | p.URDF_USE_INERTIA_FROM_FILE
    rid = p.loadURDF(URDF, [0, 0, 0.10], useFixedBase=True, flags=flags)
    for j in (J_ROLL, J_BEND, J_EXT):
        p.setJointMotorControl2(rid, j, p.VELOCITY_CONTROL, force=0)
        # keep PyBullet's velocity clamp high (a low clamp silently absorbs loads on these tiny links, see v1)
        p.changeDynamics(rid, j, jointDamping=JOINT_DAMPING[j], maxJointVelocity=200.0)
    if gui: p.resetDebugVisualizerCamera(0.12, 35, -25, [0.15, 0, 0.10])
    return cid, rid

def limits(rid):
    return {j: dict(lo=p.getJointInfo(rid, j)[8], hi=p.getJointInfo(rid, j)[9], effort=p.getJointInfo(rid, j)[10],
                    vmax=p.getJointInfo(rid, j)[11]) for j in (J_ROLL, J_BEND, J_EXT)}

def ramp(tk, window, r=0.15):
    return float(np.clip(min(tk - window[0], window[1] - tk) / r, 0, 1))


def run(cfg, duration=10.0, gui=False, verbose=True, seed=1):
    cid, rid = setup(gui); lim = limits(rid)
    gid = p.connect(p.DIRECT); ghost = p.loadURDF(URDF, [0, 0, 0.10], useFixedBase=True, physicsClientId=gid)
    n = int(duration / DT); t = np.arange(n) * DT
    s = pinky_signals(t, seed)
    bend_i, roll_i, ext_i = map_bend(s["flex_int"]), map_roll(s["abd_int"]), map_ext(s["pr_int"])   # intent
    fk = dict(notch=cfg["notch"], notch_q=cfg["notch_q"])
    fb = TremorFilter(cfg["lpf_order"], cfg["fc"], cfg["deadband_deg"], DT, s["flex_meas"][0], **fk)
    fr = TremorFilter(cfg["lpf_order"], cfg["fc"], cfg["deadband_deg"], DT, s["abd_meas"][0], **fk)
    fp = TremorFilter(cfg["ext_order"], cfg["ext_fc"], 0.0, DT, s["pr_meas"][0],
                      notch=cfg.get("ext_notch", ()), notch_q=cfg.get("notch_q", 1.5))
    # pressure estimate for cross-talk removal: same low-lag notch pair as the flexion channel, so both stay in phase
    fpx = TremorFilter(0, None, 0.0, DT, s["pr_meas"][0], notch=cfg["notch"], notch_q=cfg["notch_q"])
    for j, q in ((J_BEND, np.deg2rad(bend_i[0])), (J_ROLL, np.deg2rad(roll_i[0])), (J_EXT, ext_i[0])):
        p.resetJointState(rid, j, q)
    K_b = bend_joint_stiffness()

    keys = ("bend_cmd", "roll_cmd", "ext_cmd", "wire_cmd", "bend", "roll", "ext", "tau_bend", "tau_roll", "f_ext",
            "f_motor", "tip_err", "tip_err_c", "tip_defl_c", "load_lat", "load_ax", "tau_couple")
    L = {k: np.zeros(n) for k in keys}; contacts = 0
    bend_meas = np.deg2rad(bend_i[0])
    for k in range(n):
        tk = t[k]
        pr_f = fp(s["pr_meas"][k])
        flex = s["flex_meas"][k] - (CROSSTALK * (fpx(s["pr_meas"][k]) - P_REST) if cfg["xtalk_comp"] else 0.0)
        bc = map_bend(fb(flex))   # filter in pinky space, then map + clamp
        rc = map_roll(fr(s["abd_meas"][k]))
        ec = float(map_ext(pr_f))
        # --- translation motor commands WIRE displacement u. Physics: rod = u + sign*d*theta_actual.
        if cfg["decouple"] == "measured":   ff = COUPLING_SIGN * WIRE_OFFSET * bend_meas       # joint encoder
        elif cfg["decouple"] == "commanded": ff = COUPLING_SIGN * WIRE_OFFSET * np.deg2rad(bc)
        else: ff = 0.0
        u = ec - ff
        rod_target = u + COUPLING_SIGN * WIRE_OFFSET * bend_meas          # what the wire geometrically delivers
        for j, tgt, kp, kd in ((J_BEND, np.deg2rad(bc), cfg["kp"], cfg["kd"]), (J_ROLL, np.deg2rad(rc), cfg["kp"], cfg["kd"]),
                               (J_EXT, rod_target, cfg["ext_kp"], cfg["ext_kd"])):
            p.setJointMotorControl2(rid, j, p.POSITION_CONTROL, targetPosition=tgt, positionGain=kp, velocityGain=kd,
                                    force=lim[j]["effort"], maxVelocity=lim[j]["vmax"])
        # --- loads at the tip
        ls = p.getLinkState(rid, L_TIP, computeForwardKinematics=True)
        tip_pos = ls[0]; axis = np.array(p.getMatrixFromQuaternion(ls[1])).reshape(3, 3)[:, 0]   # rod +X in world
        a_l, a_a = ramp(tk, LOAD_LATERAL["window"]), ramp(tk, LOAD_AXIAL["window"])
        F = np.array([0, 0, LOAD_LATERAL["F"] * a_l]) - LOAD_AXIAL["F"] * a_a * axis
        if a_l > 0 or a_a > 0:
            p.applyExternalForce(rid, L_TIP, F.tolist(), tip_pos, p.WORLD_FRAME)
        # --- push-pull wire force acting across the offset pivot puts a torque on the bend joint (tau = F*d)
        f_prev = L["f_ext"][k - 1] if k else 0.0
        tau_c = f_prev * WIRE_OFFSET * COUPLING_SIGN
        bend_axis_w = np.array(p.getMatrixFromQuaternion(p.getLinkState(rid, J_ROLL)[1])).reshape(3, 3)[:, 1]
        p.applyExternalTorque(rid, J_BEND, (tau_c * bend_axis_w).tolist(), p.WORLD_FRAME)
        p.applyExternalTorque(rid, J_ROLL, (-tau_c * bend_axis_w).tolist(), p.WORLD_FRAME)
        p.stepSimulation()
        if gui: time.sleep(DT)

        sb, sr, se = (p.getJointState(rid, j) for j in (J_BEND, J_ROLL, J_EXT))
        bend_meas = sb[0]
        L["bend_cmd"][k], L["roll_cmd"][k], L["ext_cmd"][k], L["wire_cmd"][k] = bc, rc, ec, u
        L["bend"][k], L["roll"][k], L["ext"][k] = np.rad2deg(sb[0]), np.rad2deg(sr[0]), se[0]
        L["tau_bend"][k], L["tau_roll"][k], L["f_ext"][k] = sb[3], sr[3], se[3]
        L["f_motor"][k] = abs(se[3]) * np.exp(MU_SHEATH * abs(sb[0])) + F0_SHEATH
        L["load_lat"][k], L["load_ax"][k], L["tau_couple"][k] = a_l, a_a, tau_c
        if k % 10 == 0:
            contacts += len(p.getContactPoints(rid, rid))
            def ghost_tip(r, b, e):
                p.resetJointState(ghost, J_ROLL, r, physicsClientId=gid); p.resetJointState(ghost, J_BEND, b, physicsClientId=gid)
                p.resetJointState(ghost, J_EXT, e, physicsClientId=gid)
                return np.array(p.getLinkState(ghost, L_TIP, computeForwardKinematics=True, physicsClientId=gid)[0])
            ideal = ghost_tip(np.deg2rad(roll_i[k]), np.deg2rad(bend_i[k]), ext_i[k])
            rigid = np.array(p.getLinkState(rid, L_TIP, computeForwardKinematics=True)[0])
            # add transmission compliance the rigid servo model leaves out: cable loop (bend), wire+sheath (extension)
            b_c, e_c = sb[0] - sb[3] / K_b, se[0] - se[3] / K_WIRE
            comp = ghost_tip(sr[0], b_c, e_c)
            cmd = ghost_tip(np.deg2rad(rc), np.deg2rad(bc), ec)
            L["tip_err"][k] = np.linalg.norm(rigid - ideal) * 1e3
            L["tip_err_c"][k] = np.linalg.norm(comp - ideal) * 1e3
            L["tip_defl_c"][k] = np.linalg.norm(comp - cmd) * 1e3
        if verbose and k % 1000 == 0:
            print(f"t={tk:4.1f}s bend {bc:6.2f}/{L['bend'][k]:6.2f} deg roll {rc:6.2f}/{L['roll'][k]:6.2f} "
                  f"ext {ec*1e3:5.2f}/{se[0]*1e3:5.2f} mm | tau_b {sb[3]*1e3:6.2f} mN*m F_ext {se[3]:5.2f} N")
    p.disconnect(gid); p.disconnect(cid)
    s.update(t=t, bend_i=bend_i, roll_i=roll_i, ext_i=ext_i,
             bend_raw=map_bend(s["flex_meas"]), roll_raw=map_roll(s["abd_meas"]), ext_raw=map_ext(s["pr_meas"]))
    return evaluate(s, L, lim, contacts, K_b), s, L


def evaluate(s, L, lim, contacts, K_b):
    fs, skip = 1 / DT, int(0.5 / DT); m = {}
    for name, ideal, raw, j, unit in (("bend", s["bend_i"], s["bend_raw"], J_BEND, 1), ("roll", s["roll_i"], s["roll_raw"], J_ROLL, 1),
                                      ("ext", s["ext_i"] * 1e3, s["ext_raw"] * 1e3, J_EXT, 1)):
        act = L[name] * (1e3 if name == "ext" else 1); cmd = L[f"{name}_cmd"] * (1e3 if name == "ext" else 1)
        e, es = (act - ideal)[skip:], (act - cmd)[skip:]
        eff = L["tau_bend"] if name == "bend" else L["tau_roll"] if name == "roll" else L["f_ext"]
        lo, hi = lim[j]["lo"], lim[j]["hi"]
        q = np.deg2rad(L[name]) if name != "ext" else L[name]
        tol = np.deg2rad(0.5) if name != "ext" else 0.0002
        m[name] = dict(rms_err=float(np.sqrt(np.mean(e**2))), max_err=float(np.max(np.abs(e))),
                       servo_rms=float(np.sqrt(np.mean(es**2))),
                       tremor_atten_dB=float(20 * np.log10(band_rms(raw[skip:], fs) / max(band_rms(act[skip:], fs), 1e-12))),
                       peak_effort=float(np.max(np.abs(eff))), effort_limit=lim[j]["effort"],
                       saturated_pct=float(100 * np.mean(np.abs(eff) >= 0.999 * lim[j]["effort"])),
                       limit_hits=int(np.sum((q <= lo + tol) | (q >= hi - tol))), unit="deg" if name != "ext" else "mm")
    sel = slice(skip, None, 10)
    m["tip_err_rms_mm"] = float(np.sqrt(np.mean(L["tip_err"][sel] ** 2))); m["tip_err_max_mm"] = float(L["tip_err"][sel].max())
    m["tip_err_compliant_rms_mm"] = float(np.sqrt(np.mean(L["tip_err_c"][sel] ** 2)))
    m["tip_err_compliant_max_mm"] = float(L["tip_err_c"][sel].max())
    lat, ax = L["load_lat"] > 0.99, L["load_ax"] > 0.99
    d10 = np.zeros_like(lat); d10[::10] = True
    m["under_lateral_0.5N"] = dict(tip_defl_compliant_max_mm=float(L["tip_defl_c"][lat & d10].max()),
                                   bend_servo_err_max_deg=float(np.max(np.abs(L["bend"] - L["bend_cmd"])[lat])),
                                   peak_tau_bend_mNm=float(np.max(np.abs(L["tau_bend"][lat])) * 1e3))
    m["under_axial_0.5N"] = dict(tip_defl_compliant_max_mm=float(L["tip_defl_c"][ax & d10].max()),
                                 ext_servo_err_max_mm=float(np.max(np.abs(L["ext"] - L["ext_cmd"])[ax]) * 1e3),
                                 peak_rod_force_N=float(np.max(np.abs(L["f_ext"][ax]))),
                                 ext_during_mm=float(np.mean(L["ext"][ax]) * 1e3))
    m["actuators"] = dict(translation_motor_peak_N=float(L["f_motor"].max()), rod_force_peak_N=float(np.max(np.abs(L["f_ext"]))),
                          wire_to_bend_torque_peak_mNm=float(np.max(np.abs(L["tau_couple"])) * 1e3),
                          rotation_drum_torque_peak_mNm=float(np.max(np.abs(L["tau_bend"])) / PULLEY_R * DRUM_R * 1e3),
                          extension_speed_peak_mm_s=float(np.max(np.abs(np.diff(L["ext"]))) / DT * 1e3))
    t_net = float(np.max(np.abs(L["tau_bend"]))) / PULLEY_R
    m["tendon"] = dict(peak_net_tension_N=t_net, tensioner=TENSIONER, spring_preload_N=SPRING_PRELOAD,
                       slack_margin_N=SPRING_PRELOAD - t_net / 2,
                       peak_strand_tension_N=SPRING_PRELOAD + t_net / 2,
                       joint_stiffness_lock_mNm_per_deg=bend_joint_stiffness("lock") * 1e3 * np.pi / 180,
                       joint_stiffness_live_spring_mNm_per_deg=bend_joint_stiffness("spring") * 1e3 * np.pi / 180,
                       compliance_err_lock_deg=float(np.rad2deg(np.max(np.abs(L["tau_bend"])) / bend_joint_stiffness("lock"))),
                       compliance_err_live_spring_deg=float(np.rad2deg(np.max(np.abs(L["tau_bend"])) / bend_joint_stiffness("spring"))),
                       wire_stiffness_N_per_mm=K_WIRE / 1e3,
                       coupling_mm_per_deg=WIRE_OFFSET * np.pi / 180 * 1e3,
                       coupling_full_bend_mm=WIRE_OFFSET * np.pi / 4 * 1e3)
    m["self_contact_points"] = contacts
    m["score"] = m["tip_err_rms_mm"]   # optimise the end-effector: tip RMS error vs intent (rigid model)
    return m


def collision_sweep():
    """Self-collision over the full roll x bend x extension range (all non-adjacent link pairs)."""
    cid, rid = setup(False); hits = 0; mind = {}
    pairs = {"rod-handle": (J_EXT, -1), "rod-neck": (J_EXT, J_ROLL), "tiplink-handle": (J_BEND, -1)}
    for r in np.deg2rad([-90, -45, 0, 45, 90]):
        for b in np.deg2rad(np.linspace(-45, 45, 9)):
            for e in np.linspace(0, 0.009, 4):
                for j, q in ((J_ROLL, r), (J_BEND, b), (J_EXT, e)): p.resetJointState(rid, j, q)
                p.performCollisionDetection(); hits += len(p.getContactPoints(rid, rid))
                for nm, (a, c) in pairs.items():
                    cp = p.getClosestPoints(rid, rid, 0.05, linkIndexA=a, linkIndexB=c)
                    if cp: mind[nm] = min(mind.get(nm, 1e9), min(x[8] for x in cp) * 1e3)
    p.disconnect(cid)
    return dict(poses=5 * 9 * 4, contact_points=hits, min_clearance_mm=mind)


def feasible(m):
    return (min(m["bend"]["tremor_atten_dB"], m["roll"]["tremor_atten_dB"], m["ext"]["tremor_atten_dB"]) >= 20
            and all(m[j]["saturated_pct"] == 0 and m[j]["limit_hits"] == 0 for j in ("bend", "roll", "ext")))

def summarize(name, m):
    b, r, e = m["bend"], m["roll"], m["ext"]
    return (f"{name:14s} bend {b['rms_err']:.2f}/{b['max_err']:.2f} deg | roll {r['rms_err']:.2f}/{r['max_err']:.2f} deg | "
            f"ext {e['rms_err']:.3f}/{e['max_err']:.3f} mm | tip {m['tip_err_rms_mm']:.3f}/{m['tip_err_max_mm']:.3f} mm "
            f"(compliant {m['tip_err_compliant_rms_mm']:.3f}/{m['tip_err_compliant_max_mm']:.3f}) | tremor dB {b['tremor_atten_dB']:.0f}/"
            f"{r['tremor_atten_dB']:.0f}/{e['tremor_atten_dB']:.0f} | tau_b {b['peak_effort']*1e3:.1f} mN*m F_rod {e['peak_effort']:.2f} N | "
            f"lim {b['limit_hits']+r['limit_hits']+e['limit_hits']} sat {b['saturated_pct']+r['saturated_pct']+e['saturated_pct']:.1f}% | contacts {m['self_contact_points']}")


def optimize():
    res = {}
    print("=== iterations ===")
    for nm, cfg in CONFIGS.items():
        m, _, _ = run(cfg, verbose=False); res[nm] = (cfg, m); print(summarize(nm, m), "" if feasible(m) else " <- INFEASIBLE")
    best = min(((k, v) for k, v in res.items() if feasible(v[1])), key=lambda kv: kv[1][1]["score"], default=("v2b_decoupled", res["v2b_decoupled"]))
    ext_filters = [(1, 1.5, []), (2, 1.5, []), (2, 3.0, []), (2, 5.0, []),          # low-pass only
                   (0, None, [8.8, 11.2]), (1, 6.0, [8.8, 11.2]), (2, 8.0, [8.8, 11.2])]  # notch (+ light LPF)
    grid = [dict(V1_BEST, kp=kp, ext_order=o, ext_fc=fc, ext_notch=en, ext_kp=ekp, ext_kd=1.0, decouple=dc, xtalk_comp=True)
            for kp in (0.3, 1.0) for o, fc, en in ext_filters for ekp in (0.1, 0.3, 1.0) for dc in ("measured", "commanded")]
    print(f"=== v2c grid: {len(grid)} configs ===")
    for cfg in grid:
        m, _, _ = run(cfg, verbose=False)
        if feasible(m) and m["score"] < best[1][1]["score"]: best = ("v2c_grid", (cfg, m))
    res["v2c_best"] = best[1]; print("best:", best[1][0]); print(summarize("v2c_best", best[1][1]))
    json.dump(best[1][0], open(BEST_FILE, "w"), indent=2)
    json.dump({k: dict(config=v[0], metrics=v[1]) for k, v in res.items()}, open(os.path.join(HERE, "iterations_v2.json"), "w"), indent=2, default=float)


def plot(s, L, m, path, title):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    t = s["t"]; fig, ax = plt.subplots(6, 1, figsize=(12, 18), sharex=True)
    def shade(a):
        a.axvspan(*LOAD_LATERAL["window"], color="tab:red", alpha=0.08); a.axvspan(*LOAD_AXIAL["window"], color="tab:purple", alpha=0.08)
    ax[0].plot(t, s["flex_meas"], lw=0.5, color="0.6", label="pinky flexion measured (tremor + pressure cross-talk)")
    ax[0].plot(t, s["flex_int"], color="k", lw=1.1, label="pinky flexion intended")
    a0b = ax[0].twinx(); a0b.plot(t, s["pr_meas"], lw=0.5, color="tab:purple", alpha=0.6); a0b.plot(t, s["pr_int"], color="tab:purple", lw=1.1)
    a0b.set_ylabel("pinky pad pressure [N]", color="tab:purple"); ax[0].set_ylabel("flexion [deg]"); ax[0].legend(loc="upper left", fontsize=8)
    for i, (nm, c) in enumerate((("bend", "tab:blue"), ("roll", "tab:green")), 1):
        ax[i].plot(t, s[f"{nm}_raw"], lw=0.5, color="0.7", label="raw mapped target")
        ax[i].plot(t, L[f"{nm}_cmd"], color="tab:orange", lw=1.1, label="filtered target")
        ax[i].plot(t, L[nm], ls="--", color=c, label=f"actual neck_{nm}"); ax[i].set_ylabel(f"{nm} [deg]"); ax[i].legend(loc="upper right", fontsize=8); shade(ax[i])
    ax[3].plot(t, s["ext_raw"] * 1e3, lw=0.5, color="0.7", label="raw mapped target")
    ax[3].plot(t, L["ext_cmd"] * 1e3, color="tab:orange", label="filtered target")
    ax[3].plot(t, L["wire_cmd"] * 1e3, color="tab:brown", lw=0.8, label="wire command (after bend decoupling)")
    ax[3].plot(t, L["ext"] * 1e3, ls="--", color="tab:blue", label="actual tip_extend"); ax[3].set_ylabel("extension [mm]"); ax[3].legend(loc="upper left", fontsize=8); shade(ax[3])
    ax[4].plot(t, L["bend"] - s["bend_i"], lw=0.7, label=f"bend err (RMS {m['bend']['rms_err']:.2f} deg)")
    ax[4].plot(t, L["roll"] - s["roll_i"], lw=0.7, label=f"roll err (RMS {m['roll']['rms_err']:.2f} deg)")
    ax[4].plot(t, (L["ext"] - s["ext_i"]) * 1e3 * 10, lw=0.7, label=f"ext err x10 [0.1 mm] (RMS {m['ext']['rms_err']:.3f} mm)")
    a4b = ax[4].twinx(); a4b.plot(t[::10], L["tip_err"][::10], color="tab:red", lw=0.8, label="tip err rigid [mm]")
    a4b.plot(t[::10], L["tip_err_c"][::10], color="darkred", lw=0.8, ls=":", label="tip err incl. cable/wire compliance [mm]")
    a4b.set_ylabel("tip error [mm]", color="tab:red"); ax[4].set_ylabel("joint error"); ax[4].legend(loc="upper left", fontsize=8); a4b.legend(loc="upper right", fontsize=8); shade(ax[4])
    ax[5].plot(t, L["tau_bend"] * 1e3, lw=0.8, label="bend torque [mN*m]"); ax[5].plot(t, L["tau_roll"] * 1e3, lw=0.8, label="roll torque [mN*m]")
    ax[5].plot(t, L["f_ext"], lw=0.8, label="rod force [N]"); ax[5].plot(t, L["f_motor"], lw=0.8, label="translation motor force incl. sheath friction [N]")
    ax[5].set_xlabel("time [s]  (red: 0.5 N lateral load, purple: 0.5 N axial load)"); ax[5].legend(loc="upper left", fontsize=8); shade(ax[5])
    fig.suptitle(title, fontsize=9); fig.tight_layout(); fig.savefig(path, dpi=100); plt.close(fig)


def render_frames():
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    poses = [(0, 0, 0), (0, 0, 9), (0, 30, 0), (0, 30, 9), (45, -20, 4.5), (-60, 40, 9)]
    cid, rid = setup(False); out = []
    for r, b, e in poses:
        for j, q in ((J_ROLL, np.deg2rad(r)), (J_BEND, np.deg2rad(b)), (J_EXT, e / 1e3)): p.resetJointState(rid, j, q)
        view = p.computeViewMatrixFromYawPitchRoll([0.13, 0, 0.095], 0.10, 30, -20, 0, 2)
        proj = p.computeProjectionMatrixFOV(45, 4 / 3, 0.005, 1.0)
        w, h, rgb, _, _ = p.getCameraImage(800, 600, view, proj, renderer=p.ER_TINY_RENDERER, lightDirection=[1, 1, 2], shadow=0)
        img = np.reshape(rgb, (h, w, 4))[:, :, :3]; fn = os.path.join(HERE, f"v2_frame_roll{r:+d}_bend{b:+d}_ext{e:g}mm.png")
        plt.imsave(fn, img); out.append((fn, img, r, b, e))
    p.disconnect(cid)
    fig, ax = plt.subplots(3, 2, figsize=(12, 13))
    for a, (fn, img, r, b, e) in zip(ax.flat, out):
        a.imshow(img); a.set_title(f"roll {r:+d} deg, bend {b:+d} deg, extension {e:g} mm"); a.axis("off")
    fig.tight_layout(); fn = os.path.join(HERE, "v2_frames_montage.png"); fig.savefig(fn, dpi=85); plt.close(fig)
    return [o[0] for o in out] + [fn]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--direct", action="store_true"); ap.add_argument("--optimize", action="store_true")
    ap.add_argument("--config", default="best"); ap.add_argument("--duration", type=float, default=10.0); a = ap.parse_args()
    if a.optimize: optimize()
    if a.config == "best" and os.path.exists(BEST_FILE): cfg, name = json.load(open(BEST_FILE)), "best"
    else: name = a.config if a.config in CONFIGS else "v2b_decoupled"; cfg = CONFIGS[name]
    print(f"\nRunning {name}: {cfg}")
    m, s, L = run(cfg, duration=a.duration, gui=not a.direct)
    m["collision_sweep"] = collision_sweep()
    print("\n" + summarize(name, m)); print(json.dumps(m, indent=1, default=float))
    json.dump(dict(config=cfg, metrics=m), open(os.path.join(HERE, "metrics_best_v2.json"), "w"), indent=2, default=float)
    plot(s, L, m, os.path.join(HERE, "v2_neck_tracking.png"), f"v2 pinky-cued neck + tip extension ({name}: {cfg})")
    print("frames:", render_frames())

if __name__ == "__main__":
    main()
