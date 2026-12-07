#!/usr/bin/env python3
"""
v4 concept sim: cutting-capable neck (enamel bevelling / caries excavation loads).

Joint indices (dental_instrument_v4.urdf; base = handle fixed in the hand):
  0 neck_roll   REVOLUTE X, +/-90 deg. TORQUE_CONTROL through a simulated drive: motor (40 Hz loop) -> 0.3 deg gear play
                -> gear/torque-tube stiffness -> joint; roll encoder closes an integral loop; optional brake.
  1 neck_bend   REVOLUTE Y, +/-45 deg (+ = down). Motor -> 0.8 deg gearhead play -> 0.6 mm 7x19 cable loop on a
                3.5 mm pulley (slack-aware, locked preload) -> joint; joint encoder loop (fix G); optional brake.
  2 tip_extend  PRISMATIC along the 25-deg tip axis, 0 = parked flush, 5 mm working. Self-locking 0.5 mm-lead screw
                carriage -> power-held coupling (9 N wire-force breakaway = ~6.2 N tip push at 5 mm) -> push-pull wire -> rod;
                return spring + eddy damper; one-way pull shoulder lets the powered carriage drag the rod home.
  3 tip_point   FIXED at the rod end.
Hold modes compared: "servo" (encoders correct cable/gear deflection) vs "brake" (bend+roll brakes engage after the
pinky command stays inside +-0.5 deg for 0.1 s; release at 0.25 deg command change in free air, 1.5 deg while the
shank senses contact; drives only move the joint when released). Tip force is read by a strain-gauge shank sensor for the trips.

  python dental_neck_sim_v4.py [--optimize]
"""
import argparse, json, os
import numpy as np
import pybullet as p
import pybullet_data
import dental_neck_sim_v2 as v2
from dental_neck_sim import TremorFilter
from weak_link_study import transmission_torque

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, "dental_instrument_v4.urdf")
J_ROLL, J_BEND, J_EXT, L_TIP = 0, 1, 2, 3
DT, SUP = 5e-5, 20                                  # 20 kHz physics (stiff brakes on ~1e-7 kg*m^2 links), 1 kHz supervisor
BEST2 = json.load(open(os.path.join(HERE, "best_config_v2.json")))
EXT_FULL, SLEEVE_L, ROD_D, E_ST = 0.005, 0.014, 0.0016, 200e9
SLV_RO, SLV_RI, SHANK_L = 0.0012, 0.000825, 0.005
I_ROD = np.pi * ROD_D ** 4 / 64; I_SLV = np.pi * ((2 * SLV_RO) ** 4 - (2 * SLV_RI) ** 4) / 64
GUIDE_CLEARANCE = 10e-6
M_ROD = 7900 * np.pi * (ROD_D / 2) ** 2 * 0.014

def rope(d):
    """7x19 stainless wire rope estimate: effective modulus 70 GPa on 60 % metallic area; breaking load ~
    1800 MPa x metallic area x 0.85 stranding efficiency (ESTIMATE, check the supplier datasheet)."""
    A = 0.60 * np.pi * (d / 2) ** 2
    return 70e9 * A / 0.140, 1800e6 * A * 0.85

P0 = dict(
    mode="brake",
    # bend drive
    cable_d=0.60e-3, pulley_r=3.5e-3, preload=22.0, bend_tau=0.150, bend_bl=0.8, ki=60.0, kpc=0.5, motor_bw=40.0,
    # roll drive (gear + torque tube, estimate)
    roll_K=3.0, roll_bl=0.3, roll_tau=0.150,
    # brakes (spring-applied friction/tooth brake at each pivot, ESTIMATE)
    lock_K=15.0, lock_tau=0.20, lock_band_deg=0.5, contact_on=0.5, contact_off=0.3, lock_after=0.10, lock_release_deg=1.5, lock_release_free_deg=0.25,
    # extension
    v_screw=0.10, F_couple=9.0, shoulder_gap=0.0003, Kw=1 / (1 / (200e9 * np.pi * (0.6e-3 / 2) ** 2 / 0.150) + 1 / 40e3),
    spring_F0=2.0, spring_k=100.0, c_damp=20.0, mu_sleeve=0.15,
    # supervisor
    p_release=0.40, p_rate=-25.0, p_arm=0.60, side_trip=6.0, axial_trip=5.0, spike_dF=3.0, spike_win=0.020, watchdog=0.020,
    park_tol=0.0002, f_noise=0.05,
)
BEST_FILE = os.path.join(HERE, "best_config_v4.json")
map_ext = lambda pr: EXT_FULL * np.clip((pr - v2.P_DB) / (v2.P_MAX - v2.P_DB), 0, 1)


class Drive:
    """Motor (joint-equivalent angle th_m, first-order loop + rate cap) -> dead zone -> spring K -> joint.
    Encoder outer integral loop. Brake: when engaged, the joint is held by a stiff spring to the lock angle
    (slips above lock_tau) and the motor holds still."""
    def __init__(s, th0, K, k1r2, preload, r, bl_deg, tau_max, P, I, seed):
        s.th_m = s.th_m_prev = th0; s.integ = 0.0; s.K, s.k1r2, s.pre, s.r = K, k1r2, preload, r
        s.bl = np.deg2rad(bl_deg); s.tau_max = tau_max; s.P = P; s.c = 0.4 * np.sqrt(K * I); s.cl = 0.4 * np.sqrt(P["lock_K"] * I)
        s.rng = np.random.default_rng(seed); s.locked = False; s.th_lock = th0; s.steady_t = 0.0; s.tau = 0.0; s.rate = th0; s.cmd_prev = th0; s.cmd_lock = th0
    def enc(s, th):
        e = th + np.deg2rad(0.1) * np.sin(2 * th + 0.7) + np.deg2rad(0.02) * s.rng.normal()
        return np.round(e / (2 * np.pi / 16384)) * (2 * np.pi / 16384)
    def step(s, cmd, th, dth, powered, allow_lock, cmd_rate, contact=True):
        P = s.P
        # brake logic (spring-applied: engaged when unpowered)
        if not powered: s.locked = True
        elif allow_lock:
            # steadiness window on a 50 ms low-passed command: lock after lock_after s inside +-lock_band;
            # release when the command leaves the lock-time value by lock_release_deg (hysteresis)
            s.rate += (cmd - s.rate) * (DT / 0.05)
            if abs(s.rate - s.cmd_prev) < np.deg2rad(P["lock_band_deg"]): s.steady_t += DT
            else: s.steady_t = 0.0; s.cmd_prev = s.rate
            if not s.locked and s.steady_t > P["lock_after"]: s.locked, s.th_lock, s.cmd_lock = True, th, s.rate
            rel = P["lock_release_deg"] if contact else P["lock_release_free_deg"]
            if s.locked and abs(s.rate - s.cmd_lock) > np.deg2rad(rel): s.locked = False; s.integ = 0.0; s.th_m = th; s.steady_t = 0.0; s.cmd_prev = s.rate
        else:
            if s.locked: s.integ = 0.0; s.th_m = th
            s.locked = False
            s.rate += (cmd - s.rate) * (DT / 0.05)
            if abs(s.rate - s.cmd_prev) < np.deg2rad(P["lock_band_deg"]): s.steady_t += DT
            else: s.steady_t = 0.0; s.cmd_prev = s.rate
        if s.locked:
            tau = P["lock_K"] * (s.th_lock - th) - s.cl * dth
            if abs(tau) > P["lock_tau"]: s.th_lock = th + np.sign(s.th_lock - th) * P["lock_tau"] / P["lock_K"]; tau = np.sign(tau) * P["lock_tau"]
            s.th_m_prev = s.th_m; s.tau = tau; return tau
        e = s.enc(th); s.integ += P["ki"] * (cmd - e) * DT; tgt = cmd + s.integ + P["kpc"] * (cmd - e)
        if powered: s.th_m += np.clip((tgt - s.th_m) * 2 * np.pi * P["motor_bw"] * DT, -3.0 * DT, 3.0 * DT)
        dm = (s.th_m - s.th_m_prev) / DT; s.th_m_prev = s.th_m
        tau = transmission_torque(s.th_m - th, dm - dth, s.K, s.k1r2, s.pre, s.r, s.bl, s.c)
        s.tau = float(np.clip(tau, -s.tau_max, s.tau_max)); return s.tau


def setup():
    cid = p.connect(p.DIRECT); p.setAdditionalSearchPath(pybullet_data.getDataPath()); p.setGravity(0, 0, -9.81)
    p.setTimeStep(DT); p.setPhysicsEngineParameter(numSolverIterations=30)
    flags = p.URDF_USE_SELF_COLLISION | p.URDF_USE_SELF_COLLISION_EXCLUDE_PARENT | p.URDF_USE_INERTIA_FROM_FILE
    rid = p.loadURDF(URDF, [0, 0, 0.10], useFixedBase=True, flags=flags)
    for j, c in ((J_ROLL, 5e-6), (J_BEND, 5e-6), (J_EXT, 0.0)):
        p.setJointMotorControl2(rid, j, p.VELOCITY_CONTROL, force=0); p.changeDynamics(rid, j, jointDamping=c, maxJointVelocity=500.0)
    return cid, rid

smooth = v2.smoothstep
def tremor(t, rng, a):
    x = sum(np.sin(2 * np.pi * f * t + rng.uniform(0, 6.3)) for f in rng.uniform(8, 12, 6))
    return a * x * (1 + 0.3 * np.sin(2 * np.pi * 0.4 * t)) / np.sqrt(3)

def stroke(t, t0, F, rise=0.08, hold=0.25):
    """one cutting stroke: ramp up, hold, ramp down (ESTIMATED profile)."""
    return F * (smooth(t, t0, rise) - smooth(t, t0 + rise + hold, rise))

W_SIDE, W_AX = 4.0, 3.0     # working loads (N): see README_v4 for the sources/estimates
def scenario_main(seed=5):
    t = np.arange(int(10.0 / DT)) * DT; rng = np.random.default_rng(seed)
    hold = smooth(t, 2.1, 0.4) * (1 - smooth(t, 6.7, 0.4))
    flex = (10 + 15 * np.sin(2 * np.pi * 0.25 * t) + 5 * np.sin(2 * np.pi * 0.6 * t + 1)) * (1 - hold) + (10 + 20 / v2.GAIN_BEND) * hold
    abd = 12 * np.sin(2 * np.pi * 0.15 * t + 0.5) * (1 - hold) + (30 / v2.GAIN_ROLL) * hold
    pr = 0.3 + 1.2 * smooth(t, 0.6, 0.5) + 1.5 * smooth(t, 1.8, 0.4) - 1.0 * smooth(t, 7.0, 0.4) - 1.7 * smooth(t, 8.3, 0.08) + 1.0 * smooth(t, 9.0, 0.4)
    side_z = sum(stroke(t, t0, W_SIDE) for t0 in (2.8, 3.4))                  # vertical scrape (bend plane)
    side_y = sum(stroke(t, t0, W_SIDE) for t0 in (4.0, 4.6))                  # lateral scrape (loads roll)
    axial = sum(stroke(t, t0, W_AX) for t0 in (5.2, 5.8))                     # push stroke along the tip
    return dict(t=t, flex=flex, abd=abd, pr=pr, Fz=side_z, Fy=side_y, Fax=axial, valid=np.ones_like(t, bool),
                power=np.ones_like(t, bool), rng=rng, name="main")

def scenario_retract(kind, seed=9, side=0.0):
    t = np.arange(int(1.2 / DT)) * DT; rng = np.random.default_rng(seed); te = 0.6
    z = 0 * t; flex = z + 10 + 20 / v2.GAIN_BEND; abd = z + 30 / v2.GAIN_ROLL; pr = z + 3.0
    Fz = z + side; Fy = z.copy(); Fax = z.copy(); valid = np.ones_like(t, bool); power = np.ones_like(t, bool)
    if kind == "release": pr = 3.0 - 2.75 * smooth(t, te, 0.05)
    elif kind == "side_trip": Fz = Fz + 8.0 * np.clip((t - te) / 0.4, 0, 1)
    elif kind in ("axial_trip", "axial_breakaway"): Fax = 8.0 * np.clip((t - te) / 0.4, 0, 1)
    elif kind == "spike": Fz = Fz + np.where(t >= te, 4.0, 0.0)
    elif kind == "signal_loss": valid = t < te
    elif kind == "power_loss": power = t < te
    return dict(t=t, flex=flex, abd=abd, pr=pr, Fz=Fz, Fy=Fy, Fax=Fax, valid=valid, power=power, rng=rng, name=kind, t_event=te,
                init_ext=EXT_FULL, no_axial_trip=(kind == "axial_breakaway"))


def run(scn, P=P0, rec_every=40):
    cid, rid = setup(); gid = p.connect(p.DIRECT); ghost = p.loadURDF(URDF, [0, 0, 0.10], useFixedBase=True, physicsClientId=gid)
    t = scn["t"]; n = t.size; rng = scn["rng"]
    pr_m = scn["pr"] + tremor(t, rng, 0.06) + rng.normal(0, 0.01, n)
    fl_m = scn["flex"] + v2.CROSSTALK * (scn["pr"] - v2.P_REST) + tremor(t, rng, 0.8) + rng.normal(0, 0.05, n)
    ab_m = scn["abd"] + tremor(t, rng, 0.5) + rng.normal(0, 0.05, n)
    nf = dict(notch=BEST2["notch"], notch_q=BEST2["notch_q"])
    fb, fr, fp, fpx = (TremorFilter(0, None, 0, DT, x0, **nf) for x0 in (fl_m[0], ab_m[0], pr_m[0], pr_m[0]))
    bend_i, roll_i = np.deg2rad(v2.map_bend(scn["flex"])), np.deg2rad(v2.map_roll(scn["abd"]))
    ext_i = np.where(scn["pr"] > P["p_release"], map_ext(scn["pr"]), 0.0)
    q0 = scn.get("init_ext", float(ext_i[0]))
    for j, q in ((J_ROLL, roll_i[0]), (J_BEND, bend_i[0]), (J_EXT, q0)): p.resetJointState(rid, j, q)
    M = p.calculateMassMatrix(rid, [roll_i[0], bend_i[0], q0])
    k, _ = rope(P["cable_d"]); r = P["pulley_r"]
    bend = Drive(bend_i[0], 2 * k * r * r, k * r * r, P["preload"], r, P["bend_bl"], P["bend_tau"], P, M[1][1], 7)
    roll = Drive(roll_i[0], P["roll_K"], None, 0, 1, P["roll_bl"], P["roll_tau"], P, M[0][0], 8)
    allow_lock = P["mode"] == "brake"; contact = False     # brakes only when the tip is loaded (shank force, hysteresis)
    # extension: carriage x_c (self-locking screw: follows its target, never back-driven), coupling, rod q
    spring = lambda q: P["spring_F0"] + P["spring_k"] * max(q, 0.0)
    x_c = q0 - v2.COUPLING_SIGN * v2.WIRE_OFFSET * bend_i[0] + spring(q0) / P["Kw"]; coupled = True; q, dq = q0, 0.0
    x_off = 0.0     # coupling reference, re-zeroed each time the carriage re-engages the rod
    state = "PARKED" if scn["pr"][0] < P["p_release"] else "TRACK"; armed_low = state == "PARKED"; reason = "release" if armed_low else ""
    if state == "PARKED": coupled = False
    t_trig = -1.0 if armed_low else None; last_valid = 0.0; s_fl, s_ab, s_pr = fl_m[0], ab_m[0], pr_m[0]
    p_sup = p_sup_prev = pr_m[0]; Fh = []; held = (bend_i[0], roll_i[0]); bc_prev, rc_prev = bend_i[0], roll_i[0]
    F_sens = np.zeros(3); events = []; peaks = dict(tau_b=0.0, tau_r=0.0, F_w=0.0, F_c=0.0, F_side=0.0)
    rec = {k_: [] for k_ in ("t", "state", "q", "bend", "roll", "bend_cmd", "roll_cmd", "tip_err", "tau_b", "tau_r", "F_w", "pr",
                             "Fz", "Fy", "Fax", "locked", "ext_i", "bend_i", "roll_i", "v_rod", "coupled")}
    th = (bend_i[0], 0.0); tr = (roll_i[0], 0.0)
    ls = p.getLinkState(rid, L_TIP, computeForwardKinematics=True)
    for kk in range(n):
        tk = t[kk]; powered = bool(scn["power"][kk])
        if scn["valid"][kk]: s_fl, s_ab, s_pr, last_valid = fl_m[kk], ab_m[kk], pr_m[kk], tk
        pf = fp(s_pr); bc = np.deg2rad(v2.map_bend(fb(s_fl) - v2.CROSSTALK * (fpx(s_pr) - v2.P_REST))); rc = np.deg2rad(v2.map_roll(fr(s_ab)))
        p_sup += (s_pr - p_sup) * (DT / 0.003)
        # ---------------- tip load (world) ----------------
        axis = np.array(p.getMatrixFromQuaternion(ls[1])).reshape(3, 3)[:, 0]
        Fw = np.array([0, scn["Fy"][kk], scn["Fz"][kk]]) - scn["Fax"][kk] * axis
        Fpar = np.dot(Fw, axis); Fperp = np.linalg.norm(Fw - axis * Fpar)
        # ---------------- supervisor @ 1 kHz (strain-gauge shank force sensor) ----------------
        if kk % SUP == 0 and powered:
            F_sens = Fw + rng.normal(0, P["f_noise"], 3); side_s = np.linalg.norm(F_sens - axis * np.dot(F_sens, axis)); ax_s = -np.dot(F_sens, axis)
            dpdt = (p_sup - p_sup_prev) / 1e-3; p_sup_prev = p_sup
            fn = np.linalg.norm(F_sens); contact = fn > P["contact_on"] or (contact and fn > P["contact_off"])
            Fh.append(np.linalg.norm(F_sens)); Fh = Fh[-int(P["spike_win"] / 1e-3) - 1:]
            trig = None
            if state == "TRACK":
                if tk - last_valid > P["watchdog"]: trig = "signal_loss"
                elif side_s > P["side_trip"]: trig = "side_overforce"
                elif ax_s > P["axial_trip"] and not scn.get("no_axial_trip"): trig = "axial_overforce"
                elif len(Fh) > 2 and Fh[-1] - min(Fh) > P["spike_dF"]: trig = "force_spike"
                elif p_sup < P["p_release"] or (dpdt < P["p_rate"] and p_sup < 1.5): trig = "release"
                if trig:
                    state, reason, t_trig, armed_low = "RETRACT", trig, tk, False; coupled = False
                    held = (th[0], tr[0]); events.append(dict(t=tk, trigger=trig))
            else:
                if state == "RETRACT" and q < P["park_tol"]: state = "PARKED"; events.append(dict(t=tk, parked=True, reason=reason))
                if p_sup < P["p_release"]: armed_low = True
                x_park = -v2.COUPLING_SIGN * v2.WIRE_OFFSET * th[0] - x_off - P["shoulder_gap"] - 1e-4
                if state == "PARKED" and armed_low and pf > P["p_arm"] and tk - last_valid < P["watchdog"] and tk - t_trig > 0.3 and abs(x_c - x_park) < 2e-4:
                    state, reason = "TRACK", ""; coupled = True; events.append(dict(t=tk, rearmed=True))
                    x_off = q - (x_c + v2.COUPLING_SIGN * v2.WIRE_OFFSET * th[0])   # engage with zero wire load
        if not powered and state != "UNPOWERED":
            state, reason, t_trig, coupled = "UNPOWERED", "power_loss", tk, False; events.append(dict(t=tk, trigger="power_loss"))
        if state == "UNPOWERED" and q < P["park_tol"] and not any(e.get("parked") for e in events if e["t"] >= t_trig):
            events.append(dict(t=tk, parked=True, reason="power_loss"))
        if state in ("RETRACT", "PARKED", "UNPOWERED") and reason != "release": bc, rc = held
        # ---------------- bend + roll drives ----------------
        tb = bend.step(bc, th[0], th[1], powered, allow_lock, (bc - bc_prev), contact / DT); bc_prev = bc
        trq = roll.step(rc, tr[0], tr[1], powered, allow_lock, (rc - rc_prev), contact / DT); rc_prev = rc
        if state != "TRACK" and reason != "release" and allow_lock:      # fault: brakes on at the current angle
            for d_, ang in ((bend, th[0]), (roll, tr[0])):
                if not d_.locked: d_.locked, d_.th_lock, d_.cmd_lock = True, ang, d_.rate
        p.setJointMotorControl2(rid, J_BEND, p.TORQUE_CONTROL, force=tb); p.setJointMotorControl2(rid, J_ROLL, p.TORQUE_CONTROL, force=trq)
        # ---------------- extension ----------------
        q_cmd = float(map_ext(pf)) if state == "TRACK" else 0.0
        x_goal = q_cmd - v2.COUPLING_SIGN * v2.WIRE_OFFSET * (bc if coupled else th[0]) - x_off + (spring(q_cmd) if coupled else 0.0) / P["Kw"] - (0.0 if coupled else P["shoulder_gap"] + 1e-4)
        if powered: x_c += np.clip(x_goal - x_c, -P["v_screw"] * DT, P["v_screw"] * DT)
        F_w = P["Kw"] * (x_c + x_off + v2.COUPLING_SIGN * v2.WIRE_OFFSET * th[0] - q) if coupled else 0.0
        if coupled and F_w > P["F_couple"]:       # mechanical axial fuse: coupling breaks away -> spring retract
            coupled = False; F_w = 0.0
            if state == "TRACK": state, reason, t_trig = "RETRACT", "coupling_breakaway", tk; held = (th[0], tr[0]); events.append(dict(t=tk, trigger="coupling_breakaway"))
        if not coupled:   # pull shoulder: the decoupled carriage drags the rod home positively (one-way, 0.3 mm gap)
            F_w = -P["Kw"] * max(0.0, q - (x_c + x_off + v2.COUPLING_SIGN * v2.WIRE_OFFSET * th[0]) - P["shoulder_gap"])
        N = Fperp * (2 * max(q, 1e-4) + (SLEEVE_L - q)) / (SLEEVE_L - q)     # guide reactions (drawer effect)
        # rod: 0.22 g, so friction and the eddy damper are integrated implicitly (explicit forms are unstable at this mass)
        m_r = M_ROD; F_oth = F_w - spring(q) + Fpar
        v1 = dq + DT / m_r * F_oth; fmax = P["mu_sleeve"] * N
        if abs(v1) <= DT / m_r * fmax: F_f = -m_r * v1 / DT; vb = 0.0
        else: F_f = -fmax * np.sign(v1); vb = v1 + DT / m_r * F_f
        v3 = vb / (1 + DT * P["c_damp"] / m_r); F_d = m_r * (v3 - vb) / DT
        F_rod = F_w - spring(q) + F_f + F_d
        p.setJointMotorControl2(rid, J_EXT, p.TORQUE_CONTROL, force=float(np.clip(F_rod, -60, 60)))
        if np.any(Fw): p.applyExternalForce(rid, L_TIP, Fw.tolist(), ls[0], p.WORLD_FRAME)
        p.stepSimulation()
        sb, sr, se = p.getJointState(rid, J_BEND), p.getJointState(rid, J_ROLL), p.getJointState(rid, J_EXT)
        th, tr, q, dq = (sb[0], sb[1]), (sr[0], sr[1]), se[0], se[1]
        ls = p.getLinkState(rid, L_TIP, computeForwardKinematics=True)
        peaks["tau_b"] = max(peaks["tau_b"], abs(tb)); peaks["tau_r"] = max(peaks["tau_r"], abs(trq)); peaks["F_w"] = max(peaks["F_w"], abs(F_w)) if coupled else peaks["F_w"]
        peaks["F_side"] = max(peaks["F_side"], Fperp)
        if kk % rec_every == 0:
            def gt(rr, bb, ee):
                for j, qq in ((J_ROLL, rr), (J_BEND, bb), (J_EXT, ee)): p.resetJointState(ghost, j, qq, physicsClientId=gid)
                return np.array(p.getLinkState(ghost, L_TIP, computeForwardKinematics=True, physicsClientId=gid)[0])
            tip = np.array(ls[0])
            if Fperp > 0:   # quasi-static structure: rod cantilever + sleeve tube cantilever + guide clearance tilt
                dirp = (Fw - axis * Fpar) / Fperp; Lr = max(q, 0.0); Ls = SHANK_L + SLEEVE_L
                # rod cantilever + sleeve/shank cantilever (end deflection + end slope carried over the rod) + clearance tilt
                d = Fperp * Lr ** 3 / (3 * E_ST * I_ROD) + Fperp * Ls ** 2 * (2 * Ls + 3 * Lr) / (6 * E_ST * I_SLV) \
                    + Fperp * Ls * Lr * (Ls + 2 * Lr) / (2 * E_ST * I_SLV) + GUIDE_CLEARANCE / (SLEEVE_L - q) * Lr
                tip = tip + dirp * d
            err = np.linalg.norm(tip - gt(roll_i[kk], bend_i[kk], ext_i[kk])) * 1e3
            for k_, v in (("t", tk), ("state", state), ("q", q), ("bend", th[0]), ("roll", tr[0]), ("bend_cmd", bc), ("roll_cmd", rc),
                          ("tip_err", err), ("tau_b", tb), ("tau_r", trq), ("F_w", F_w), ("pr", s_pr), ("Fz", scn["Fz"][kk]), ("Fy", scn["Fy"][kk]),
                          ("Fax", scn["Fax"][kk]), ("locked", bend.locked), ("ext_i", ext_i[kk]), ("bend_i", bend_i[kk]), ("roll_i", roll_i[kk]),
                          ("v_rod", dq), ("coupled", coupled)):
                rec[k_].append(v)
    p.disconnect(gid); p.disconnect(cid)
    o = {k_: np.array(v) for k_, v in rec.items()}; o["peaks"] = peaks; o["P"] = P
    return o, events


def eval_main(o, ev, P):
    t = o["t"]; trk = (o["state"] == "TRACK") & (t > 0.5)
    noload = (o["Fz"] == 0) & (o["Fy"] == 0) & (o["Fax"] == 0)
    free = trk & noload & ((t < 2.1) | ((t > 7.0) & (t < 8.25)))
    def win(key, thr): return trk & (np.abs(o[key]) > thr)
    k, brk = rope(P["cable_d"])
    tb = o["peaks"]["tau_b"]; strand = P["preload"] + tb / P["pulley_r"] / 2
    m = dict(mode=P["mode"], tip_rms_free_mm=float(np.sqrt(np.mean(o["tip_err"][free] ** 2))), tip_max_free_mm=float(o["tip_err"][free].max()),
             bend_rms_deg=float(np.rad2deg(np.sqrt(np.mean((o["bend"] - o["bend_i"])[free] ** 2)))),
             roll_rms_deg=float(np.rad2deg(np.sqrt(np.mean((o["roll"] - o["roll_i"])[free] ** 2)))),
             ext_rms_mm=float(np.sqrt(np.mean(((o["q"] - o["ext_i"]) * 1e3)[free] ** 2))),
             tip_side_z_4N_max_mm=float(o["tip_err"][win("Fz", 0.05)].max()), tip_side_z_4N_plateau_mm=float(o["tip_err"][win("Fz", 3.99)].max()),
             tip_side_y_4N_max_mm=float(o["tip_err"][win("Fy", 0.05)].max()), tip_side_y_4N_plateau_mm=float(o["tip_err"][win("Fy", 3.99)].max()),
             tip_axial_3N_max_mm=float(o["tip_err"][win("Fax", 0.05)].max()),
             ext_during_cut_mm=float(o["q"][win("Fz", 3.99)].mean() * 1e3),
             peak_bend_tau_mNm=tb * 1e3, bend_tau_limit_mNm=P["bend_tau"] * 1e3, peak_roll_tau_mNm=o["peaks"]["tau_r"] * 1e3,
             roll_tau_limit_mNm=P["roll_tau"] * 1e3, peak_wire_force_N=o["peaks"]["F_w"], coupling_limit_N=P["F_couple"],
             peak_strand_tension_N=strand, rope_break_N=brk, rope_SF=brk / strand, lock_fraction_hold=float(np.mean(o["locked"][(t > 2.6) & (t < 6.5)])),
             triggers=[e for e in ev if "trigger" in e])
    m["false_triggers"] = [e for e in m["triggers"] if not (8.2 < e["t"] < 8.6 and e["trigger"] == "release")]
    m["score"] = m["tip_rms_free_mm"] + max(m["tip_side_z_4N_max_mm"], m["tip_side_y_4N_max_mm"], m["tip_axial_3N_max_mm"]) + 5 * len(m["false_triggers"])
    return m

THR_T = {"side_trip": P0["side_trip"] / 20.0, "axial_trip": P0["axial_trip"] / 20.0, "axial_breakaway": (P0["F_couple"] - P0["spring_F0"] - P0["spring_k"] * 0.005) / 20.0}   # nominal; sleeve friction shifts it
def eval_retract(o, ev, scn):
    te = scn["t_event"]; tr = [e for e in ev if "trigger" in e]; pk = [e for e in ev if e.get("parked")]; a = o["t"] >= te
    thr = THR_T.get(scn["name"], 0.0)
    return dict(event=scn["name"], trigger=tr[0]["trigger"] if tr else None, detect_ms=(tr[0]["t"] - te) * 1e3 if tr else None,
                park_ms=(pk[0]["t"] - te) * 1e3 if pk else None, park_after_threshold_ms=(pk[0]["t"] - te - thr) * 1e3 if pk else None,
                park_after_trigger_ms=(pk[0]["t"] - tr[0]["t"]) * 1e3 if (pk and tr) else None,
                load_at_trigger_N=float(np.interp(tr[0]["t"], o["t"], np.abs(o["Fz"]) + np.abs(o["Fax"]))) if tr else None,
                peak_rod_speed_mm_s=float(np.abs(o["v_rod"][a]).max() * 1e3), peak_tip_load_N=float(np.max(np.abs(o["Fz"][a]) + np.abs(o["Fax"][a]))),
                peak_bend_tau_mNm=o["peaks"]["tau_b"] * 1e3, final_q_mm=float(o["q"][-1] * 1e3))

TESTS = [("release", 0.0), ("signal_loss", 0.0), ("power_loss", 0.0), ("power_loss", 4.0), ("release", 4.0), ("power_loss", -4.0), ("release", -4.0), ("release", -5.9), ("power_loss", 5.9), ("side_trip", 0.0),
         ("axial_trip", 0.0), ("axial_breakaway", 0.0), ("spike", 0.0)]
def retract_suite(P):
    res, tr = [], {}
    for kind, side in TESTS:
        scn = scenario_retract(kind, side=side); nm = kind + (f"{side:+g}N_side" if side else ""); scn["name"] = kind
        o, ev = run(scn, P, rec_every=20); r = eval_retract(o, ev, scn); r["event"] = nm; res.append(r); tr[nm] = o
    return res, tr

def collision_sweep():
    cid, rid = setup(); hits = 0; mind = {}
    pairs = {"rod-handle": (J_EXT, -1), "rod-neck": (J_EXT, J_ROLL), "tiplink-handle": (J_BEND, -1)}
    for rr in np.deg2rad([-90, -45, 0, 45, 90]):
        for b in np.deg2rad(np.linspace(-45, 45, 10)):
            for e in np.linspace(0, 0.0055, 5):
                for j, qq in ((J_ROLL, rr), (J_BEND, b), (J_EXT, e)): p.resetJointState(rid, j, qq)
                p.performCollisionDetection(); hits += len(p.getContactPoints(rid, rid))
                for nm, (a, c) in pairs.items():
                    cp = p.getClosestPoints(rid, rid, 0.05, linkIndexA=a, linkIndexB=c)
                    if cp: mind[nm] = min(mind.get(nm, 1e9), min(x[8] for x in cp) * 1e3)
    p.disconnect(cid); return dict(poses=250, contact_points=hits, min_clearance_mm=mind)


def optimize():
    cands = []
    for mode in ("servo", "brake"):
        for cd, r, pre in ((0.45e-3, 3.0e-3, 15.0), (0.60e-3, 3.5e-3, 22.0)):
            for lk in ((15.0,) if mode == "brake" else (None,)):
                for ki in (60.0, 200.0):
                    cands.append(dict(P0, mode=mode, cable_d=cd, pulley_r=r, preload=pre, ki=ki))
    rows = []
    for P in cands:
        o, ev = run(scenario_main(), P, rec_every=80); m = eval_main(o, ev, P)
        rows.append((P, m)); print(f"{P['mode']:5s} cable {P['cable_d']*1e3:.2f} r {P['pulley_r']*1e3:.1f} ki {P['ki']:4.0f} | free RMS {m['tip_rms_free_mm']:.3f} | "
              f"4N side z {m['tip_side_z_4N_max_mm']:.3f} y {m['tip_side_y_4N_max_mm']:.3f} | 3N axial {m['tip_axial_3N_max_mm']:.3f} | tau_b {m['peak_bend_tau_mNm']:.0f} "
              f"tau_r {m['peak_roll_tau_mNm']:.0f} | SF {m['rope_SF']:.1f} | false {len(m['false_triggers'])}", flush=True)
    ok = [(P, m) for P, m in rows if not m["false_triggers"] and m["rope_SF"] >= 4]
    best = min(ok, key=lambda x: x[1]["score"])[0]; json.dump(best, open(BEST_FILE, "w"), indent=2)
    json.dump([dict(params=P, metrics=m) for P, m in rows], open(os.path.join(HERE, "iterations_v4.json"), "w"), indent=1, default=float)
    print("best:", {k: best[k] for k in ("mode", "cable_d", "pulley_r", "preload", "ki")})


def plots(o, m, res, tr):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    t = o["t"]; fig, ax = plt.subplots(5, 1, figsize=(12, 15), sharex=True)
    ax[0].plot(t, o["pr"], color="tab:purple", lw=0.5, label="pinky pad pressure [N]"); ax[0].plot(t, o["Fz"], label="side load Z [N]")
    ax[0].plot(t, o["Fy"], label="side load Y [N]"); ax[0].plot(t, o["Fax"], label="axial push [N]"); ax[0].legend(fontsize=8); ax[0].set_ylabel("N")
    ax[1].plot(t, np.rad2deg(o["bend_i"]), "k", lw=1, label="bend intended"); ax[1].plot(t, np.rad2deg(o["bend"]), "--", label=f"bend actual (RMS {m['bend_rms_deg']:.2f} deg)")
    ax[1].plot(t, np.rad2deg(o["roll_i"]), "0.4", lw=1, label="roll intended"); ax[1].plot(t, np.rad2deg(o["roll"]), "--", label=f"roll actual (RMS {m['roll_rms_deg']:.2f} deg)")
    ax[1].fill_between(t, 0, 1, where=o["locked"], transform=ax[1].get_xaxis_transform(), color="tab:green", alpha=0.12, label="brakes engaged")
    ax[1].legend(fontsize=8); ax[1].set_ylabel("deg")
    ax[2].plot(t, o["ext_i"] * 1e3, "k", lw=1, label="extension intended"); ax[2].plot(t, o["q"] * 1e3, "--", label=f"actual (RMS {m['ext_rms_mm']:.3f} mm)"); ax[2].set_ylabel("mm"); ax[2].legend(fontsize=8)
    ax[3].plot(t, o["tip_err"], color="tab:red", lw=0.8, label=f"tip error vs intent: free RMS {m['tip_rms_free_mm']:.3f} mm; 4 N side max {max(m['tip_side_z_4N_max_mm'], m['tip_side_y_4N_max_mm']):.3f}; 3 N axial {m['tip_axial_3N_max_mm']:.3f}")
    ax[3].axhline(0.3, ls=":", color="k"); ax[3].set_ylim(0, 2); ax[3].set_ylabel("mm"); ax[3].legend(fontsize=8)
    ax[4].plot(t, o["tau_b"] * 1e3, lw=0.8, label="bend joint torque [mN*m]"); ax[4].plot(t, o["tau_r"] * 1e3, lw=0.8, label="roll joint torque [mN*m]")
    ax[4].plot(t, o["F_w"] * 10, lw=0.8, label="push-wire force x10 [N]"); ax[4].set_xlabel("time [s]"); ax[4].legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(HERE, "v4_tracking.png"), dpi=100); plt.close(fig)
    fig, ax = plt.subplots(figsize=(12, 6))
    for (nm, oo), r in zip(tr.items(), res):
        ax.plot((oo["t"] - 0.6) * 1e3, oo["q"] * 1e3, label=f"{nm}: {r['trigger']}, park {r['park_ms']:.0f} ms" if r["park_ms"] else f"{nm}: NOT parked")
    ax.axvspan(100, 150, color="tab:green", alpha=0.1); ax.axhline(0.2, ls=":", color="k"); ax.set_xlim(-50, 500)
    ax.set_xlabel("time from event start [ms] (force ramps 20 N/s reach the trip later)"); ax.set_ylabel("extension [mm]"); ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(HERE, "v4_retract_events.png"), dpi=100); plt.close(fig)

def render_frames():
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    poses = [(0, 0, 0), (0, 0, 5), (0, 30, 0), (0, 30, 5), (0, -45, 5), (-60, 45, 5)]
    cid, rid = setup(); imgs = []
    for rr, b, e in poses:
        for j, qq in ((J_ROLL, np.deg2rad(rr)), (J_BEND, np.deg2rad(b)), (J_EXT, e / 1e3)): p.resetJointState(rid, j, qq)
        view = p.computeViewMatrixFromYawPitchRoll([0.14, 0, 0.095], 0.10, 30, -20, 0, 2); proj = p.computeProjectionMatrixFOV(45, 4 / 3, 0.005, 1.0)
        w, h, rgb, _, _ = p.getCameraImage(800, 600, view, proj, renderer=p.ER_TINY_RENDERER, lightDirection=[1, 1, 2], shadow=0)
        imgs.append((np.reshape(rgb, (h, w, 4))[:, :, :3], rr, b, e))
    p.disconnect(cid); fig, ax = plt.subplots(3, 2, figsize=(12, 13))
    for a, (img, rr, b, e) in zip(ax.flat, imgs):
        a.imshow(img); a.axis("off"); a.set_title(f"{'PARKED (flush)' if e == 0 else 'full reach 5 mm'}: roll {rr:+d}, bend {b:+d} deg")
    fig.tight_layout(); fig.savefig(os.path.join(HERE, "v4_frames_montage.png"), dpi=80); plt.close(fig)

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--optimize", action="store_true"); a = ap.parse_args()
    if a.optimize: optimize()
    P = json.load(open(BEST_FILE)) if os.path.exists(BEST_FILE) else P0
    o, ev = run(scenario_main(), P); m = eval_main(o, ev, P)
    Ps = dict(P, mode="servo"); os_, evs = run(scenario_main(), Ps, rec_every=80); ms = eval_main(os_, evs, Ps)
    res, tr = retract_suite(P); sw = collision_sweep()
    out = dict(params=P, main=m, main_servo_only=ms, retract=res, collision_sweep=sw)
    json.dump(out, open(os.path.join(HERE, "metrics_v4.json"), "w"), indent=2, default=float); print(json.dumps(out, indent=1, default=float))
    plots(o, m, res, tr); render_frames()

if __name__ == "__main__":
    main()
