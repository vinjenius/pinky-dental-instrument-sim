#!/usr/bin/env python3
"""
v3 concept sim: roll + closed-loop cable bend (fix G/H) + 14 mm telescoping tip with safe park/retract.

Joint indices (dental_instrument_v3.urdf, base = handle fixed in the hand):
  0 neck_roll   REVOLUTE  X at x=135 mm   +/-90 deg, 20 mN*m          POSITION_CONTROL (v2 settings)
  1 neck_bend   REVOLUTE  Y at x=147 mm   +/-45 deg, 40 mN*m motor     TORQUE_CONTROL through a simulated drive:
                motor (40 Hz loop, 3 rad/s) -> 0.8 deg gearhead play -> 0.45 mm cable loop (slack-aware) -> joint;
                14-bit magnetic encoder on the pivot closes an outer integral loop (weak-link fix G/H)
  2 tip_extend  PRISMATIC along the 25-deg tip axis, origin 5 mm past the pulley; q = 0 PARKED (tip flush),
                0..14 mm working. TORQUE_CONTROL: push-pull wire spring from the motor-side carriage
                (20 g reflected lead-screw inertia, 5 N) minus return spring minus sleeve friction.
  3 tip_point   FIXED at the rod end

Safety supervisor (1 kHz): TRACK -> RETRACT -> PARKED -> (re-arm: release then press > 0.6 N) -> TRACK
  triggers: pinky pressure release (< 0.40 N), side force > 1.0 N (from cable deflection = encoder - motor angle),
            axial force > 1.2 N (from motor force), force spike (> 0.8 N rise in 20 ms), pinky signal loss (20 ms
            watchdog), power loss (passive return spring backdrives the lead screw).

  python dental_neck_sim_v3.py              # main run + retract tests + sweep + plots (DIRECT)
  python dental_neck_sim_v3.py --optimize   # quick parameter pass first
"""
import argparse, json, os
import numpy as np
import pybullet as p
import pybullet_data
import dental_neck_sim_v2 as v2
from dental_neck_sim import TremorFilter
from weak_link_study import cable_K, transmission_torque

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, "dental_instrument_v3.urdf")
J_ROLL, J_BEND, J_EXT, L_TIP = 0, 1, 2, 3
DT, SUP_EVERY = 1e-4, 10                      # physics 10 kHz, supervisor/estimators 1 kHz
BEST2 = json.load(open(os.path.join(HERE, "best_config_v2.json")))
SLEEVE_L, ROD_D, E_STEEL, GUIDE_CLEARANCE = 0.020, 0.0012, 200e9, 10e-6
I_ROD = np.pi * ROD_D ** 4 / 64
EXT_FULL = 0.014

P0 = dict(
    cable_d=0.45e-3, pulley_r=2.5e-3, preload=8.0, bend_tau_max=0.040, backlash_deg=0.8, motor_bw=40.0, ki=60.0, kpc=0.5,
    # extension drive
    m_eff=0.020, F_max=5.0, ext_bw=30.0, ext_zeta=0.8, ext_ki=40.0, v_track=0.020, v_retract=0.30,
    motor_fric=0.10, spring_F0=0.80, spring_k=50.0, mu_sleeve=0.15,
    c_short=6.0,            # N*s/m: normally-closed relay shorts the motor windings when unpowered (eddy braking)
    v_land=0.05,            # m/s: powered retract slows to 50 mm/s for the last 1 mm (soft landing on the park stop)
    p_rate=-25.0,           # N/s: fast-release rule (pressure falling faster than this and below 1.5 N)
    # supervisor
    p_release=0.40, p_arm=0.60, side_thr=1.0, axial_thr=1.2, spike_dF=0.8, spike_win=0.020, watchdog=0.020, park_tol=0.0002,
)
BEST_FILE = os.path.join(HERE, "best_config_v3.json")


def map_ext(pr):  # pressure -> extension (m); deadband below 0.45 N
    return EXT_FULL * np.clip((pr - v2.P_DB) / (v2.P_MAX - v2.P_DB), 0, 1)


def setup():
    cid = p.connect(p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath()); p.setGravity(0, 0, -9.81); p.setTimeStep(DT)
    p.setPhysicsEngineParameter(numSolverIterations=50)
    flags = p.URDF_USE_SELF_COLLISION | p.URDF_USE_SELF_COLLISION_EXCLUDE_PARENT | p.URDF_USE_INERTIA_FROM_FILE
    rid = p.loadURDF(URDF, [0, 0, 0.10], useFixedBase=True, flags=flags)
    for j, c in ((J_ROLL, 5e-6), (J_BEND, 5e-6), (J_EXT, 0.01)):
        p.setJointMotorControl2(rid, j, p.VELOCITY_CONTROL, force=0)
        p.changeDynamics(rid, j, jointDamping=c, maxJointVelocity=500.0)   # high clamp (see v1 note)
    return cid, rid


# =============================== scenarios ===============================
def smooth(t, t0, d): return v2.smoothstep(t, t0, d)

def tremor(t, rng, a):
    x = sum(np.sin(2 * np.pi * f * t + rng.uniform(0, 6.3)) for f in rng.uniform(8, 12, 6))
    return a * x * (1 + 0.3 * np.sin(2 * np.pi * 0.4 * t)) / np.sqrt(3)

def scenario_main(seed=5):
    """10 s: free tracking | hold at full reach with +/-0.5 N side load | free | release -> park | re-press."""
    t = np.arange(int(10.0 / DT)) * DT; rng = np.random.default_rng(seed)
    hold = smooth(t, 2.6, 0.4) * (1 - smooth(t, 5.8, 0.4))
    flex = (10 + 15 * np.sin(2 * np.pi * 0.25 * t) + 5 * np.sin(2 * np.pi * 0.6 * t + 1)) * (1 - hold) + (10 + 20 / v2.GAIN_BEND) * hold
    abd = 12 * np.sin(2 * np.pi * 0.15 * t + 0.5) * (1 - hold) + (30 / v2.GAIN_ROLL) * hold
    pr = (0.3 + 1.2 * smooth(t, 0.6, 0.5) + 1.4 * smooth(t, 2.2, 0.5) - 1.0 * smooth(t, 6.4, 0.5)
          - 1.6 * smooth(t, 8.3, 0.08) + 1.0 * smooth(t, 9.0, 0.4))
    side = np.where((t >= 3.6) & (t < 4.4), 0.5, 0.0) + np.where((t >= 4.8) & (t < 5.6), -0.5, 0.0)
    return dict(t=t, flex_int=flex, abd_int=abd, pr_int=pr, side=side, axial=0 * t, valid=np.ones_like(t, bool),
                power=np.ones_like(t, bool), xtalk=True, rng=rng, name="main")

def scenario_retract(kind, seed=9, side_bias=0.0):
    """1.4 s: settle at full reach, bend 20 deg; event at t = 0.6 s."""
    t = np.arange(int(1.4 / DT)) * DT; rng = np.random.default_rng(seed); te = 0.6
    flex = 0 * t + 10 + 20 / v2.GAIN_BEND; abd = 0 * t + 30 / v2.GAIN_ROLL
    pr = 0 * t + 3.0; side = 0 * t + side_bias; axial = 0 * t; valid = np.ones_like(t, bool); power = np.ones_like(t, bool)
    if kind == "release":      pr = 3.0 - 2.75 * smooth(t, te, 0.05)           # finger lifts in 50 ms
    elif kind == "side_ramp":  side = side + 2.0 * np.clip((t - te) / 0.2, 0, 1)   # 10 N/s ramp (slow push)
    elif kind == "axial_ramp": axial = 2.5 * np.clip((t - te) / 0.2, 0, 1)
    elif kind == "spike":      side = side + np.where(t >= te, 1.0, 0.0)          # 1 N step (slip / bite)
    elif kind == "signal_loss": valid = t < te
    elif kind == "power_loss":  power = t < te
    return dict(t=t, flex_int=flex, abd_int=abd, pr_int=pr, side=side, axial=axial, valid=valid, power=power,
                xtalk=True, rng=rng, name=kind, t_event=te, init_ext=EXT_FULL)


# =============================== simulation ===============================
def run(scn, P=P0, record_every=20):
    cid, rid = setup(); gid = p.connect(p.DIRECT)
    ghost = p.loadURDF(URDF, [0, 0, 0.10], useFixedBase=True, physicsClientId=gid)
    t = scn["t"]; n = t.size; rng = scn["rng"]
    pr_meas = scn["pr_int"] + tremor(t, rng, 0.06) + rng.normal(0, 0.01, n)
    flex_meas = scn["flex_int"] + v2.CROSSTALK * (scn["pr_int"] - v2.P_REST) + tremor(t, rng, 0.8) + rng.normal(0, 0.05, n)
    abd_meas = scn["abd_int"] + tremor(t, rng, 0.5) + rng.normal(0, 0.05, n)
    nf = dict(notch=BEST2["notch"], notch_q=BEST2["notch_q"])
    fb, fr = TremorFilter(0, None, 0, DT, flex_meas[0], **nf), TremorFilter(0, None, 0, DT, abd_meas[0], **nf)
    fp, fpx = TremorFilter(0, None, 0, DT, pr_meas[0], **nf), TremorFilter(0, None, 0, DT, pr_meas[0], **nf)
    bend_i = np.deg2rad(v2.map_bend(scn["flex_int"])); roll_i = np.deg2rad(v2.map_roll(scn["abd_int"]))
    ext_i = np.where(scn["pr_int"] > P["p_release"], map_ext(scn["pr_int"]), 0.0)

    # ---- bend drive
    r = P["pulley_r"]; k, K = cable_K(P["cable_d"], r); k1r2 = k * r * r; bl = np.deg2rad(P["backlash_deg"])
    q0e = scn.get("init_ext", float(ext_i[0]))
    for j, q in ((J_BEND, bend_i[0]), (J_ROLL, roll_i[0]), (J_EXT, q0e)): p.resetJointState(rid, j, q)
    I_b = p.calculateMassMatrix(rid, [roll_i[0], bend_i[0], q0e])[1][1]; c_b = 0.4 * np.sqrt(K * I_b)
    th_m = th_m_prev = bend_i[0]; integ = 0.0; th = bend_i[0]; dth = 0.0; enc_rng = np.random.default_rng(7)
    # ---- extension drive (motor-side carriage x_m, joint-equivalent metres)
    m = P["m_eff"]; wn = 2 * np.pi * P["ext_bw"]; Kp, Kd = m * wn * wn, 2 * P["ext_zeta"] * m * wn
    Kw = v2.K_WIRE; m_rod = 1.8e-4; c_w = 0.4 * np.sqrt(Kw * m_rod)
    spring = lambda q: P["spring_F0"] + P["spring_k"] * max(q, 0.0)
    x_m = q0e - v2.COUPLING_SIGN * v2.WIRE_OFFSET * th + spring(q0e) / Kw; v_m = 0.0; x_t = q0e; e_int = 0.0; q, dq = q0e, 0.0
    # ---- supervisor state
    # start PARKED if the pinky is resting (pressure below release) - the tool never powers up extended
    if scn["pr_int"][0] < P["p_release"]: state, reason, t_trig, armed_low = "PARKED", "release", -1.0, True
    else: state, reason, t_trig, armed_low = "TRACK", "", None, False
    held = dict(bc=bend_i[0], rc=roll_i[0]); last_valid = 0.0; s_flex, s_abd, s_pr = flex_meas[0], abd_meas[0], pr_meas[0]
    F_hist = []; F_side_est = F_ax_est = 0.0; F_lp = 0.0; a_m = 0.0; p_sup = pr_meas[0]; p_sup_prev = p_sup; x_t_prev = x_t
    rec = {k_: [] for k_ in ("t", "state", "q", "q_cmd", "x_t", "bend", "bend_cmd", "roll", "roll_cmd", "tau", "F_w", "F_m", "F_rod",
                             "F_side_est", "F_ax_est", "tip_err", "pr", "side", "axial", "ext_i", "bend_i", "roll_i", "v_rod")}
    events = []; peaks = dict(tau=0.0, F_m=0.0, F_w=0.0, tau_free=0.0)
    for kk in range(n):
        tk = t[kk]; powered = bool(scn["power"][kk])
        # ---------- pinky sensor (stale when invalid)
        if scn["valid"][kk]: s_flex, s_abd, s_pr, last_valid = flex_meas[kk], abd_meas[kk], pr_meas[kk], tk
        pf = fp(s_pr); flex = fb(s_flex) - v2.CROSSTALK * (fpx(s_pr) - v2.P_REST); bc = np.deg2rad(v2.map_bend(flex))
        rc = np.deg2rad(v2.map_roll(fr(s_abd)))
        # ---------- supervisor @ 1 kHz
        p_sup += (s_pr - p_sup) * (DT / 0.003)          # supervisor pressure: 3 ms low-pass on the raw pad signal
        if kk % SUP_EVERY == 0 and powered:
            dpdt = (p_sup - p_sup_prev) / 1e-3; p_sup_prev = p_sup
            released = p_sup < P["p_release"] or (dpdt < P["p_rate"] and p_sup < 1.5)
            # side force estimate from cable deflection (motor angle vs joint encoder) and current lever arm
            enc = th + np.deg2rad(0.1) * np.sin(2 * th + 0.7) + np.deg2rad(0.02) * enc_rng.normal()
            tau_est = transmission_torque(th_m - enc, 0.0, K, k1r2, P["preload"], r, bl, 0.0)
            tip = np.array(p.getLinkState(rid, L_TIP, computeForwardKinematics=True)[0])
            piv = np.array(p.getLinkState(rid, J_ROLL, computeForwardKinematics=True)[4]) + 0  # neck frame
            piv = piv + np.array(p.getMatrixFromQuaternion(p.getLinkState(rid, J_ROLL)[5])).reshape(3, 3)[:, 0] * 0.012
            lever = max(np.linalg.norm(tip - piv), 1e-3)
            F_side_est = abs(tau_est) / lever
            # axial force estimate from motor force (current) minus inertia, return-spring and sheath-friction models
            F_w_est = F_m_prev - m * a_m if kk else 0.0
            F_lp += (F_w_est * np.exp(-v2.MU_SHEATH * abs(th)) - spring(x_m) - F_lp) * (1 - np.exp(-1e-3 / 0.005))
            moving_cmd = abs(x_t - x_t_prev) / 1e-3 > 0.005; x_t_prev = x_t   # ignore during commanded fast moves
            F_ax_est = max(F_lp, 0.0) if state == "TRACK" and not moving_cmd else 0.0
            F_hist.append(max(F_side_est, F_ax_est)); F_hist = F_hist[-int(P["spike_win"] / 1e-3) - 1:]
            trig = None
            if state == "TRACK":
                if tk - last_valid > P["watchdog"]: trig = "signal_loss"
                elif F_side_est > P["side_thr"]: trig = "side_overforce"
                elif F_ax_est > P["axial_thr"]: trig = "axial_overforce"
                elif len(F_hist) > 2 and F_hist[-1] - min(F_hist) > P["spike_dF"]: trig = "force_spike"
                elif released: trig = "release"
                if trig:
                    state, reason, t_trig = "RETRACT", trig, tk; armed_low = False
                    held = dict(bc=th, rc=p.getJointState(rid, J_ROLL)[0]); events.append(dict(t=tk, trigger=trig))
            elif state in ("RETRACT", "PARKED"):
                if state == "RETRACT" and q < P["park_tol"]:
                    state = "PARKED"; events.append(dict(t=tk, parked=True, after_s=tk - t_trig, reason=reason))
                if pf < P["p_release"]: armed_low = True
                ok = (tk - last_valid < P["watchdog"]) and F_side_est < 0.5 * P["side_thr"]
                if state == "PARKED" and armed_low and pf > P["p_arm"] and ok and tk - t_trig > 0.3:
                    state, reason = "TRACK", ""; events.append(dict(t=tk, rearmed=True))
        if not powered and state != "UNPOWERED":
            state, t_trig, reason = "UNPOWERED", tk, "power_loss"; events.append(dict(t=tk, trigger="power_loss"))
        if state == "UNPOWERED" and q < P["park_tol"] and not any(e.get("parked") for e in events if e["t"] >= t_trig):
            events.append(dict(t=tk, parked=True, after_s=tk - t_trig, reason="power_loss"))
        fault = state in ("RETRACT", "PARKED", "UNPOWERED") and reason not in ("release",)
        if fault: bc, rc = held["bc"], held["rc"]
        # ---------- bend: closed loop on the joint encoder (fix G/H)
        if powered:
            enc = th + np.deg2rad(0.1) * np.sin(2 * th + 0.7) + np.deg2rad(0.02) * enc_rng.normal()
            enc = np.round(enc / (2 * np.pi / 16384)) * (2 * np.pi / 16384)
            integ += P["ki"] * (bc - enc) * DT; tgt = bc + integ + P["kpc"] * (bc - enc)
            th_m += np.clip((tgt - th_m) * 2 * np.pi * P["motor_bw"] * DT, -3.0 * DT, 3.0 * DT)
        dm = (th_m - th_m_prev) / DT; th_m_prev = th_m
        tau = float(np.clip(transmission_torque(th_m - th, dm - dth, K, k1r2, P["preload"], r, bl, c_b), -P["bend_tau_max"], P["bend_tau_max"]))
        p.setJointMotorControl2(rid, J_BEND, p.TORQUE_CONTROL, force=tau)
        peaks["tau"] = max(peaks["tau"], abs(tau))   # every physics step (short load-onset peaks)
        p.setJointMotorControl2(rid, J_ROLL, p.POSITION_CONTROL, targetPosition=rc, positionGain=BEST2["kp"] / 10, velocityGain=BEST2["kd"],
                                force=0.02 if powered else 0.02, maxVelocity=3.0)
        # ---------- extension: target, motor-side carriage, wire, rod
        if state == "TRACK":
            q_cmd = float(map_ext(pf)); vlim = P["v_track"]
        else:
            q_cmd = -0.0003                                              # drive 0.3 mm into the park stop
            vlim = P["v_retract"] if x_t > 0.001 else P["v_land"]
        x_goal = q_cmd - v2.COUPLING_SIGN * v2.WIRE_OFFSET * bc          # bend->extension decoupling (v2)
        x_t += np.clip(x_goal - x_t, -vlim * DT, vlim * DT)
        F_w = Kw * (x_m + v2.COUPLING_SIGN * v2.WIRE_OFFSET * th - q) + c_w * (v_m - dq)     # + = wire pushes rod out
        if powered:
            e = x_t - x_m; e_int = np.clip(e_int + P["ext_ki"] * e * DT, -2.0, 2.0) if state == "TRACK" else 0.0
            F_m = Kp * e - Kd * v_m + Kp * e_int + spring(max(x_t, 0)) * np.exp(v2.MU_SHEATH * abs(th)) + v2.F0_SHEATH * np.sign(x_t - x_m)
            F_m = float(np.clip(F_m, -P["F_max"], P["F_max"]))
        else:
            F_m = -P["c_short"] * v_m                                    # shorted windings: passive eddy braking
        F_m_prev = F_m; peaks["F_m"] = max(peaks["F_m"], abs(F_m))
        fr_sheath = (v2.F0_SHEATH + (np.exp(v2.MU_SHEATH * abs(th)) - 1) * abs(F_w) + P["motor_fric"]) * np.tanh(v_m / 2e-3)
        a_m = (F_m - F_w - fr_sheath) / m; v_m += a_m * DT; x_m += v_m * DT
        # sleeve friction: side load reacts at the two guide ends, N = F_perp*(2L + a)/a  (drawer effect)
        ls = p.getLinkState(rid, L_TIP, computeForwardKinematics=True)
        axis = np.array(p.getMatrixFromQuaternion(ls[1])).reshape(3, 3)[:, 0]
        F_world = np.array([0, 0, scn["side"][kk]]) - scn["axial"][kk] * axis
        Fp = np.linalg.norm(F_world - axis * np.dot(F_world, axis))
        Lf, a_ov = max(q, 1e-4), max(SLEEVE_L - q, 1e-3)
        N = Fp * (2 * Lf + a_ov) / a_ov
        peaks["F_w"] = max(peaks["F_w"], abs(F_w))
        F_rod = F_w - spring(q) - P["mu_sleeve"] * N * np.tanh(dq / 1e-3)
        p.setJointMotorControl2(rid, J_EXT, p.TORQUE_CONTROL, force=float(np.clip(F_rod, -50, 50)))
        if np.any(F_world): p.applyExternalForce(rid, L_TIP, F_world.tolist(), ls[0], p.WORLD_FRAME)
        p.stepSimulation()
        sb, se = p.getJointState(rid, J_BEND), p.getJointState(rid, J_EXT); th, dth, q, dq = sb[0], sb[1], se[0], se[1]
        # ---------- record
        if kk % record_every == 0:
            sr = p.getJointState(rid, J_ROLL)
            def gt(rr, bb, ee):
                for j, qq in ((J_ROLL, rr), (J_BEND, bb), (J_EXT, ee)): p.resetJointState(ghost, j, qq, physicsClientId=gid)
                return np.array(p.getLinkState(ghost, L_TIP, computeForwardKinematics=True, physicsClientId=gid)[0])
            tip = np.array(p.getLinkState(rid, L_TIP, computeForwardKinematics=True)[0])
            if Fp > 0:   # rod cantilever bending + guide clearance tilt (quasi-static, outside the rigid model)
                dirp = (F_world - axis * np.dot(F_world, axis)) / Fp
                tip = tip + dirp * (Fp * Lf ** 3 / (3 * E_STEEL * I_ROD) + GUIDE_CLEARANCE / a_ov * Lf)
            tip_err = np.linalg.norm(tip - gt(roll_i[kk], bend_i[kk], ext_i[kk])) * 1e3
            for k_, v in (("t", tk), ("state", state), ("q", q), ("q_cmd", q_cmd), ("x_t", x_t), ("bend", th), ("bend_cmd", bc),
                          ("roll", sr[0]), ("roll_cmd", rc), ("tau", tau), ("F_w", F_w), ("F_m", F_m), ("F_rod", F_rod),
                          ("F_side_est", F_side_est), ("F_ax_est", F_ax_est), ("tip_err", tip_err), ("pr", s_pr),
                          ("side", scn["side"][kk]), ("axial", scn["axial"][kk]), ("ext_i", ext_i[kk]), ("bend_i", bend_i[kk]),
                          ("roll_i", roll_i[kk]), ("v_rod", dq)):
                rec[k_].append(v)
    p.disconnect(gid); p.disconnect(cid)
    o = {k_: np.array(v) for k_, v in rec.items()}; o["peaks"] = peaks
    return o, events


# =============================== evaluation ===============================
def eval_main(o, ev, P):
    t = o["t"]; trk = (o["state"] == "TRACK") & (t > 0.5)
    free = trk & ((t < 2.6) | ((t > 6.2) & (t < 8.2))) & (np.abs(o["side"]) == 0)
    load = (np.abs(o["side"]) > 0) & (((t > 3.75) & (t < 4.4)) | ((t > 4.95) & (t < 5.6)))
    d = lambda a, b: np.rad2deg(a - b)
    m = dict(bend_rms_deg=float(np.sqrt(np.mean(d(o["bend"], o["bend_i"])[free] ** 2))),
             roll_rms_deg=float(np.sqrt(np.mean(d(o["roll"], o["roll_i"])[free] ** 2))),
             ext_rms_mm=float(np.sqrt(np.mean(((o["q"] - o["ext_i"]) * 1e3)[free] ** 2))),
             ext_max_mm=float(np.max(np.abs((o["q"] - o["ext_i"]) * 1e3)[free])),
             tip_rms_mm=float(np.sqrt(np.mean(o["tip_err"][free] ** 2))), tip_max_mm=float(o["tip_err"][free].max()),
             tip_under_load_max_mm=float(o["tip_err"][load].max()), tip_under_load_mean_mm=float(o["tip_err"][load].mean()),
             ext_during_load_mm=float(o["q"][load].mean() * 1e3),
             peak_bend_tau_mNm=o["peaks"]["tau"] * 1e3, bend_tau_limit_mNm=P["bend_tau_max"] * 1e3,
             static_bend_tau_under_load_mNm=float(np.abs(o["tau"][load]).mean() * 1e3),
             peak_net_tension_N=o["peaks"]["tau"] / P["pulley_r"], peak_strand_tension_N=P["preload"] + o["peaks"]["tau"] / P["pulley_r"] / 2,
             peak_motor_force_N=o["peaks"]["F_m"], peak_wire_force_N=o["peaks"]["F_w"],
             peak_side_est_N=float(o["F_side_est"][load].max()),
             triggers=[e for e in ev if "trigger" in e], parks=[e for e in ev if e.get("parked")], rearms=[e for e in ev if e.get("rearmed")])
    m["false_triggers"] = [e for e in m["triggers"] if not (8.2 < e["t"] < 8.6 and e["trigger"] == "release")]
    m["score"] = m["tip_rms_mm"] + m["tip_under_load_max_mm"] + 5 * len(m["false_triggers"])
    return m

def eval_retract(o, ev, scn):
    te = scn["t_event"]; trig = [e for e in ev if "trigger" in e]; park = [e for e in ev if e.get("parked")]
    after = o["t"] >= te
    thr_t = {"side_ramp": P0["side_thr"] / 10.0, "axial_ramp": P0["axial_thr"] / 12.5}.get(scn["name"], 0.0)   # ramp reaches threshold
    return dict(event=scn["name"], threshold_reached_ms=thr_t * 1e3,
                park_from_threshold_ms=(park[0]["t"] - te - thr_t) * 1e3 if park else None, detect_ms=(trig[0]["t"] - te) * 1e3 if trig else None, trigger=trig[0]["trigger"] if trig else None,
                park_ms=(park[0]["t"] - te) * 1e3 if park else None,
                stroke_ms=(park[0]["t"] - trig[0]["t"]) * 1e3 if park and trig else None,
                peak_rod_speed_mm_s=float(np.abs(o["v_rod"][after]).max() * 1e3),
                peak_motor_force_N=o["peaks"]["F_m"], peak_wire_force_N=o["peaks"]["F_w"], peak_bend_tau_mNm=o["peaks"]["tau"] * 1e3,
                peak_tip_load_N=float(np.max(np.abs(o["side"][after]) + np.abs(o["axial"][after]))),
                final_q_mm=float(o["q"][-1] * 1e3))

def collision_sweep():
    cid, rid = setup(); hits = 0; mind = {}
    pairs = {"rod-handle": (J_EXT, -1), "rod-neck": (J_EXT, J_ROLL), "tiplink-handle": (J_BEND, -1)}
    worst = {}
    for rr in np.deg2rad([-90, -45, 0, 45, 90]):
        for b in np.deg2rad(np.linspace(-45, 45, 10)):
            for e in np.linspace(0, 0.0145, 6):
                for j, qq in ((J_ROLL, rr), (J_BEND, b), (J_EXT, e)): p.resetJointState(rid, j, qq)
                p.performCollisionDetection(); hits += len(p.getContactPoints(rid, rid))
                for nm, (a, c) in pairs.items():
                    cp = p.getClosestPoints(rid, rid, 0.05, linkIndexA=a, linkIndexB=c)
                    if cp:
                        dmin = min(x[8] for x in cp) * 1e3
                        if dmin < mind.get(nm, 1e9): mind[nm] = dmin; worst[nm] = (round(np.rad2deg(rr)), round(np.rad2deg(b), 1), round(e * 1e3, 1))
    p.disconnect(cid)
    return dict(poses=5 * 10 * 6, contact_points=hits, min_clearance_mm=mind, worst_pose_roll_bend_ext=worst)


RETRACT_TESTS = ["release", "side_ramp", "axial_ramp", "spike", "signal_loss", "power_loss"]

def retract_suite(P):
    res, traces = [], {}
    for kind in RETRACT_TESTS:
        scn = scenario_retract(kind); o, ev = run(scn, P, record_every=10); r = eval_retract(o, ev, scn); res.append(r); traces[kind] = o
    scn = scenario_retract("power_loss", side_bias=0.5); scn["name"] = "power_loss+0.5N_side"
    o, ev = run(scn, P, record_every=10); res.append(eval_retract(o, ev, scn)); traces[scn["name"]] = o
    return res, traces


def optimize():
    grid = []
    for ext_bw in (30.0, 45.0, 60.0):
        for vt in (0.02, 0.04):
            for F0 in (0.6, 0.8, 1.0):
                grid.append(dict(P0, ext_bw=ext_bw, v_track=vt, spring_F0=F0))
    best = None
    for P in grid:
        o, ev = run(scenario_main(), P, record_every=40); m = eval_main(o, ev, P)
        rel, _ = run(scenario_retract("power_loss"), P, record_every=40)
        pl = eval_retract(rel, _, scenario_retract("power_loss"))["park_ms"] or 999
        ok = pl < 150 and not m["false_triggers"]
        print(f"ext_bw {P['ext_bw']:4.0f} v_track {P['v_track']*1e3:3.0f} F0 {P['spring_F0']:.1f} | tip RMS {m['tip_rms_mm']:.3f} load {m['tip_under_load_max_mm']:.3f} "
              f"ext RMS {m['ext_rms_mm']:.3f} | false trig {len(m['false_triggers'])} | unpowered park {pl:.0f} ms | {'ok' if ok else 'x'}", flush=True)
        if ok and (best is None or m["score"] < best[1]): best = (P, m["score"])
    json.dump(best[0], open(BEST_FILE, "w"), indent=2); print("best:", {k: best[0][k] for k in ("ext_bw", "v_track", "spring_F0")})


# =============================== plots ===============================
def plot_main(o, m, path):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    t = o["t"]; fig, ax = plt.subplots(5, 1, figsize=(12, 15), sharex=True)
    def shade(a):
        for s0, s1, c in ((3.6, 4.4, "tab:red"), (4.8, 5.6, "tab:red")): a.axvspan(s0, s1, color=c, alpha=0.08)
        park = o["state"] != "TRACK"; a.fill_between(t, 0, 1, where=park, transform=a.get_xaxis_transform(), color="0.5", alpha=0.15)
    ax[0].plot(t, o["pr"], lw=0.5, color="tab:purple", label="pinky pad pressure (measured) [N]")
    ax[0].axhline(P0["p_release"], ls=":", color="k", lw=0.8, label="release threshold"); ax[0].set_ylabel("pressure [N]"); ax[0].legend(fontsize=8)
    ax[1].plot(t, np.rad2deg(o["bend_i"]), color="k", lw=1, label="intended"); ax[1].plot(t, np.rad2deg(o["bend_cmd"]), color="tab:orange", lw=0.8, label="filtered target")
    ax[1].plot(t, np.rad2deg(o["bend"]), ls="--", color="tab:blue", label=f"actual bend (RMS err {m['bend_rms_deg']:.2f} deg)"); ax[1].set_ylabel("bend [deg]")
    ax[1].plot(t, np.rad2deg(o["roll"]), color="tab:green", lw=0.8, label=f"actual roll (RMS err {m['roll_rms_deg']:.2f} deg)"); ax[1].legend(fontsize=8)
    ax[2].plot(t, o["ext_i"] * 1e3, color="k", lw=1, label="intended"); ax[2].plot(t, o["q_cmd"] * 1e3, color="tab:orange", lw=0.8, label="command")
    ax[2].plot(t, o["q"] * 1e3, ls="--", color="tab:blue", label=f"actual extension (RMS err {m['ext_rms_mm']:.3f} mm)"); ax[2].set_ylabel("extension [mm] (0 = parked flush)"); ax[2].legend(fontsize=8)
    ax[3].plot(t, o["tip_err"], color="tab:red", lw=0.8, label=f"tip error vs intent (free RMS {m['tip_rms_mm']:.3f} mm, under 0.5 N max {m['tip_under_load_max_mm']:.3f} mm)")
    ax[3].set_ylabel("tip error [mm]"); ax[3].set_ylim(0, 2.5); ax[3].legend(fontsize=8)
    ax[4].plot(t, o["tau"] * 1e3, lw=0.8, label="bend torque [mN*m]"); ax[4].plot(t, o["F_m"], lw=0.8, label="translation motor force [N]")
    ax[4].plot(t, o["F_side_est"], lw=0.8, label="side-force estimate [N]"); ax[4].axhline(P0["side_thr"], ls=":", color="k", lw=0.8)
    ax[4].set_xlabel("time [s]  (red = 0.5 N side load at full reach; grey = retract/park)"); ax[4].legend(fontsize=8)
    for a in ax: shade(a)
    fig.tight_layout(); fig.savefig(path, dpi=100); plt.close(fig)

def plot_retracts(res, traces, path):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(2, 1, figsize=(12, 10), sharex=True)
    for (nm, o), r in zip(traces.items(), res):
        lbl = f"{nm}: park {r['park_ms']:.0f} ms" if r["park_ms"] else f"{nm}: NOT parked"
        ax[0].plot((o["t"] - 0.6) * 1e3, o["q"] * 1e3, label=lbl); ax[1].plot((o["t"] - 0.6) * 1e3, o["F_m"], lw=0.8, label=nm)
    ax[0].axhline(0.2, ls=":", color="k"); ax[0].axvspan(100, 150, color="tab:green", alpha=0.1, label="100-150 ms target")
    ax[0].set_ylabel("extension [mm]"); ax[0].legend(fontsize=8); ax[1].set_ylabel("translation motor force [N]")
    ax[1].set_xlabel("time from event [ms]"); ax[1].legend(fontsize=8); ax[0].set_xlim(-50, 500)
    fig.tight_layout(); fig.savefig(path, dpi=100); plt.close(fig)

def render_frames(path):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    poses = [(0, 0, 0), (0, 0, 7), (0, 0, 14), (0, 30, 0), (0, 30, 14), (0, -45, 14), (45, 20, 7), (-60, 45, 14)]
    cid, rid = setup(); imgs = []
    for rr, b, e in poses:
        for j, qq in ((J_ROLL, np.deg2rad(rr)), (J_BEND, np.deg2rad(b)), (J_EXT, e / 1e3)): p.resetJointState(rid, j, qq)
        view = p.computeViewMatrixFromYawPitchRoll([0.14, 0, 0.095], 0.11, 30, -20, 0, 2)
        proj = p.computeProjectionMatrixFOV(45, 4 / 3, 0.005, 1.0)
        w, h, rgb, _, _ = p.getCameraImage(800, 600, view, proj, renderer=p.ER_TINY_RENDERER, lightDirection=[1, 1, 2], shadow=0)
        imgs.append((np.reshape(rgb, (h, w, 4))[:, :, :3], rr, b, e))
    p.disconnect(cid)
    fig, ax = plt.subplots(4, 2, figsize=(12, 17))
    for a, (img, rr, b, e) in zip(ax.flat, imgs):
        a.imshow(img); a.axis("off"); a.set_title(f"{'PARKED (flush)' if e == 0 else 'mid reach' if e < 14 else 'full reach'}: roll {rr:+d}, bend {b:+d} deg, ext {e} mm")
    fig.tight_layout(); fig.savefig(path, dpi=80); plt.close(fig)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--optimize", action="store_true"); a = ap.parse_args()
    if a.optimize: optimize()
    P = {k: v for k, v in json.load(open(BEST_FILE)).items() if not k.startswith("_")} if os.path.exists(BEST_FILE) else P0
    o, ev = run(scenario_main(), P); m = eval_main(o, ev, P)
    res, traces = retract_suite(P); sweep = collision_sweep()
    out = dict(params=P, main=m, retract=res, collision_sweep=sweep)
    json.dump(out, open(os.path.join(HERE, "metrics_v3.json"), "w"), indent=2, default=float)
    print(json.dumps(out, indent=1, default=float))
    plot_main(o, m, os.path.join(HERE, "v3_tracking.png")); plot_retracts(res, traces, os.path.join(HERE, "v3_retract_events.png"))
    render_frames(os.path.join(HERE, "v3_frames_montage.png"))

if __name__ == "__main__":
    main()
