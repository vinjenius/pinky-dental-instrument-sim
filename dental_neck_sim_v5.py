#!/usr/bin/env python3
"""
v5 concept sim: pneumatic tip extension + air-released pivot locks, electric bend/roll; two handle layouts.

  layout "a": bend + roll motors (maxon DCX10L + GPX10 class) in the handle; 4 micro valves in the handle.
  layout "b": motors + valves in the console; Bowden remote drive (1.0 mm cable, PTFE-lined coil sheath, 1.6 m);
              quick-exhaust valves (QEV) in the handle; 1.8 m air lines.

Joints (dental_instrument_v5{a,b}.urdf): 0 neck_roll, 1 neck_bend (0.45 mm cable, r 3.0 mm pulley, encoder,
wrap-spring lock), 2 tip_extend (0 = parked flush, 5 mm working), 3 tip_point.

Extension model (compressible air):
  supply (2.5 bar g regulated) -> valve orifice(s) -> [b: 1.8 m hose volume + 5 ms acoustic delay -> QEV] ->
  chamber (adiabatic, V = V_dead + A*x_p) -> Ø7 mm piston (1.5 g, PTFE seal friction) -> push-pull wire (Kw) -> rod
  (return spring 2.0 N + 0.1 N/mm, eddy damper, sleeve friction with drawer-effect pinch) ; air-applied wedge collet
  clamps the piston rod while cutting (slips at F_cl -> mechanical axial fuse). Single-acting by default
  ("double_acting" adds a retract chamber that pushes the piston home when powered).
Faults: release, signal loss, over-force, spike, power loss (valves de-energise -> vent; locks spring-engage),
air-supply loss (supply sensor trip; locks spring-engage when their air drops).

  python dental_neck_sim_v5.py            # runs both layouts, writes metrics_v5.json + plots
"""
import argparse, json, os
import numpy as np
import pybullet as p
import pybullet_data
import dental_neck_sim_v2 as v2
from dental_neck_sim import TremorFilter
from weak_link_study import transmission_torque
import dental_neck_sim_v4 as v4

HERE = os.path.dirname(os.path.abspath(__file__))
URDFS = {lay: os.path.join(HERE, f"dental_instrument_v5{lay}.urdf") for lay in "ab"}
J_ROLL, J_BEND, J_EXT, L_TIP = 0, 1, 2, 3
DT, SUP = v4.DT, v4.SUP
EXT_FULL, SLEEVE_L, SHANK_L, E_ST = v4.EXT_FULL, v4.SLEEVE_L, v4.SHANK_L, v4.E_ST
I_ROD, I_SLV, GUIDE_CLEARANCE, M_ROD = v4.I_ROD, v4.I_SLV, v4.GUIDE_CLEARANCE, v4.M_ROD
smooth, tremor, stroke, map_ext = v4.smooth, v4.tremor, v4.stroke, v4.map_ext
PATM, GAM, RAIR, TAIR = 1.013e5, 1.4, 287.0, 293.0
RHO_N = 1.204                                     # kg/m^3, normal air (for Nl)
CS, WO = v2.COUPLING_SIGN, v2.WIRE_OFFSET

def rope_k(d, L):
    """7x19 stainless rope, effective modulus 70 GPa on 60 % metallic area (ESTIMATE); returns (k, break load)."""
    A = 0.60 * np.pi * (d / 2) ** 2
    return 70e9 * A / L, 1800e6 * A * 0.85

def mdot(Pu, Pd, CA):
    """ISO-6358-style orifice mass flow [kg/s], positive from Pu to Pd; CA = Cd*area [m^2]."""
    if CA <= 0.0 or Pu == Pd: return 0.0
    s = 1.0
    if Pd > Pu: Pu, Pd, s = Pd, Pu, -1.0
    r = Pd / Pu
    if r < 0.528: return s * 2.36e-3 * CA * Pu
    return s * 9.12e-3 * CA * Pu * np.sqrt(max(r ** (2 / GAM) - r ** ((GAM + 1) / GAM), 0.0))

orif = lambda d, cd=0.8: cd * np.pi * d * d / 4

BASE = json.load(open(os.path.join(HERE, "best_config_v4.json")))
P0 = dict(BASE)
P0.update(
    layout="a", mode="brake",
    # bend/roll drives (a: as v4 best; b: Bowden values set in layout_params)
    cable_d=0.45e-3, pulley_r=3.0e-3, preload=15.0, motor_rate=3.0, lm_deg=0.0, lm_var=0.0, lm_comp=1.0,
    # pneumatic locks (wrap-spring, spring-engaged / air-released; ESTIMATES)
    lock_K=10.0, lock_tau=0.20, brk_engage=0.005, brk_release=0.008,
    # supply + piston
    P_sup_g=2.5e5, bore=7e-3, rod_d=3e-3, m_p=1.5e-3, F_seal=0.25, c_p=0.5, V_dead=0.05e-6,
    d_fill=0.5e-3, d_vent=0.8e-3, tau_valve=0.0015,
    # b-only air path
    hose_L=1.8, hose_id=1.2e-3, d_line=1.0e-3, d_qev=1.0e-3, qev_dp=0.1e5, hose_delay=0.005,
    # position / pressure loop
    Kp=6000.0, Ki=3.0e4, Kd=3.0, Kpp=1 / 0.15e5,
    # clamp (air-applied wedge collet on the piston rod; ESTIMATES)
    K_cl=60e3, F_cl=3.5, P_relief=1.6e5, d_relief=0.6e-3, pos_fault=0.6e-3, pos_fault_t=0.020, cl_engage=0.006, cl_release=0.005, cl_band=0.1e-3, cl_rel=0.3e-3, cl_rel_free=0.08e-3, cl_pos_tol=0.03e-3,
    # rod side
    Kw=1 / (1 / (200e9 * np.pi * (0.6e-3 / 2) ** 2 / 0.150) + 1 / 40e3),
    spring_F0=2.0, spring_k=100.0, c_damp=20.0, mu_sleeve=0.15,
    double_acting=False, tau_ret=0.004,
    air_trip=1.5e5,
)
for k_ in ("F_couple", "shoulder_gap", "v_screw", "lock_steady_dps"): P0.pop(k_, None)

def layout_params(lay, **kw):
    P = dict(P0, layout=lay)
    if lay == "b":
        kb, _ = rope_k(1.0e-3, 1.6); kn, _ = rope_k(0.45e-3, 0.14)
        k_str = 1 / (1 / kb + 1 / 60e3 + 1 / kn)                       # Bowden cable + coil sheath (60 kN/m est.) + neck cable
        mu, th_wrap, pre = 0.06, 1.5 * np.pi, 4.0                    # PTFE-lined sheath; 180 deg cord + 90 deg routing (ESTIMATES)
        Ff = pre * (np.exp(mu * th_wrap) - 1)
        P.update(preload=pre, k_strand=k_str, lm_deg=float(np.rad2deg(2 * Ff / k_str / P["pulley_r"])), lm_var=0.4,
                 roll_K=2 * k_str * 0.004 ** 2, roll_lm_deg=float(np.rad2deg(2 * Ff / k_str / 0.004)), roll_bl=0.1, bend_bl=0.1,
                 motor_rate=10.0, Kp=800.0, Kpp=1 / 0.5e5, brk_engage=0.008, brk_release=0.035, cl_engage=0.035, cl_release=0.008, V_dead=0.04e-6)
    P.update(kw); return P

class Drive:
    """Motor -> (dead zone: gear play + Bowden lost motion that drifts with cord posture) -> elastic transmission ->
    joint. Encoder integral loop + lost-motion feed-forward. Wrap-spring lock: spring-engaged, air-released, with
    pneumatic engage/release delays; engaged = stiff spring to the lock angle, slips above lock_tau."""
    def __init__(s, th0, K, k1r2, preload, r, bl_deg, lm_deg, tau_max, P, I, seed):
        s.th_m = s.th_m_prev = th0; s.integ = 0.0; s.K, s.k1r2, s.pre, s.r = K, k1r2, preload, r
        s.bl = np.deg2rad(bl_deg); s.lm = np.deg2rad(lm_deg); s.tau_max = tau_max; s.P = P
        s.c = 0.4 * np.sqrt(K * I); s.cl = 0.4 * np.sqrt(P["lock_K"] * I)
        s.rng = np.random.default_rng(seed); s.req = s.locked = False; s.pend = 0.0; s.th_lock = th0
        s.steady_t = 0.0; s.tau = 0.0; s.rate = th0; s.cmd_prev = th0; s.cmd_lock = th0; s.dir = 0.0; s.prev_f = th0
    def enc(s, th):
        e = th + np.deg2rad(0.1) * np.sin(2 * th + 0.7) + np.deg2rad(0.02) * s.rng.normal()
        return np.round(e / (2 * np.pi / 16384)) * (2 * np.pi / 16384)
    def step(s, cmd, th, dth, powered, allow_lock, contact, t, force_lock=False):
        P = s.P
        s.rate += (cmd - s.rate) * (DT / 0.05)
        if abs(s.rate - s.cmd_prev) < np.deg2rad(P["lock_band_deg"]): s.steady_t += DT
        else: s.steady_t = 0.0; s.cmd_prev = s.rate
        req = s.req
        if not powered or force_lock: req = True
        elif allow_lock:
            if not req and s.steady_t > P["lock_after"]: req = True; s.cmd_lock = s.rate
            rel = P["lock_release_deg"] if contact else P["lock_release_free_deg"]
            if req and abs(s.rate - s.cmd_lock) > np.deg2rad(rel): req = False; s.steady_t = 0.0; s.cmd_prev = s.rate
        else: req = False
        if req and not s.req and (force_lock or not powered): s.cmd_lock = s.rate
        s.req = req
        if s.req != s.locked:                                   # pneumatic actuation delay
            s.pend += DT
            if s.pend >= (P["brk_engage"] if s.req else P["brk_release"]):
                s.locked, s.pend = s.req, 0.0
                if s.locked: s.th_lock = th
                else: s.integ = 0.0; s.th_m = th + s.dir * s.lm / 2
        else: s.pend = 0.0
        if s.locked:
            tau = P["lock_K"] * (s.th_lock - th) - s.cl * dth
            if abs(tau) > P["lock_tau"]: s.th_lock = th + np.sign(s.th_lock - th) * P["lock_tau"] / P["lock_K"]; tau = np.sign(tau) * P["lock_tau"]
            s.th_m_prev = s.th_m; s.tau = tau; return tau
        e = s.enc(th); s.integ += P["ki"] * (cmd - e) * DT; tgt = cmd + s.integ + P["kpc"] * (cmd - e)
        if s.lm > 0:                                            # lost-motion feed-forward from the command direction
            d = (s.rate - s.prev_f) / DT; s.prev_f = s.rate
            if d > np.deg2rad(0.5): s.dir = 1.0
            elif d < -np.deg2rad(0.5): s.dir = -1.0
            tgt += s.dir * P["lm_comp"] * s.lm / 2
        if powered: s.th_m += np.clip((tgt - s.th_m) * 2 * np.pi * P["motor_bw"] * DT, -P["motor_rate"] * DT, P["motor_rate"] * DT)
        dm = (s.th_m - s.th_m_prev) / DT; s.th_m_prev = s.th_m
        bl = s.bl + s.lm * (1 + P["lm_var"] * np.sin(2 * np.pi * t / 3.0))      # cord posture changes the friction
        tau = transmission_torque(s.th_m - th, dm - dth, s.K, s.k1r2, s.pre, s.r, bl, s.c)
        s.tau = float(np.clip(tau, -s.tau_max, s.tau_max)); return s.tau

def setup(lay):
    cid = p.connect(p.DIRECT); p.setAdditionalSearchPath(pybullet_data.getDataPath()); p.setGravity(0, 0, -9.81)
    p.setTimeStep(DT); p.setPhysicsEngineParameter(numSolverIterations=30)
    flags = p.URDF_USE_SELF_COLLISION | p.URDF_USE_SELF_COLLISION_EXCLUDE_PARENT | p.URDF_USE_INERTIA_FROM_FILE
    rid = p.loadURDF(URDFS[lay], [0, 0, 0.10], useFixedBase=True, flags=flags)
    for j, c in ((J_ROLL, 5e-6), (J_BEND, 5e-6), (J_EXT, 0.0)):
        p.setJointMotorControl2(rid, j, p.VELOCITY_CONTROL, force=0); p.changeDynamics(rid, j, jointDamping=c, maxJointVelocity=500.0)
    return cid, rid

def scenario_main(seed=5):
    s = v4.scenario_main(seed)
    s["Fz"] = s["Fz"] + v4.stroke(s["t"], 6.25, -4.0)          # + one 4 N PULL-OUT scrape (spoon pull), new in v5
    s["Psup"] = np.ones_like(s["t"]); return s

def scenario_retract(kind, seed=9, side=0.0):
    k2 = "power_loss" if kind == "air_loss" else kind
    s = v4.scenario_retract(k2, seed, side); s["name"] = kind; s["power"] = np.ones_like(s["t"], bool) if kind == "air_loss" else s["power"]
    s["Psup"] = np.clip(1 - (s["t"] - s["t_event"]) / 0.03, 0, 1) if kind == "air_loss" else np.ones_like(s["t"])
    s["no_axial_trip"] = kind == "axial_breakaway"; return s

def run(scn, P, rec_every=40):
    lay = P["layout"]
    cid, rid = setup(lay); gid = p.connect(p.DIRECT); ghost = p.loadURDF(URDFS[lay], [0, 0, 0.10], useFixedBase=True, physicsClientId=gid)
    t = scn["t"]; n = t.size; rng = scn["rng"]
    pr_m = scn["pr"] + tremor(t, rng, 0.06) + rng.normal(0, 0.01, n)
    fl_m = scn["flex"] + v2.CROSSTALK * (scn["pr"] - v2.P_REST) + tremor(t, rng, 0.8) + rng.normal(0, 0.05, n)
    ab_m = scn["abd"] + tremor(t, rng, 0.5) + rng.normal(0, 0.05, n)
    nf = dict(notch=v4.BEST2["notch"], notch_q=v4.BEST2["notch_q"])
    fb, fr, fp, fpx = (TremorFilter(0, None, 0, DT, x0, **nf) for x0 in (fl_m[0], ab_m[0], pr_m[0], pr_m[0]))
    bend_i, roll_i = np.deg2rad(v2.map_bend(scn["flex"])), np.deg2rad(v2.map_roll(scn["abd"]))
    ext_i = np.where(scn["pr"] > P["p_release"], map_ext(scn["pr"]), 0.0)
    q0 = scn.get("init_ext", float(ext_i[0]))
    for j, q in ((J_ROLL, roll_i[0]), (J_BEND, bend_i[0]), (J_EXT, q0)): p.resetJointState(rid, j, q)
    M = p.calculateMassMatrix(rid, [roll_i[0], bend_i[0], q0]); r = P["pulley_r"]
    k = P.get("k_strand") or rope_k(P["cable_d"], 0.140)[0]
    bend = Drive(bend_i[0], 2 * k * r * r, k * r * r, P["preload"], r, P["bend_bl"], P["lm_deg"], P["bend_tau"], P, M[1][1], 7)
    roll = Drive(roll_i[0], P["roll_K"], None, 0, 1, P["roll_bl"], P.get("roll_lm_deg", 0.0), P["roll_tau"], P, M[0][0], 8)
    allow_lock = P["mode"] == "brake"; contact = False
    spring = lambda q: P["spring_F0"] + P["spring_k"] * max(q, 0.0)
    # ---- pneumatic extension state ----
    A = np.pi * P["bore"] ** 2 / 4; A_ann = A - np.pi * P["rod_d"] ** 2 / 4; Psup_abs = PATM + P["P_sup_g"]
    CAf, CAv = orif(P["d_fill"]), orif(P["d_vent"]); CAl, CAq = orif(P["d_line"]), orif(P["d_qev"])
    V_h = np.pi * P["hose_id"] ** 2 / 4 * P["hose_L"]; nd = max(1, int(P["hose_delay"] / DT)); ubuf = [0.0] * nd
    F0w = spring(q0) + 0.0
    x_p = q0 - CS * WO * bend_i[0] + F0w / P["Kw"]; v_p = 0.0; X0 = -1.0e-3      # piston coordinate (rod-equivalent); bottom stop at -1 mm
    Pc = PATM + F0w / A if q0 > 0 else PATM; P_h = Pc; Pr = PATM; u = 0.0; integ = 0.0
    q, dq = q0, 0.0; air_used = 0.0; ex_last = 0.0; pos_bad = 0.0; t_track = 0.0
    cl_req = cl_on = False; cl_pend = 0.0; x_lock = x_p; qf = q0; qf_prev = q0; q_steady = 0.0; q_lockcmd = q0; cl_slips = 0
    state = "PARKED" if scn["pr"][0] < P["p_release"] else "TRACK"; armed_low = state == "PARKED"; reason = "release" if armed_low else ""
    t_trig = -1.0 if armed_low else None; last_valid = 0.0; s_fl, s_ab, s_pr = fl_m[0], ab_m[0], pr_m[0]
    p_sup = p_sup_prev = pr_m[0]; Fh = []; held = (bend_i[0], roll_i[0])
    F_sens = np.zeros(3); events = []; peaks = dict(tau_b=0.0, tau_r=0.0, F_w=0.0, Pc=0.0, F_side=0.0, F_clamp=0.0)
    rec = {k_: [] for k_ in ("t", "state", "q", "bend", "roll", "bend_cmd", "roll_cmd", "tip_err", "tau_b", "tau_r", "F_w", "pr",
                             "Fz", "Fy", "Fax", "locked", "ext_i", "bend_i", "roll_i", "v_rod", "Pc", "clamp", "x_p")}
    th = (bend_i[0], 0.0); tr = (roll_i[0], 0.0)
    ls = p.getLinkState(rid, L_TIP, computeForwardKinematics=True)
    for kk in range(n):
        tk = t[kk]; powered = bool(scn["power"][kk]); Ps = PATM + P["P_sup_g"] * scn["Psup"][kk]
        if scn["valid"][kk]: s_fl, s_ab, s_pr, last_valid = fl_m[kk], ab_m[kk], pr_m[kk], tk
        pf = fp(s_pr); bc = np.deg2rad(v2.map_bend(fb(s_fl) - v2.CROSSTALK * (fpx(s_pr) - v2.P_REST))); rc = np.deg2rad(v2.map_roll(fr(s_ab)))
        p_sup += (s_pr - p_sup) * (DT / 0.003)
        axis = np.array(p.getMatrixFromQuaternion(ls[1])).reshape(3, 3)[:, 0]
        Fw = np.array([0, scn["Fy"][kk], scn["Fz"][kk]]) - scn["Fax"][kk] * axis
        Fpar = np.dot(Fw, axis); Fperp = np.linalg.norm(Fw - axis * Fpar)
        # ---------------- supervisor @ 1 kHz ----------------
        if kk % SUP == 0 and powered:
            F_sens = Fw + rng.normal(0, P["f_noise"], 3); side_s = np.linalg.norm(F_sens - axis * np.dot(F_sens, axis)); ax_s = -np.dot(F_sens, axis)
            dpdt = (p_sup - p_sup_prev) / 1e-3; p_sup_prev = p_sup
            fn = np.linalg.norm(F_sens); contact = fn > P["contact_on"] or (contact and fn > P["contact_off"])
            Fh.append(fn); Fh = Fh[-int(P["spike_win"] / 1e-3) - 1:]
            trig = None
            if state == "TRACK":
                if tk - last_valid > P["watchdog"]: trig = "signal_loss"
                elif Ps - PATM < P["air_trip"]: trig = "air_loss"
                elif side_s > P["side_trip"]: trig = "side_overforce"
                elif ax_s > P["axial_trip"] and not scn.get("no_axial_trip"): trig = "axial_overforce"
                elif len(Fh) > 2 and Fh[-1] - min(Fh) > P["spike_dF"]: trig = "force_spike"
                elif pos_bad > P["pos_fault_t"]: trig = "position_fault"
                elif p_sup < P["p_release"] or (dpdt < P["p_rate"] and p_sup < 1.5): trig = "release"
                if trig:
                    state, reason, t_trig, armed_low = "RETRACT", trig, tk, False
                    held = (th[0], tr[0]); events.append(dict(t=tk, trigger=trig))
            else:
                if state == "RETRACT" and q < P["park_tol"]: state = "PARKED"; events.append(dict(t=tk, parked=True, reason=reason))
                if p_sup < P["p_release"]: armed_low = True
                if state == "PARKED" and armed_low and pf > P["p_arm"] and tk - last_valid < P["watchdog"] and tk - t_trig > 0.3 and Ps - PATM > P["air_trip"]:
                    state, reason = "TRACK", ""; integ = 0.0; ex_last = 0.0; t_track = tk; events.append(dict(t=tk, rearmed=True))
        if not powered and state != "UNPOWERED":
            state, reason, t_trig = "UNPOWERED", "power_loss", tk; events.append(dict(t=tk, trigger="power_loss"))
        if state == "UNPOWERED" and q < P["park_tol"] and not any(e.get("parked") for e in events if e["t"] >= t_trig):
            events.append(dict(t=tk, parked=True, reason="power_loss"))
        if state in ("RETRACT", "PARKED", "UNPOWERED") and reason != "release": bc, rc = held
        # ---------------- bend + roll drives (locks need air to RELEASE: no air -> engaged) ----------------
        air_ok = Ps - PATM > 0.8e5
        fault = (state != "TRACK" and reason != "release") or not air_ok
        tb = bend.step(bc, th[0], th[1], powered, allow_lock, contact, tk, force_lock=fault and allow_lock or not air_ok)
        trq = roll.step(rc, tr[0], tr[1], powered, allow_lock, contact, tk, force_lock=fault and allow_lock or not air_ok)
        p.setJointMotorControl2(rid, J_BEND, p.TORQUE_CONTROL, force=tb); p.setJointMotorControl2(rid, J_ROLL, p.TORQUE_CONTROL, force=trq)
        # ---------------- pneumatic extension ----------------
        q_cmd = float(map_ext(pf)) if state == "TRACK" else 0.0
        qf += (q_cmd - qf) * (DT / 0.05)
        pos_bad = pos_bad + DT if (state == "TRACK" and tk - t_track > 0.3 and (cl_on or q_steady > P["lock_after"]) and abs(ex_last) > P["pos_fault"]) else 0.0
        if abs(qf - qf_prev) < P["cl_band"]: q_steady += DT
        else: q_steady = 0.0; qf_prev = qf
        want = state == "TRACK" and powered and P["mode"] == "brake"     # clamp on whenever the extension command is steady
        if want and not cl_req and q_steady > P["lock_after"] and abs(ex_last) < P["cl_pos_tol"] and abs(v_p) < 1e-3: cl_req, q_lockcmd = True, qf
        if cl_req and (not want or abs(qf - q_lockcmd) > (P["cl_rel"] if contact else P["cl_rel_free"])): cl_req = False; q_steady = 0.0; qf_prev = qf
        if cl_req and Ps - PATM < 0.8e5: cl_req = False                      # air-applied: no air -> no clamp
        if cl_req != cl_on:
            cl_pend += DT
            if cl_pend >= (P["cl_engage"] if cl_req else P["cl_release"]): cl_on, cl_pend = cl_req, 0.0; x_lock = x_p
        else: cl_pend = 0.0
        # position + pressure loop (sensors: hall on piston rod 5 um noise, chamber pressure 0.005 bar noise)
        if state == "TRACK" and powered:
            x_t = q_cmd - CS * WO * bc + spring(q_cmd) / P["Kw"]
            ex = x_t - (x_p + rng.normal(0, 5e-6)); ex_last += (ex - ex_last) * (DT / 0.01)
            if not cl_on: integ = np.clip(integ + P["Ki"] * ex * DT, -4.0, 4.0)
            F_cmd = spring(q_cmd) + P["Kp"] * ex + integ - P["Kd"] * v_p
            P_cmd = np.clip(PATM + max(F_cmd, 0.0) / A, PATM, Ps)
            u_cmd = np.clip(P["Kpp"] * (P_cmd - (Pc + rng.normal(0, 500.0))), -1.0, 1.0)
        else:
            u_cmd = -1.0                                                       # vent (vent valve is normally open)
        u += (u_cmd - u) * (DT / P["tau_valve"])
        V = P["V_dead"] + A * max(x_p - X0, 0.0)
        if lay == "a":
            m_in = mdot(Ps, Pc, CAf * max(u, 0.0)) if powered else 0.0
            m_out = mdot(Pc, PATM, CAv * (max(-u, 0.0) if powered else 1.0))
            mnet = m_in - m_out; air_used += max(m_in, 0.0) * DT
        else:
            ubuf.append(u if powered else -1.0); ud = ubuf.pop(0)            # console valve, acoustic delay
            m_hin = mdot(Ps, P_h, orif(0.8e-3) * max(ud, 0.0)); m_hout = mdot(P_h, PATM, orif(1.0e-3) * max(-ud, 0.0))
            air_used += max(m_hin, 0.0) * DT
            m_lc = mdot(P_h, Pc, CAl) if P_h >= Pc else 0.0                     # QEV inlet (check)
            qo = np.clip((Pc - P_h - P["qev_dp"]) / 0.1e5, 0.0, 1.0)
            m_q = mdot(Pc, PATM, CAq * qo)                                    # QEV exhaust, local
            P_h = max(P_h + RAIR * TAIR / V_h * (m_hin - m_hout - m_lc) * DT, PATM * 0.999)
            mnet = m_lc - m_q
        mnet -= mdot(Pc, PATM, orif(P["d_relief"]) * np.clip((Pc - PATM - P["P_relief"]) / 0.05e5, 0.0, 1.0))   # chamber relief valve = passive axial fuse
        Pc = max(Pc + GAM / V * (RAIR * TAIR * mnet - Pc * A * v_p) * DT, PATM * 0.98)
        if P["double_acting"]:
            tgt_r = Ps if (state != "TRACK" and powered) else PATM
            Pr += (tgt_r - Pr) * DT / (P["tau_ret"] if tgt_r > Pr else 0.003)
        F_w = P["Kw"] * (x_p + CS * WO * th[0] - q)
        F_air = (Pc - PATM) * A - (Pr - PATM) * A_ann
        # piston: clamp (stiff spring, slips) + implicit seal friction
        F_cl = 0.0
        if cl_on:
            F_cl = P["K_cl"] * (x_lock - x_p) - 2 * np.sqrt(P["K_cl"] * P["m_p"]) * 0.5 * v_p
            if abs(F_cl) > P["F_cl"]: x_lock = x_p + np.sign(x_lock - x_p) * P["F_cl"] / P["K_cl"]; F_cl = np.sign(F_cl) * P["F_cl"]; cl_slips += 1
        Fo = F_air - F_w + F_cl - P["c_p"] * v_p
        w1 = v_p + DT / P["m_p"] * Fo
        if abs(w1) <= DT / P["m_p"] * P["F_seal"]: v_p = 0.0
        else: v_p = w1 - DT / P["m_p"] * P["F_seal"] * np.sign(w1)
        x_p += v_p * DT
        if x_p < X0: x_p, v_p = X0, max(v_p, 0.0)
        if x_p > 6.0e-3: x_p, v_p = 6.0e-3, min(v_p, 0.0)
        # rod (as v4): implicit sleeve friction + eddy damper
        N = Fperp * (2 * max(q, 1e-4) + (SLEEVE_L - q)) / (SLEEVE_L - q)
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
        peaks["tau_b"] = max(peaks["tau_b"], abs(tb)); peaks["tau_r"] = max(peaks["tau_r"], abs(trq)); peaks["F_w"] = max(peaks["F_w"], abs(F_w))
        peaks["Pc"] = max(peaks["Pc"], Pc - PATM); peaks["F_side"] = max(peaks["F_side"], Fperp); peaks["F_clamp"] = max(peaks["F_clamp"], abs(F_cl))
        if kk % rec_every == 0:
            def gt(rr, bb, ee):
                for j, qq in ((J_ROLL, rr), (J_BEND, bb), (J_EXT, ee)): p.resetJointState(ghost, j, qq, physicsClientId=gid)
                return np.array(p.getLinkState(ghost, L_TIP, computeForwardKinematics=True, physicsClientId=gid)[0])
            tip = np.array(ls[0])
            if Fperp > 0:
                dirp = (Fw - axis * Fpar) / Fperp; Lr = max(q, 0.0); Ls = SHANK_L + SLEEVE_L
                d = Fperp * Lr ** 3 / (3 * E_ST * I_ROD) + Fperp * Ls ** 2 * (2 * Ls + 3 * Lr) / (6 * E_ST * I_SLV) \
                    + Fperp * Ls * Lr * (Ls + 2 * Lr) / (2 * E_ST * I_SLV) + GUIDE_CLEARANCE / (SLEEVE_L - q) * Lr
                tip = tip + dirp * d
            err = np.linalg.norm(tip - gt(roll_i[kk], bend_i[kk], ext_i[kk])) * 1e3
            for k_, v in (("t", tk), ("state", state), ("q", q), ("bend", th[0]), ("roll", tr[0]), ("bend_cmd", bc), ("roll_cmd", rc),
                          ("tip_err", err), ("tau_b", tb), ("tau_r", trq), ("F_w", F_w), ("pr", s_pr), ("Fz", scn["Fz"][kk]), ("Fy", scn["Fy"][kk]),
                          ("Fax", scn["Fax"][kk]), ("locked", bend.locked), ("ext_i", ext_i[kk]), ("bend_i", bend_i[kk]), ("roll_i", roll_i[kk]),
                          ("v_rod", dq), ("Pc", Pc - PATM), ("clamp", cl_on), ("x_p", x_p)):
                rec[k_].append(v)
    p.disconnect(gid); p.disconnect(cid)
    o = {k_: np.array(v) for k_, v in rec.items()}; o["peaks"] = peaks; o["P"] = P; o["air_used_Nl"] = air_used / RHO_N * 1e3; o["clamp_slip_steps"] = cl_slips
    return o, events

def eval_main(o, ev, P):
    t = o["t"]; trk = (o["state"] == "TRACK") & (t > 0.5)
    noload = (o["Fz"] == 0) & (o["Fy"] == 0) & (o["Fax"] == 0)
    free = trk & noload & ((t < 2.1) | ((t > 7.0) & (t < 8.25)))
    def win(mask): return trk & mask
    m = dict(layout=P["layout"], mode=P["mode"], tip_rms_free_mm=float(np.sqrt(np.mean(o["tip_err"][free] ** 2))), tip_max_free_mm=float(o["tip_err"][free].max()),
             bend_rms_deg=float(np.rad2deg(np.sqrt(np.mean((o["bend"] - o["bend_i"])[free] ** 2)))),
             roll_rms_deg=float(np.rad2deg(np.sqrt(np.mean((o["roll"] - o["roll_i"])[free] ** 2)))),
             ext_rms_mm=float(np.sqrt(np.mean(((o["q"] - o["ext_i"]) * 1e3)[free] ** 2))),
             tip_side_z_4N_max_mm=float(o["tip_err"][win(o["Fz"] > 0.05)].max()),
             tip_side_y_4N_max_mm=float(o["tip_err"][win(np.abs(o["Fy"]) > 0.05)].max()),
             tip_axial_3N_max_mm=float(o["tip_err"][win(o["Fax"] > 0.05)].max()),
             tip_pullout_4N_max_mm=float(o["tip_err"][win(o["Fz"] < -0.05)].max()),
             ext_during_cut_mm=float(o["q"][win(o["Fz"] > 3.99)].mean() * 1e3),
             ext_min_during_axial_mm=float(o["q"][win(o["Fax"] > 2.99)].min() * 1e3),
             ext_max_during_pull_mm=float(o["q"][win(o["Fz"] < -3.99)].max() * 1e3),
             peak_bend_tau_mNm=o["peaks"]["tau_b"] * 1e3, peak_roll_tau_mNm=o["peaks"]["tau_r"] * 1e3,
             peak_chamber_bar_g=o["peaks"]["Pc"] / 1e5, peak_wire_N=o["peaks"]["F_w"], peak_clamp_N=o["peaks"]["F_clamp"],
             air_used_Nl_10s=o["air_used_Nl"], lock_fraction_hold=float(np.mean(o["locked"][(t > 2.6) & (t < 6.5)])),
             triggers=[e for e in ev if "trigger" in e])
    m["false_triggers"] = [e for e in m["triggers"] if not (8.2 < e["t"] < 8.6 and e["trigger"] == "release")]
    return m

def eval_retract(o, ev, scn):
    te = scn["t_event"]; trg = [e for e in ev if "trigger" in e]; pk = [e for e in ev if e.get("parked")]; a = o["t"] >= te
    return dict(event=scn["name"], trigger=trg[0]["trigger"] if trg else None, detect_ms=(trg[0]["t"] - te) * 1e3 if trg else None,
                park_ms=(pk[0]["t"] - te) * 1e3 if pk else None, park_after_trigger_ms=(pk[0]["t"] - trg[0]["t"]) * 1e3 if (pk and trg) else None,
                load_at_trigger_N=float(np.interp(trg[0]["t"], o["t"], np.abs(o["Fz"]) + np.abs(o["Fax"]))) if trg else None,
                peak_rod_speed_mm_s=float(np.abs(o["v_rod"][a]).max() * 1e3), final_q_mm=float(o["q"][-1] * 1e3),
                max_q_after_event_mm=float(o["q"][a].max() * 1e3))

TESTS = [("release", 0.0), ("signal_loss", 0.0), ("power_loss", 0.0), ("air_loss", 0.0), ("power_loss", 4.0), ("release", 4.0),
         ("power_loss", -4.0), ("release", -4.0), ("release", -5.9), ("power_loss", 5.9), ("side_trip", 0.0),
         ("axial_trip", 0.0), ("axial_breakaway", 0.0), ("spike", 0.0)]
def retract_suite(P, tests=TESTS):
    res, trs = [], {}
    for kind, side in tests:
        scn = scenario_retract(kind, side=side); nm = kind + (f"{side:+g}N_side" if side else "")
        o, ev = run(scn, P, rec_every=20); r = eval_retract(o, ev, scn); r["event"] = nm; res.append(r); trs[nm] = o
    return res, trs

def collision_sweep(lay):
    cid, rid = setup(lay); hits = 0; mind = {}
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

def plots(outs, res_all, trs_all):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(4, 2, figsize=(16, 15))
    for col, lay in enumerate("ab"):
        o, m = outs[lay]; t = o["t"]
        a = ax[0, col]; a.plot(t, np.rad2deg(o["bend_i"]), "k", lw=1, label="bend intended"); a.plot(t, np.rad2deg(o["bend"]), "--", label=f"bend (RMS {m['bend_rms_deg']:.2f} deg)")
        a.plot(t, np.rad2deg(o["roll_i"]), "0.4", lw=1, label="roll intended"); a.plot(t, np.rad2deg(o["roll"]), "--", label=f"roll (RMS {m['roll_rms_deg']:.2f} deg)")
        a.fill_between(t, 0, 1, where=o["locked"], transform=a.get_xaxis_transform(), color="tab:green", alpha=0.12, label="pivot locks engaged")
        a.set_title(f"v5{lay}: {'motors in handle' if lay == 'a' else 'motors in console, Bowden drive'}"); a.legend(fontsize=7); a.set_ylabel("deg")
        a = ax[1, col]; a.plot(t, o["ext_i"] * 1e3, "k", lw=1, label="extension intended"); a.plot(t, o["q"] * 1e3, "--", label=f"rod (RMS {m['ext_rms_mm']:.3f} mm)")
        a.plot(t, o["Pc"] / 1e5, color="tab:purple", lw=0.7, label="chamber pressure [bar g]")
        a.fill_between(t, 0, 1, where=o["clamp"], transform=a.get_xaxis_transform(), color="tab:orange", alpha=0.15, label="rod clamp on")
        a.plot(t, o["Fz"], lw=0.6, label="side Z [N]"); a.plot(t, o["Fy"], lw=0.6, label="side Y [N]"); a.plot(t, o["Fax"], lw=0.6, label="axial [N]")
        a.set_ylabel("mm / bar / N"); a.legend(fontsize=7, ncol=2)
        a = ax[2, col]; a.plot(t, o["tip_err"], color="tab:red", lw=0.8)
        a.set_title(f"tip error: free RMS {m['tip_rms_free_mm']:.2f}; 4 N side {max(m['tip_side_z_4N_max_mm'], m['tip_side_y_4N_max_mm']):.2f}; 3 N axial {m['tip_axial_3N_max_mm']:.2f}; 4 N pull {m['tip_pullout_4N_max_mm']:.2f} mm", fontsize=9)
        a.axhline(0.3, ls=":", color="k"); a.set_ylim(0, 2.5); a.set_ylabel("mm"); a.set_xlabel("time [s]")
        a = ax[3, col]
        for (nm, oo), r in zip(trs_all[lay].items(), res_all[lay]):
            a.plot((oo["t"] - 0.6) * 1e3, oo["q"] * 1e3, lw=1, label=f"{nm}: {r['park_after_trigger_ms']:.0f} ms" if r["park_after_trigger_ms"] is not None else f"{nm}: NOT parked")
        a.axhline(0.2, ls=":", color="k"); a.set_xlim(-50, 500); a.set_xlabel("ms from event (ramps reach the trip later)"); a.set_ylabel("extension [mm]")
        a.legend(fontsize=6, ncol=2); a.set_title("retract tests (label = park time after trigger)")
    fig.tight_layout(); fig.savefig(os.path.join(HERE, "v5_tracking_retract.png"), dpi=90); plt.close(fig)

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--quick", action="store_true"); a = ap.parse_args()
    out, outs, res_all, trs_all = {}, {}, {}, {}
    for lay in "ab":
        P = layout_params(lay); o, ev = run(scenario_main(), P); m = eval_main(o, ev, P); outs[lay] = (o, m)
        res, trs = retract_suite(P); res_all[lay], trs_all[lay] = res, trs
        Pd = layout_params(lay, double_acting=True)
        res_d, _ = retract_suite(Pd, [("release", -4.0), ("release", -5.9), ("power_loss", -4.0)])
        out[lay] = dict(params={k_: (v if not isinstance(v, np.floating) else float(v)) for k_, v in P.items()}, main=m, retract=res,
                        retract_double_acting_pullout=res_d, collision_sweep=collision_sweep(lay))
        print(lay, json.dumps(m, default=float), flush=True)
        for r in res: print("  ", r["event"], r["trigger"], r["detect_ms"], r["park_after_trigger_ms"], round(r["max_q_after_event_mm"], 2), flush=True)
    json.dump(out, open(os.path.join(HERE, "metrics_v5.json"), "w"), indent=2, default=float)
    plots(outs, res_all, trs_all)

if __name__ == "__main__":
    main()
