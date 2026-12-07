#!/usr/bin/env python3
"""
Weak-link study for the v2 instrument (dental_instrument_v2.urdf).

What changes vs v2: the bend transmission is simulated explicitly instead of as a rigid servo.
  motor (rear, joint-equivalent angle th_m: 40 Hz position loop, 3 rad/s cap)
     -> gearhead backlash (dead zone)
     -> transmission spring K (cable loop 2*k*r^2, slack-aware; or gear/push-rod stiffness)
     -> neck_bend joint driven with TORQUE_CONTROL at dt = 0.1 ms (joint-side resonance ~350-1600 Hz)
Roll and extension stay POSITION_CONTROL (v2 best settings). Push-wire compliance and rod bending/guide play
are added to the tip in forward kinematics (quasi-static: their resonances are far above the task band).

Scenario (9 s): 0-3 s free tracking | 3-5.8 s hold at bend 20 deg, roll 30 deg, full reach (8.2 mm) with
0.5 N +Z side load 3.6-4.4 s and 0.5 N -Z 4.8-5.6 s (reversal exposes backlash) | 5.8-9 s free tracking.

  python weak_link_study.py            # budget + fix comparison, writes PNG/JSON/MD
"""
import json, os, sys
import numpy as np
import pybullet as p
import dental_neck_sim_v2 as v2
from dental_neck_sim import TremorFilter

HERE = os.path.dirname(os.path.abspath(__file__))
DT = 1e-4
J_ROLL, J_BEND, J_EXT, L_TIP = 0, 1, 2, 3
T_END = 9.0
HOLD = (3.0, 5.8); LOAD_P = (3.6, 4.4); LOAD_N = (4.8, 5.6); F_SIDE = 0.5
BEST2 = json.load(open(os.path.join(HERE, "best_config_v2.json")))

# ---------- rod / sleeve (from make_urdf_v2) ----------
ROD_D, E_STEEL, SLEEVE_L, ROD_L = 0.0012, 200e9, 0.012, 0.018
I_ROD = np.pi * ROD_D ** 4 / 64
GUIDE_CLEARANCE = 10e-6        # m diametral clearance rod/sleeve (precision ream + ground pin)

BASE = dict(name="baseline v2", cable_d=0.30e-3, pulley_r=2.5e-3, preload=4.5, backlash_deg=0.8, K=None,
            encoder=False, ki=0.0, kpc=0.0, rod=True, wire=True, tremor=True, filt=True, vcap=True, xtalk=True,
            neck_w_mm=6.0, cost="-", complexity="-", steril="-")
GEARHEAD_BL = 0.8   # deg joint-equivalent: ~1 deg micro-planetary backlash at the drum x (drum r / pulley r = 0.8)


def cable_K(d, r):
    k = v2.CABLE_E_EFF * v2.CABLE_FILL * np.pi * (d / 2) ** 2 / v2.CABLE_L
    return k, 2 * k * r * r


def signals(t, xtalk=True, tremor=True, seed=3):
    rng = np.random.default_rng(seed)
    hold = v2.smoothstep(t, HOLD[0] - 0.4, 0.4) * (1 - v2.smoothstep(t, HOLD[1], 0.4))
    flex_mov = 10 + 15 * np.sin(2 * np.pi * 0.25 * t) + 5 * np.sin(2 * np.pi * 0.6 * t + 1.0)
    abd_mov = 12 * np.sin(2 * np.pi * 0.15 * t + 0.5)
    flex_int = flex_mov * (1 - hold) + (10 + 20 / v2.GAIN_BEND) * hold        # -> bend 20 deg
    abd_int = abd_mov * (1 - hold) + (30 / v2.GAIN_ROLL) * hold                # -> roll 30 deg
    pr_int = (0.3 + 1.2 * v2.smoothstep(t, 1.0, 0.5)) * (1 - hold) + 2.9 * hold   # full reach in the hold
    def trem(a):
        x = sum(np.sin(2 * np.pi * f * t + rng.uniform(0, 6.3)) for f in rng.uniform(8, 12, 6))
        return a * x * (1 + 0.3 * np.sin(2 * np.pi * 0.4 * t)) / np.sqrt(3) if tremor else 0 * t
    nz = (lambda s: rng.normal(0, s, t.size)) if tremor else (lambda s: 0 * t)
    return dict(flex_int=flex_int, abd_int=abd_int, pr_int=pr_int, hold=hold,
                flex_meas=flex_int + (v2.CROSSTALK * (pr_int - v2.P_REST) if xtalk else 0) + trem(0.8) + nz(0.05),
                abd_meas=abd_int + trem(0.5) + nz(0.05), pr_meas=pr_int + trem(0.06) + nz(0.01))


def transmission_torque(e, de, K, k1r2, preload, r, bl, c):
    """e = th_m - th (joint-equivalent). Dead zone of width bl, then spring; a cable strand goes slack
    when the net tension exceeds 2*preload, after which only the tight strand (k*r^2) carries load."""
    h = bl / 2
    if abs(e) <= h: return 0.0
    x = e - np.sign(e) * h
    if k1r2 is not None:   # cable loop
        xs = 2 * preload * r / K
        tau = K * x if abs(x) <= xs else np.sign(x) * (K * xs + k1r2 * (abs(x) - xs))
    else:
        tau = K * x
    return tau + c * de


def run(cfg, verbose=False):
    cid, rid = v2.setup(False); p.setTimeStep(DT)
    lim = v2.limits(rid)
    gid = p.connect(p.DIRECT); ghost = p.loadURDF(v2.URDF, [0, 0, 0.10], useFixedBase=True, physicsClientId=gid)
    n = int(T_END / DT); t = np.arange(n) * DT
    s = signals(t, cfg["xtalk"], cfg["tremor"])
    bend_i, roll_i, ext_i = v2.map_bend(s["flex_int"]), v2.map_roll(s["abd_int"]), v2.map_ext(s["pr_int"])
    nf = dict(notch=BEST2["notch"], notch_q=BEST2["notch_q"]) if cfg["filt"] else dict(notch=())
    fb = TremorFilter(0, None, 0, DT, s["flex_meas"][0], **nf); fr = TremorFilter(0, None, 0, DT, s["abd_meas"][0], **nf)
    fp = TremorFilter(0, None, 0, DT, s["pr_meas"][0], **nf); fpx = TremorFilter(0, None, 0, DT, s["pr_meas"][0], **nf)
    # transmission parameters
    r = cfg["pulley_r"]
    if cfg["K"] is None:
        k, K = cable_K(cfg["cable_d"], r); k1r2 = k * r * r
    else:
        K, k1r2 = cfg["K"], None
    I_b = p.calculateMassMatrix(rid, [0.0, 0.0, 0.0])[1][1]
    c = 2 * 0.2 * np.sqrt(K * I_b)                       # light structural damping (zeta 0.2)
    bl = np.deg2rad(cfg["backlash_deg"])
    vcap = 3.0 if cfg["vcap"] else 100.0
    wm = 2 * np.pi * 40.0                                 # motor position-loop bandwidth
    for j, q in ((J_BEND, np.deg2rad(bend_i[0])), (J_ROLL, np.deg2rad(roll_i[0])), (J_EXT, ext_i[0])):
        p.resetJointState(rid, j, q)
    th_m = np.deg2rad(bend_i[0]); th_m_prev = th_m; integ = 0.0; th = th_m; dth = 0.0
    enc_rng = np.random.default_rng(7)
    rec_every = 20
    out = {k_: [] for k_ in ("t", "tip_err", "tip_defl", "tau", "ftens", "hold", "load", "bend", "bend_cmd")}
    for kk in range(n):
        tk = t[kk]
        flex = fb(s["flex_meas"][kk]) - (v2.CROSSTALK * (fpx(s["pr_meas"][kk]) - v2.P_REST) if cfg["xtalk"] else 0.0)
        bc = np.deg2rad(v2.map_bend(flex)); rc = np.deg2rad(v2.map_roll(fr(s["abd_meas"][kk])))
        ec = float(v2.map_ext(fp(s["pr_meas"][kk])))
        # ---- bend: optional joint encoder (14-bit magnetic, 0.1 deg calibration residual, 0.02 deg noise)
        if cfg["encoder"]:
            enc = th + np.deg2rad(0.1) * np.sin(2 * th + 0.7) + np.deg2rad(0.02) * enc_rng.normal()
            enc = np.round(enc / (2 * np.pi / 16384)) * (2 * np.pi / 16384)
            err = bc - enc
            integ += cfg["ki"] * err * DT
            tgt = bc + integ + cfg["kpc"] * err
        else:
            tgt = bc
        th_m += np.clip((tgt - th_m) * wm * DT, -vcap * DT, vcap * DT)
        dm = (th_m - th_m_prev) / DT; th_m_prev = th_m
        tau = transmission_torque(th_m - th, dm - dth, K, k1r2, cfg["preload"], r, bl, c)
        tau = float(np.clip(tau, -lim[J_BEND]["effort"], lim[J_BEND]["effort"]))
        p.setJointMotorControl2(rid, J_BEND, p.TORQUE_CONTROL, force=tau)
        bend_now = th
        rod_tgt = ec + v2.COUPLING_SIGN * v2.WIRE_OFFSET * (bend_now - bc)   # commanded-angle decoupling (v2 best)
        p.setJointMotorControl2(rid, J_ROLL, p.POSITION_CONTROL, targetPosition=rc, positionGain=BEST2["kp"] / 10,
                                velocityGain=BEST2["kd"], force=lim[J_ROLL]["effort"], maxVelocity=vcap)
        p.setJointMotorControl2(rid, J_EXT, p.POSITION_CONTROL, targetPosition=rod_tgt, positionGain=BEST2["ext_kp"] / 10,
                                velocityGain=BEST2["ext_kd"], force=lim[J_EXT]["effort"], maxVelocity=0.02 if cfg["vcap"] else 1.0)
        # ---- side load at the tip (world +Z then -Z)
        sgn = 1.0 if LOAD_P[0] <= tk < LOAD_P[1] else -1.0 if LOAD_N[0] <= tk < LOAD_N[1] else 0.0
        if sgn:
            ls = p.getLinkState(rid, L_TIP, computeForwardKinematics=True)
            p.applyExternalForce(rid, L_TIP, [0, 0, sgn * F_SIDE], ls[0], p.WORLD_FRAME)
        p.stepSimulation()
        sb = p.getJointState(rid, J_BEND); th, dth = sb[0], sb[1]
        if kk % rec_every == 0:
            sr, se = p.getJointState(rid, J_ROLL), p.getJointState(rid, J_EXT)
            def gt(rr, bb, ee):
                for j, q in ((J_ROLL, rr), (J_BEND, bb), (J_EXT, ee)): p.resetJointState(ghost, j, q, physicsClientId=gid)
                st = p.getLinkState(ghost, L_TIP, computeForwardKinematics=True, physicsClientId=gid)
                return np.array(st[0]), np.array(p.getMatrixFromQuaternion(st[1])).reshape(3, 3)[:, 0]
            e_act = se[0] - (se[3] / v2.K_WIRE if cfg["wire"] else 0.0)
            tip, axis = gt(sr[0], th, e_act)
            if cfg["rod"] and sgn:       # rod cantilever bending + guide-clearance tilt, perpendicular to the rod
                F = np.array([0, 0, sgn * F_SIDE]); Fp = F - axis * np.dot(F, axis)
                L_free = ROD_L - SLEEVE_L + e_act; overlap = max(SLEEVE_L - e_act, 1e-4)
                d = Fp * L_free ** 3 / (3 * E_STEEL * I_ROD)
                d += (Fp / max(np.linalg.norm(Fp), 1e-9)) * GUIDE_CLEARANCE / overlap * L_free
                tip = tip + d
            ideal, _ = gt(np.deg2rad(roll_i[kk]), np.deg2rad(bend_i[kk]), ext_i[kk])
            out["t"].append(tk); out["tip_err"].append(np.linalg.norm(tip - ideal) * 1e3)
            out["tau"].append(tau); out["ftens"].append(abs(tau) / r if cfg["K"] is None else 0.0)
            out["hold"].append(s["hold"][kk]); out["load"].append(sgn); out["bend"].append(np.rad2deg(th)); out["bend_cmd"].append(np.rad2deg(bc))
    p.disconnect(gid); p.disconnect(cid)
    o = {k_: np.array(v) for k_, v in out.items()}
    free = (o["hold"] < 0.01) & (o["t"] > 0.5)
    loaded = o["load"] != 0
    settled = loaded & (((o["t"] > LOAD_P[0] + 0.15) & (o["t"] < LOAD_P[1])) | ((o["t"] > LOAD_N[0] + 0.15) & (o["t"] < LOAD_N[1])))
    res = dict(track_rms_mm=float(np.sqrt(np.mean(o["tip_err"][free] ** 2))), track_max_mm=float(o["tip_err"][free].max()),
               load_tip_err_max_mm=float(o["tip_err"][settled].max()), load_tip_err_mean_mm=float(o["tip_err"][settled].mean()),
               peak_tau_mNm=float(np.abs(o["tau"]).max() * 1e3), peak_net_tension_N=float(o["ftens"].max()),
               K_joint_mNm_per_deg=K * 1e3 * np.pi / 180)
    return res, o


# ------------------------------- error budget -------------------------------
BUDGET = [  # (label, overrides that switch the source OFF)
    ("Cable stretch (0.3 mm rope)", dict(K=20 * cable_K(0.30e-3, 2.5e-3)[1])),
    ("Gearhead backlash (assumed 0.8 deg)", dict(backlash_deg=0.0)),
    ("Rod bending + guide play @ full reach", dict(rod=False)),
    ("Push-wire compliance", dict(wire=False)),
    ("Tremor filter (lag + residual tremor)", dict(tremor=False, filt=False)),
    ("Actuator speed cap", dict(vcap=False)),
    ("Pinky pressure crosstalk (after comp.)", dict(xtalk=False)),
]
ALL_OFF = dict(K=20 * cable_K(0.30e-3, 2.5e-3)[1], backlash_deg=0.0, rod=False, wire=False, tremor=False, filt=False, vcap=False, xtalk=False)

FIXES = [
    dict(name="A  baseline: 0.3 mm cable, r 2.5, 4.5 N lock", neck_w_mm=6.0, cost="1x", complexity="low", steril="ok (cable in sealed head)"),
    dict(name="B  0.45 mm cable", cable_d=0.45e-3, preload=6.0, neck_w_mm=6.0, cost="1x", complexity="low", steril="ok; D/d=11 -> fatigue"),
    dict(name="C  0.6 mm cable", cable_d=0.60e-3, preload=8.0, neck_w_mm=6.5, cost="1x", complexity="low", steril="ok; D/d=8 -> poor fatigue"),
    dict(name="D  pulley r 3.5 mm (0.3 cable)", pulley_r=3.5e-3, neck_w_mm=8.0, cost="1x", complexity="low", steril="ok"),
    dict(name="E  low preload 1.5 N (slack check)", preload=1.5, neck_w_mm=6.0, cost="1x", complexity="low", steril="ok"),
    dict(name="F  high preload 9 N", preload=9.0, neck_w_mm=6.0, cost="1x", complexity="low", steril="ok; more creep/friction"),
    dict(name="G  joint encoder + closed loop (0.3 cable)", encoder=True, ki=60.0, kpc=0.5, neck_w_mm=7.0, cost="+$15-40", complexity="med (magnet+sensor+wires)", steril="sensor must be sealed / autoclave-rated"),
    dict(name="H  0.45 cable + encoder", cable_d=0.45e-3, preload=6.0, encoder=True, ki=60.0, kpc=0.5, neck_w_mm=7.0, cost="+$15-40", complexity="med", steril="sealed sensor"),
    dict(name="I  micro bevel gear 1:2 + torque shaft", K=1.1, backlash_deg=0.6 + 0.4, neck_w_mm=8.0, cost="+$30-80", complexity="high (gears, concentric shaft thru roll)", steril="poor: lubricated gears in head"),
    dict(name="J  worm 20:1 at joint (self-locking)", K=5.0, backlash_deg=0.3, neck_w_mm=8.5, cost="+$40-100", complexity="high", steril="poor: lubricated worm; DLC dry-run needed"),
    dict(name="K  rigid push-rod + crank (pinned)", K=1.25, backlash_deg=0.46 + 0.8, neck_w_mm=6.5, cost="+$10-20", complexity="med (swivel at roll axis)", steril="good: no rope, few crevices"),
    dict(name="L  push-rod + flexure pivots + encoder", K=1.25, backlash_deg=0.8, encoder=True, ki=60.0, kpc=0.5, neck_w_mm=7.0, cost="+$25-60", complexity="med-high", steril="good + sealed sensor"),
]


def main():
    results = {}
    def go(label, over):
        cfg = dict(BASE, **over); r, o = run(cfg); results[label] = dict(cfg={k: v for k, v in cfg.items()}, res=r)
        print(f"{label:48s} track RMS {r['track_rms_mm']:.3f} max {r['track_max_mm']:.3f} | load max {r['load_tip_err_max_mm']:.3f} "
              f"mean {r['load_tip_err_mean_mm']:.3f} mm | tau {r['peak_tau_mNm']:.1f} mN*m T {r['peak_net_tension_N']:.2f} N | K {r['K_joint_mNm_per_deg']:.1f} mN*m/deg", flush=True)
        return r, o
    print("=== error budget ===")
    base, o_base = go("BASE (all sources on)", {})
    alloff, o_off = go("ALL sources off (servo residual)", ALL_OFF)
    budget = []
    for lab, over in BUDGET:
        r, _ = go("off: " + lab, over)
        budget.append(dict(source=lab, track_rss_mm=float(np.sqrt(max(base["track_rms_mm"] ** 2 - r["track_rms_mm"] ** 2, 0))),
                           load_mm=float(max(base["load_tip_err_max_mm"] - r["load_tip_err_max_mm"], 0))))
    budget.append(dict(source="Servo / other residual", track_rss_mm=alloff["track_rms_mm"], load_mm=alloff["load_tip_err_max_mm"]))
    print("=== fixes ===")
    fixes = []; traces = {}
    for f in FIXES:
        over = {k: v for k, v in f.items() if k not in ("name",)}
        r, o = go(f["name"], over); fixes.append(dict(f, **r)); traces[f["name"]] = o
    json.dump(dict(budget=budget, base=base, all_off=alloff, fixes=fixes, runs=results), open(os.path.join(HERE, "weak_link_results.json"), "w"), indent=2, default=float)
    plots(budget, fixes, traces)
    table(budget, fixes)


def plots(budget, fixes, traces):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(14, 5.5))
    lab = [b["source"] for b in budget]; y = np.arange(len(lab))
    ax[0].barh(y, [b["load_mm"] for b in budget], color="tab:red"); ax[0].set_yticks(y); ax[0].set_yticklabels(lab); ax[0].invert_yaxis()
    ax[0].set_xlabel("contribution to max tip error under 0.5 N side load [mm]"); ax[0].set_title("Under load (hold at full reach)")
    ax[1].barh(y, [b["track_rss_mm"] for b in budget], color="tab:blue"); ax[1].set_yticks(y); ax[1].set_yticklabels([]); ax[1].invert_yaxis()
    ax[1].set_xlabel("RSS contribution to tip tracking RMS [mm]"); ax[1].set_title("Free-motion tracking")
    for a, key in ((ax[0], "load_mm"), (ax[1], "track_rss_mm")):
        for i, b in enumerate(budget): a.text(b[key], i, f" {b[key]:.3f}", va="center", fontsize=8)
    fig.suptitle("v2 error budget (switch-one-source-off simulations)"); fig.tight_layout(); fig.savefig(os.path.join(HERE, "weak_link_error_budget.png"), dpi=110); plt.close(fig)

    fig, ax = plt.subplots(2, 1, figsize=(13, 10))
    names = [f["name"] for f in fixes]; x = np.arange(len(names)); w = 0.4
    ax[0].bar(x - w / 2, [f["load_tip_err_max_mm"] for f in fixes], w, label="max tip error under 0.5 N side load [mm]", color="tab:red")
    ax[0].bar(x + w / 2, [f["track_rms_mm"] for f in fixes], w, label="tip tracking RMS (free motion) [mm]", color="tab:blue")
    ax[0].set_xticks(x); ax[0].set_xticklabels([n_.split("  ")[0] for n_ in names]); ax[0].legend(); ax[0].set_ylabel("mm")
    ax[0].set_title("Candidate fixes: " + " | ".join(n_ for n_ in names), fontsize=6, wrap=True)
    for nm, c in ((names[0], "k"), ("G  joint encoder + closed loop (0.3 cable)", "tab:green"), ("B  0.45 mm cable", "tab:orange"),
                  ("K  rigid push-rod + crank (pinned)", "tab:purple"), ("L  push-rod + flexure pivots + encoder", "tab:cyan")):
        o = traces[nm]; ax[1].plot(o["t"], o["tip_err"], lw=0.8, color=c, label=nm)
    for a_, b_ in (LOAD_P, LOAD_N): ax[1].axvspan(a_, b_, color="tab:red", alpha=0.08)
    ax[1].set_xlabel("time [s]  (shaded: +0.5 N then -0.5 N side load at full reach)"); ax[1].set_ylabel("tip error vs intent [mm]"); ax[1].legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(HERE, "weak_link_fix_comparison.png"), dpi=110); plt.close(fig)


def table(budget, fixes):
    L = ["# Weak-link study results", "", "## Error budget", "", "| source | max tip error under 0.5 N side load [mm] | tracking RMS (RSS share) [mm] |", "|---|---|---|"]
    L += [f"| {b['source']} | {b['load_mm']:.3f} | {b['track_rss_mm']:.3f} |" for b in budget]
    L += ["", "## Fix comparison", "", "| fix | tip err under 0.5 N [mm] | tracking RMS [mm] | joint stiffness [mN·m/°] | neck width [mm] | cost | complexity | sterilisability |", "|---|---|---|---|---|---|---|---|"]
    L += [f"| {f['name']} | {f['load_tip_err_max_mm']:.3f} | {f['track_rms_mm']:.3f} | {f['K_joint_mNm_per_deg']:.1f} | {f['neck_w_mm']} | {f['cost']} | {f['complexity']} | {f['steril']} |" for f in fixes]
    open(os.path.join(HERE, "weak_link_study.md"), "w").write("\n".join(L) + "\n"); print("\n".join(L))


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--one":
        r, _ = run(dict(BASE)); print(r)
    else:
        main()
