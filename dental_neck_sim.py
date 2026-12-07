#!/usr/bin/env python3
"""
Concept simulation: pinky-cued, cable-driven 2-DOF neck for a dental hand instrument.

  pinky flexion  --(map + tremor filter)-->  neck_bend  (J1, pitch at the neck pulley, tendon drive)
  pinky abduction --(map + tremor filter)-->  neck_roll (J0, rotation about the handle axis)

Usage:
  python dental_neck_sim.py              # GUI (needs a display)
  python dental_neck_sim.py --direct     # headless, prints metrics, saves plot/frames
  python dental_neck_sim.py --direct --optimize   # Evaluator-Optimizer: compare iterations + grid search

Joint indices in dental_instrument.urdf (base link = handle, fixed = hand grip):
  -1 handle (base)      origin at the back end of the handle, +X toward patient, +Z up
   0 neck_roll  REVOLUTE axis +X at x=135 mm   limit +/-90 deg, effort 0.02 N*m, 3 rad/s
   1 neck_bend  REVOLUTE axis +Y at x=147 mm   limit +/-45 deg, effort 0.03 N*m, 3 rad/s
                (positive = tip bends DOWN; this joint carries the cable pulley, r = 2.5 mm)
   2 tip_point_joint FIXED: frame at the working end of the 25-deg angled 18 mm tip
"""
import argparse, json, os, sys, time
import numpy as np
import pybullet as p
import pybullet_data

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, "dental_instrument.urdf")
J_ROLL, J_BEND, L_TIP = 0, 1, 2
DT = 1.0 / 1000.0          # 1 kHz physics: links weigh < 3 g, so use a small step
JOINT_DAMPING = 5e-6       # N*m*s/rad. Explicit damping is only stable if c < 2*I/dt (~2e-5 here, link I ~ 1e-8 kg*m^2)

# ---------------- tendon / drive-train parameters (concept assumptions) ----------------
PULLEY_R = 0.0025          # m, cable wrap radius on the neck pulley (J1)
DRUM_R = 0.0020            # m, cable drum radius on the rotation motor (rear of handle)
CABLE_D = 0.00030          # m, 0.3 mm 7x7 stainless wire rope
CABLE_E_EFF = 70e9         # Pa, effective modulus of wire rope (lower than solid steel)
CABLE_L = 0.140            # m, drum -> neck pulley run length
CABLE_FILL = 0.60          # metallic fill factor of a stranded rope
PRELOAD_MARGIN = 1.5       # preload = margin * peak |net tension|/2 so slack side never goes slack

# ---------------- tip load: tooth-surface reaction while probing ----------------
PROBE_FORCE = 0.5          # N, upward (+Z) reaction at the tip, typical periodontal probing 0.2-0.5 N
PROBE_WINDOW = (4.0, 6.0)  # s, ramped in/out over 0.2 s

# ---------------- controller configurations (Evaluator-Optimizer iterations) ----------------
CONFIGS = {
    # v0: naive pass-through - PyBullet default gains, no tremor filter
    "v0_naive":    dict(lpf_order=0, fc=None, deadband_deg=0.0, kp=0.1, kd=1.0),
    # v1: 1st-order low-pass at 4 Hz + 0.3 deg hysteresis deadband, stiffer servo
    "v1_lpf1":     dict(lpf_order=1, fc=4.0, deadband_deg=0.3, kp=0.3, kd=1.0),
    # v2: 2nd-order Butterworth (steeper roll-off at 8-12 Hz) + smaller deadband, stiffer servo
    "v2_butter2":  dict(lpf_order=2, fc=3.0, deadband_deg=0.15, kp=0.6, kd=1.0),
    # v3: v2 left ~75 ms of group delay (lag error), so use a band-stop on the tremor band
    #     (notches at 8.8 + 11.2 Hz) + a gentler 2nd-order low-pass at 6 Hz -> far less lag at <1 Hz
    "v3_notch":    dict(lpf_order=2, fc=6.0, notch=[8.8, 11.2], notch_q=1.2, deadband_deg=0.10, kp=0.6, kd=1.0),
}
BEST_FILE = os.path.join(HERE, "best_config.json")


# =============================== pinky input model ===============================
def pinky_signals(t, seed=1):
    """Synthetic pinky kinematics (deg). Returns intended (voluntary) and measured (with tremor+noise)."""
    rng = np.random.default_rng(seed)
    # voluntary flexion around a 10 deg neutral: slow, smooth (<1 Hz) like deliberate micro-adjustments
    flex_int = 10 + 15 * np.sin(2 * np.pi * 0.25 * t) + 5 * np.sin(2 * np.pi * 0.6 * t + 1.0)
    # voluntary abduction (side-to-side) for roll
    abd_int = 12 * np.sin(2 * np.pi * 0.15 * t + 0.5)

    def tremor(amp):
        # physiological tremor: a band of components in 8-12 Hz with slow amplitude modulation
        x = np.zeros_like(t)
        for f in rng.uniform(8.0, 12.0, 6):
            x += np.sin(2 * np.pi * f * t + rng.uniform(0, 2 * np.pi))
        x *= (1 + 0.3 * np.sin(2 * np.pi * 0.4 * t)) / np.sqrt(6 / 2)  # ~unit RMS*sqrt2
        return amp * x

    flex_meas = flex_int + tremor(0.8) + rng.normal(0, 0.05, t.size)   # +0.05 deg sensor noise
    abd_meas = abd_int + tremor(0.5) + rng.normal(0, 0.05, t.size)
    return flex_int, flex_meas, abd_int, abd_meas


FLEX_NEUTRAL = 10.0   # deg of pinky flexion that maps to a straight neck
GAIN_BEND = 1.5       # neck deg per pinky deg (flexion)
GAIN_ROLL = 4.0       # neck deg per pinky deg (abduction; pinky abduction range is small)
SOFT_BEND = 40.0      # deg, software clamp 5 deg inside the +/-45 hard limit
SOFT_ROLL = 85.0      # deg, inside +/-90


def map_bend(flex_deg):
    return np.clip(GAIN_BEND * (flex_deg - FLEX_NEUTRAL), -SOFT_BEND, SOFT_BEND)

def map_roll(abd_deg):
    return np.clip(GAIN_ROLL * abd_deg, -SOFT_ROLL, SOFT_ROLL)


# =============================== tremor filter ===============================
def _biquad(kind, f0, q, dt):
    """RBJ audio-EQ cookbook biquad coefficients (b0,b1,b2), (a1,a2), normalised by a0."""
    w0 = 2 * np.pi * f0 * dt; al = np.sin(w0) / (2 * q); c = np.cos(w0)
    if kind == "lp":
        b = [(1 - c) / 2, 1 - c, (1 - c) / 2]
    else:  # notch
        b = [1, -2 * c, 1]
    a0 = 1 + al
    return np.array(b) / a0, np.array([-2 * c, 1 - al]) / a0


class Biquad:
    def __init__(self, kind, f0, q, dt, x0):
        self.b, self.a = _biquad(kind, f0, q, dt); self.xh = [x0, x0]; self.yh = [x0, x0]
    def __call__(self, x):
        y = self.b[0] * x + self.b[1] * self.xh[0] + self.b[2] * self.xh[1] - self.a[0] * self.yh[0] - self.a[1] * self.yh[1]
        self.xh = [x, self.xh[0]]; self.yh = [y, self.yh[0]]; return y


class TremorFilter:
    """Low-pass (1st order or 2nd-order Butterworth biquad) followed by a hysteresis deadband.

    The deadband holds the output still until the filtered input moves more than +/-db away,
    so residual sub-degree jitter never reaches the motor (and the cable is not dithered)."""
    def __init__(self, order, fc, deadband_deg, dt, x0=0.0, notch=(), notch_q=1.0):
        self.order, self.db = order, deadband_deg
        self.notches = [Biquad("notch", f, notch_q, dt, x0) for f in (notch or ())]
        self.y = x0; self.out = x0
        if order == 1:
            tau = 1.0 / (2 * np.pi * fc); self.a = dt / (tau + dt)
        elif order == 2:   # RBJ cookbook low-pass, Q = 1/sqrt(2) -> Butterworth
            w0 = 2 * np.pi * fc * dt; al = np.sin(w0) / (2 / np.sqrt(2)); c = np.cos(w0)
            a0 = 1 + al
            self.b = np.array([(1 - c) / 2, 1 - c, (1 - c) / 2]) / a0
            self.aa = np.array([-2 * c, 1 - al]) / a0
            self.xh = [x0, x0]; self.yh = [x0, x0]

    def __call__(self, x):
        for nf in self.notches:   # band-stop on the 8-12 Hz tremor band (little phase lag at <1 Hz)
            x = nf(x)
        if self.order == 0:
            y = x
        elif self.order == 1:
            self.y += self.a * (x - self.y); y = self.y
        else:
            y = (self.b[0] * x + self.b[1] * self.xh[0] + self.b[2] * self.xh[1]
                 - self.aa[0] * self.yh[0] - self.aa[1] * self.yh[1])
            self.xh = [x, self.xh[0]]; self.yh = [y, self.yh[0]]
        if self.db > 0:   # hysteresis deadband
            if y > self.out + self.db: self.out = y - self.db
            elif y < self.out - self.db: self.out = y + self.db
        else:
            self.out = y
        return self.out


# =============================== simulation ===============================
def setup(gui):
    cid = p.connect(p.GUI if gui else p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    p.setTimeStep(DT)
    p.setPhysicsEngineParameter(numSolverIterations=100)
    # Fixed base = handle held rigidly by the hand. Raised 0.10 m so the angled tip never touches the floor.
    flags = p.URDF_USE_SELF_COLLISION | p.URDF_USE_SELF_COLLISION_EXCLUDE_PARENT | p.URDF_USE_INERTIA_FROM_FILE
    rid = p.loadURDF(URDF, [0, 0, 0.10], useFixedBase=True, flags=flags)
    for j in (J_ROLL, J_BEND):
        # release PyBullet's default velocity motor (otherwise it brakes every joint) before our own control
        p.setJointMotorControl2(rid, j, p.VELOCITY_CONTROL, force=0)
        # NOTE: keep PyBullet's maxJointVelocity clamp HIGH. A 3 rad/s clamp on links with I ~ 5e-8 kg*m^2
        # silently absorbs external loads (velocity is clipped after integration), hiding ~98% of the
        # probing torque. The 3 rad/s actuator limit is enforced via maxVelocity in setJointMotorControl2.
        p.changeDynamics(rid, j, jointDamping=JOINT_DAMPING, maxJointVelocity=200.0)
    if gui:
        p.resetDebugVisualizerCamera(0.12, 35, -25, [0.14, 0, 0.10])
    return cid, rid


def joint_limits(rid):
    out = {}
    for j in (J_ROLL, J_BEND):
        i = p.getJointInfo(rid, j)
        out[j] = dict(name=i[1].decode(), lo=i[8], hi=i[9], effort=i[10], vmax=i[11])
    return out


def run(cfg, duration=10.0, gui=False, track_tip=True, verbose=True, seed=1):
    cid, rid = setup(gui)
    lim = joint_limits(rid)
    # ghost model in a second DIRECT client: kinematics of the *intended* pose, for tip-position error
    gid = p.connect(p.DIRECT) if track_tip else None
    if gid is not None:
        ghost = p.loadURDF(URDF, [0, 0, 0.10], useFixedBase=True, physicsClientId=gid)

    n = int(duration / DT); t = np.arange(n) * DT
    flex_int, flex_meas, abd_int, abd_meas = pinky_signals(t, seed)
    bend_ideal, roll_ideal = map_bend(flex_int), map_roll(abd_int)     # tremor-free intent (deg)
    bend_raw, roll_raw = map_bend(flex_meas), map_roll(abd_meas)       # what an unfiltered map would command

    fk = dict(notch=cfg.get("notch", ()), notch_q=cfg.get("notch_q", 1.0))
    fb = TremorFilter(cfg["lpf_order"], cfg["fc"], cfg["deadband_deg"], DT, bend_raw[0], **fk)
    fr = TremorFilter(cfg["lpf_order"], cfg["fc"], cfg["deadband_deg"], DT, roll_raw[0], **fk)
    # start at the initial target (avoid a startup step)
    p.resetJointState(rid, J_BEND, np.deg2rad(bend_raw[0])); p.resetJointState(rid, J_ROLL, np.deg2rad(roll_raw[0]))

    log = {k: np.zeros(n) for k in ("bend_cmd", "roll_cmd", "bend", "roll", "tau_bend", "tau_roll", "tip_err", "load")}
    self_contacts = 0
    for k in range(n):
        bc, rc = fb(bend_raw[k]), fr(roll_raw[k])
        log["bend_cmd"][k], log["roll_cmd"][k] = bc, rc
        for j, tgt in ((J_BEND, bc), (J_ROLL, rc)):
            p.setJointMotorControl2(rid, j, p.POSITION_CONTROL, targetPosition=np.deg2rad(tgt),
                                    positionGain=cfg["kp"], velocityGain=cfg["kd"],
                                    force=lim[j]["effort"], maxVelocity=lim[j]["vmax"])
        # tooth-surface reaction at the tip while probing (smooth ramp)
        t0, t1 = PROBE_WINDOW; tk = t[k]
        ramp = np.clip(min(tk - t0, t1 - tk) / 0.2, 0, 1)
        if ramp > 0:
            tip_pos = p.getLinkState(rid, L_TIP)[0]
            p.applyExternalForce(rid, L_TIP, [0, 0, PROBE_FORCE * ramp], tip_pos, p.WORLD_FRAME)
        log["load"][k] = PROBE_FORCE * ramp
        p.stepSimulation()
        if gui: time.sleep(DT)

        sb, sr = p.getJointState(rid, J_BEND), p.getJointState(rid, J_ROLL)
        log["bend"][k], log["roll"][k] = np.rad2deg(sb[0]), np.rad2deg(sr[0])
        log["tau_bend"][k], log["tau_roll"][k] = sb[3], sr[3]   # applied motor torque, N*m
        if k % 10 == 0:
            self_contacts += len(p.getContactPoints(rid, rid))
            if gid is not None:
                p.resetJointState(ghost, J_BEND, np.deg2rad(bend_ideal[k]), physicsClientId=gid)
                p.resetJointState(ghost, J_ROLL, np.deg2rad(roll_ideal[k]), physicsClientId=gid)
                a = np.array(p.getLinkState(rid, L_TIP, computeForwardKinematics=True)[0])
                b = np.array(p.getLinkState(ghost, L_TIP, computeForwardKinematics=True, physicsClientId=gid)[0])
                log["tip_err"][k] = np.linalg.norm(a - b) * 1000.0
        if verbose and k % 1000 == 0:
            print(f"t={tk:4.1f}s bend cmd {bc:6.2f} act {log['bend'][k]:6.2f} deg | roll cmd {rc:6.2f} "
                  f"act {log['roll'][k]:6.2f} deg | tau_b {sb[3]*1e3:6.2f} mN*m")

    # closest approach of the tip link to the handle (non-adjacent pair)
    clear = p.getClosestPoints(rid, rid, 0.05, linkIndexA=J_BEND, linkIndexB=-1)
    min_clear_mm = min(c[8] for c in clear) * 1000 if clear else float("inf")
    if gid is not None: p.disconnect(gid)
    p.disconnect(cid)
    sig = dict(t=t, flex_int=flex_int, flex_meas=flex_meas, abd_int=abd_int, abd_meas=abd_meas,
               bend_ideal=bend_ideal, roll_ideal=roll_ideal, bend_raw=bend_raw, roll_raw=roll_raw)
    m = evaluate(sig, log, lim, self_contacts, min_clear_mm)
    return m, sig, log


# =============================== evaluator ===============================
def band_rms(x, fs, f_lo=8.0, f_hi=12.0):
    x = x - np.mean(x); X = np.fft.rfft(x * np.hanning(x.size)); f = np.fft.rfftfreq(x.size, 1 / fs)
    sel = (f >= f_lo) & (f <= f_hi)
    return np.sqrt(np.sum(np.abs(X[sel]) ** 2))

def tendon(tau_bend, bend_deg):
    """Antagonistic cable pair over the neck pulley, wound on the rotation-motor drum,
    pretensioned by the translation motor (tensioner)."""
    t_net = np.abs(tau_bend) / PULLEY_R                   # N, T1 - T2 needed for the joint torque
    peak_net = float(np.max(t_net))
    preload = PRELOAD_MARGIN * peak_net / 2               # N per strand
    t_max = preload + peak_net / 2                        # N, tight-side peak tension
    area = CABLE_FILL * np.pi * (CABLE_D / 2) ** 2
    k = CABLE_E_EFF * area / CABLE_L                      # N/m, axial stiffness of one strand
    static_stretch = t_max * CABLE_L / (CABLE_E_EFF * area)   # m, tight strand total stretch (preload part is calibrated out)
    # load-induced joint compliance error: both preloaded strands share the load -> joint stiffness 2*k*r^2
    theta_load = peak_net / (2 * k * PULLEY_R)            # rad, extra deflection at the joint under peak torque
    span = np.deg2rad(np.ptp(bend_deg))
    return dict(cable_travel_mm=PULLEY_R * span * 1e3, cable_travel_full_range_mm=PULLEY_R * np.deg2rad(90) * 1e3,
                drum_rotation_deg=np.rad2deg(PULLEY_R * span / DRUM_R),
                peak_net_tension_N=peak_net, preload_per_strand_N=preload, peak_strand_tension_N=t_max,
                tensioner_force_N=2 * preload,
                drum_torque_mNm=peak_net * DRUM_R * 1e3,
                static_stretch_um=static_stretch * 1e6,
                joint_stiffness_mNm_per_deg=2 * k * PULLEY_R ** 2 * 1e3 * np.pi / 180,
                compliance_err_under_load_deg=np.rad2deg(theta_load),
                stiffness_Nmm_per_mm=CABLE_E_EFF * area / CABLE_L / 1e3)

def evaluate(sig, log, lim, self_contacts, min_clear_mm):
    fs = 1 / DT; skip = int(0.5 / DT)          # ignore first 0.5 s of filter warm-up
    m = {}
    for name, ideal, act, cmd, raw, j in (("bend", sig["bend_ideal"], log["bend"], log["bend_cmd"], sig["bend_raw"], J_BEND),
                                          ("roll", sig["roll_ideal"], log["roll"], log["roll_cmd"], sig["roll_raw"], J_ROLL)):
        e = (act - ideal)[skip:]                                  # end-to-end error vs intended motion
        es = (act - cmd)[skip:]                                   # servo error vs filtered command
        tau = np.abs(log[f"tau_{name}"])
        lo, hi = np.rad2deg(lim[j]["lo"]), np.rad2deg(lim[j]["hi"])
        m[name] = dict(rms_err_deg=float(np.sqrt(np.mean(e ** 2))), max_err_deg=float(np.max(np.abs(e))),
                       servo_rms_deg=float(np.sqrt(np.mean(es ** 2))), servo_max_deg=float(np.max(np.abs(es))),
                       tremor_atten_dB=float(20 * np.log10(band_rms(raw[skip:], fs) / max(band_rms(act[skip:], fs), 1e-12))),
                       peak_torque_mNm=float(tau.max() * 1e3), torque_limit_mNm=lim[j]["effort"] * 1e3,
                       torque_saturated_pct=float(100 * np.mean(tau >= 0.999 * lim[j]["effort"])),
                       limit_hits=int(np.sum((log[name] <= lo + 0.5) | (log[name] >= hi - 0.5))),
                       range_deg=[float(log[name].min()), float(log[name].max())])
    te = log["tip_err"][skip:][::10]
    m["tip_err_rms_mm"] = float(np.sqrt(np.mean(te ** 2))); m["tip_err_max_mm"] = float(te.max())
    load = log["load"] > 0.99 * PROBE_FORCE
    m["bend_err_under_load_max_deg"] = float(np.max(np.abs(log["bend"] - log["bend_cmd"])[load]))
    m["self_contact_points"] = self_contacts; m["min_tip_handle_clearance_mm"] = float(min_clear_mm)
    m["tendon"] = tendon(log["tau_bend"], log["bend"])
    m["score"] = m["bend"]["rms_err_deg"] + m["roll"]["rms_err_deg"] / GAIN_ROLL * GAIN_BEND  # weight per pinky-deg
    return m


# =============================== outputs ===============================
def plot(sig, log, m, path, title):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    t = sig["t"]
    fig, ax = plt.subplots(5, 1, figsize=(12, 15), sharex=True)
    ax[0].plot(t, sig["flex_meas"], lw=0.6, color="0.6", label="pinky flexion measured (with 8-12 Hz tremor)")
    ax[0].plot(t, sig["flex_int"], lw=1.2, color="k", label="pinky flexion intended")
    ax[0].set_ylabel("pinky flexion [deg]"); ax[0].legend(loc="upper right")
    ax[1].plot(t, sig["bend_raw"], lw=0.5, color="0.7", label="raw mapped target")
    ax[1].plot(t, log["bend_cmd"], lw=1.2, color="tab:orange", label="filtered target")
    ax[1].plot(t, log["bend"], lw=1.0, ls="--", color="tab:blue", label="actual neck_bend")
    ax[1].axvspan(*PROBE_WINDOW, color="tab:red", alpha=0.08, label=f"{PROBE_FORCE} N probing load")
    ax[1].set_ylabel("neck bend [deg]"); ax[1].legend(loc="upper right")
    ax[2].plot(t, sig["roll_raw"], lw=0.5, color="0.7", label="raw mapped target (abduction)")
    ax[2].plot(t, log["roll_cmd"], lw=1.2, color="tab:orange", label="filtered target")
    ax[2].plot(t, log["roll"], lw=1.0, ls="--", color="tab:green", label="actual neck_roll")
    ax[2].set_ylabel("neck roll [deg]"); ax[2].legend(loc="upper right")
    ax[3].plot(t, log["bend"] - sig["bend_ideal"], lw=0.8, label=f"bend err vs intent (RMS {m['bend']['rms_err_deg']:.2f} deg)")
    ax[3].plot(t, log["roll"] - sig["roll_ideal"], lw=0.8, label=f"roll err vs intent (RMS {m['roll']['rms_err_deg']:.2f} deg)")
    ax3b = ax[3].twinx(); tt = t[::10]; ax3b.plot(tt, log["tip_err"][::10], color="tab:red", lw=0.8, label="tip error [mm]")
    ax3b.set_ylabel("tip error [mm]", color="tab:red"); ax[3].set_ylabel("tracking error [deg]")
    ax[3].legend(loc="upper left"); ax3b.legend(loc="upper right")
    ax[4].plot(t, log["tau_bend"] * 1e3, lw=0.8, label="neck_bend torque")
    ax[4].plot(t, log["tau_roll"] * 1e3, lw=0.8, label="neck_roll torque")
    ax[4].axhline(m["bend"]["torque_limit_mNm"], color="tab:blue", ls=":", lw=0.8)
    ax[4].axhline(-m["bend"]["torque_limit_mNm"], color="tab:blue", ls=":", lw=0.8)
    ax[4].set_ylabel("joint torque [mN*m]"); ax[4].set_xlabel("time [s]"); ax[4].legend(loc="upper right")
    fig.suptitle(title); fig.tight_layout(); fig.savefig(path, dpi=110); plt.close(fig)


def render_frames(outdir, poses=((0, 0), (0, 30), (45, -20), (-60, 40))):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    cid, rid = setup(False)
    imgs = []
    for roll, bend in poses:
        p.resetJointState(rid, J_ROLL, np.deg2rad(roll)); p.resetJointState(rid, J_BEND, np.deg2rad(bend))
        view = p.computeViewMatrixFromYawPitchRoll([0.125, 0, 0.10], 0.11, 30, -20, 0, 2)
        proj = p.computeProjectionMatrixFOV(45, 4 / 3, 0.005, 1.0)
        w, h, rgb, _, _ = p.getCameraImage(800, 600, view, proj, renderer=p.ER_TINY_RENDERER,
                                          lightDirection=[1, 1, 2], shadow=0)
        img = np.reshape(rgb, (h, w, 4))[:, :, :3]
        fn = os.path.join(outdir, f"frame_roll{roll:+d}_bend{bend:+d}.png"); plt.imsave(fn, img); imgs.append((fn, img, roll, bend))
    p.disconnect(cid)
    fig, ax = plt.subplots(2, 2, figsize=(12, 9))
    for a, (fn, img, r, b) in zip(ax.flat, imgs):
        a.imshow(img); a.set_title(f"roll {r:+d} deg, bend {b:+d} deg"); a.axis("off")
    fig.tight_layout(); fn = os.path.join(outdir, "frames_montage.png"); fig.savefig(fn, dpi=90); plt.close(fig)
    return [x[0] for x in imgs] + [fn]


def summarize(name, m):
    b, r, td = m["bend"], m["roll"], m["tendon"]
    return (f"{name:16s} bend RMS {b['rms_err_deg']:.3f} max {b['max_err_deg']:.3f} deg | roll RMS {r['rms_err_deg']:.3f} "
            f"max {r['max_err_deg']:.3f} | tip RMS {m['tip_err_rms_mm']:.3f} max {m['tip_err_max_mm']:.3f} mm | "
            f"tremor att bend {b['tremor_atten_dB']:.1f} dB roll {r['tremor_atten_dB']:.1f} dB | "
            f"peak tau bend {b['peak_torque_mNm']:.2f}/{b['torque_limit_mNm']:.0f} roll {r['peak_torque_mNm']:.2f}/{r['torque_limit_mNm']:.0f} mN*m | "
            f"lim hits {b['limit_hits']+r['limit_hits']} | self-contacts {m['self_contact_points']} | score {m['score']:.3f}")


def feasible_cfg(m):
    """Design constraints: >= 20 dB tremor attenuation on both joints, no torque saturation, no limit hits."""
    return (min(m["bend"]["tremor_atten_dB"], m["roll"]["tremor_atten_dB"]) >= 20
            and m["bend"]["torque_saturated_pct"] == 0 and m["roll"]["torque_saturated_pct"] == 0
            and m["bend"]["limit_hits"] + m["roll"]["limit_hits"] == 0)


def optimize():
    results = {}
    print("=== Iterations ===")
    for name, cfg in CONFIGS.items():
        m, _, _ = run(cfg, track_tip=True, verbose=False); results[name] = (cfg, m)
        print(summarize(name, m), "" if feasible_cfg(m) else "  <- INFEASIBLE (<20 dB tremor attenuation)")
    print("=== v4 grid search (notch on/off x LPF order x fc x Q x kp x deadband) ===")
    feasible = {k: v for k, v in results.items() if feasible_cfg(v[1])}
    best = min(feasible.items(), key=lambda kv: kv[1][1]["score"])
    grid = []
    notch_sets = [((), 1.0), ((8.8, 11.2), 1.0), ((8.8, 11.2), 1.5), ((8.5, 10.0, 11.5), 1.0), ((8.5, 10.0, 11.5), 1.5),
                  ((8.3, 9.5, 10.7, 11.8), 1.5)]
    for order, fcs in ((0, (None,)), (1, (3.0, 6.0, 15.0)), (2, (2.0, 3.0, 4.0, 6.0, 15.0))):
        for fc in fcs:
            for notch, q in notch_sets:
                if order == 0 and not notch: continue
                for kp in (0.3, 1.0):
                    for db in (0.0, 0.05, 0.1):
                        grid.append(dict(lpf_order=order, fc=fc, notch=list(notch), notch_q=q, deadband_deg=db, kp=kp, kd=1.0))
    for cfg in grid:
        m, _, _ = run(cfg, track_tip=False, verbose=False)
        # constraint: keep at least 20 dB tremor attenuation on both joints, and never saturate the motor
        if feasible_cfg(m) and m["score"] < best[1][1]["score"]:
            best = ("v4_grid", (cfg, m))
    print(f"searched {len(grid)} configs")
    cfg = best[1][0]
    m, _, _ = run(cfg, track_tip=True, verbose=False); results["v4_best"] = (cfg, m)
    print("best:", cfg); print(summarize("v4_best", m))
    json.dump(cfg, open(BEST_FILE, "w"), indent=2)
    json.dump({k: dict(config=v[0], metrics=v[1]) for k, v in results.items()},
              open(os.path.join(HERE, "iterations.json"), "w"), indent=2, default=float)
    return cfg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--direct", action="store_true", help="headless DIRECT mode")
    ap.add_argument("--optimize", action="store_true", help="run Evaluator-Optimizer iterations + grid search")
    ap.add_argument("--config", default="best", help="v0_naive | v1_lpf1 | v2_butter2 | best")
    ap.add_argument("--duration", type=float, default=10.0)
    a = ap.parse_args()
    if a.optimize: optimize()
    if a.config == "best" and os.path.exists(BEST_FILE): cfg = json.load(open(BEST_FILE)); name = "best"
    else: name = a.config if a.config in CONFIGS else "v2_butter2"; cfg = CONFIGS[name]
    print(f"\nRunning config {name}: {cfg}")
    m, sig, log = run(cfg, duration=a.duration, gui=not a.direct)
    print("\n" + summarize(name, m))
    print(json.dumps(m, indent=2, default=float))
    json.dump(dict(config=cfg, metrics=m), open(os.path.join(HERE, "metrics_best.json"), "w"), indent=2, default=float)
    plot(sig, log, m, os.path.join(HERE, "neck_tracking.png"), f"Pinky-cued neck tracking ({name}: {cfg})")
    print("frames:", render_frames(HERE))


if __name__ == "__main__":
    main()
