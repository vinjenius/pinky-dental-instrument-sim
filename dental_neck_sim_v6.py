#!/usr/bin/env python3
"""
dental_neck_sim_v6.py: final, self-contained concept simulation of the pinky-cued dental hand instrument.
(No imports from the v1-v5 files; they stay untouched. Needs only numpy, pybullet, matplotlib.)

Chosen architecture (v5 layout b, finalised):
  * Handle Ø10.5 mm, ~41.3 g (estimate): only the air cylinder, rod clamp, quick-exhaust valves (QEV), sensors and
    Bowden terminations live in the handle.
  * MOTOR POD ~25 cm back on the cord (forearm/sleeve clip): bend + roll motors and all 7 micro valves, a 2 cm^3
    retract accumulator. Bowden run pod -> neck ~0.3 m (was 1.6 m from the console in v5b) => lost motion ~1 deg
    instead of ~4.3 deg, air lines 0.3 m instead of 1.8 m (faster locks/clamp, ~1 ms acoustic delay).
    (The alternative "arm" drive = console on the chair arm with a 1.0 m Bowden is kept as an option for comparison.)
  * DOUBLE-ACTING Ø7 mm extension piston (Ø3 mm rod, annulus 31.4 mm^2). Retract chamber is biased at 0.5 bar g
    while tracking and driven to supply on any fault; on power loss or air loss a normally-open dump valve connects
    the accumulator (charged through a check valve) so a PULLING load on the tip still parks it.
  * Wrap-spring pivot locks (spring-engaged / air-released) at bend and roll, air-applied wedge-collet rod clamp.

Joint indices (dental_instrument_v6.urdf, base = handle fixed in the hand; base frame at the BACK end of the handle,
+X toward the patient, +Z up):
  0 neck_roll   REVOLUTE about X, limits +/-90 deg (+/-1.5708 rad). Origin: x = H_L = 135 mm (front of handle).
                Roll Bowden pair on a Ø8 mm drum, roll encoder, wrap-spring lock.
  1 neck_bend   REVOLUTE about Y, limits +/-45 deg (+ = tip DOWN). Origin: x = NECK_L = 12 mm from the roll joint.
                0.45 mm 7x19 cable loop on a 3.0 mm-radius pulley, magnetic joint encoder, wrap-spring lock.
  2 tip_extend  PRISMATIC along the 25-deg-down tip axis. Origin: x = 5 mm (shank) in the tip_link frame, rotated
                rpy = (0, 25 deg, 0). Limits 0 .. 5.5 mm; 0 = PARKED (rod flush in the 14 mm sleeve), 5 mm working.
  3 tip_point   FIXED marker at the rod end, x = 14 mm (rod length) along the prismatic axis. Link index 3 = L_TIP.

  python dental_neck_sim_v6.py              # full run (DIRECT): URDF, pod-vs-arm check, all tests, envelope, BOM, plots
  python dental_neck_sim_v6.py --gui        # GUI: watch the main scenario (slow: 20 kHz physics)
  python dental_neck_sim_v6.py --quick      # main scenario only
All numbers marked ESTIMATE need bench confirmation (see README_v6.md "bench tests first").
"""
import argparse, csv, json, os, time
from multiprocessing import Pool
import numpy as np
import pybullet as p
import pybullet_data

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, "dental_instrument_v6.urdf")
J_ROLL, J_BEND, J_EXT, L_TIP = 0, 1, 2, 3          # joint indices == child link indices (see header)
DT, SUP = 5e-5, 20                                  # 20 kHz physics (stiff locks on ~1e-7 kg m^2 links); supervisor 1 kHz

# =============================== geometry / URDF ===============================
RHO_STEEL = 7900.0
H_L, H_R, H_MASS = 0.135, 0.00525, 0.0413           # handle 135 mm x Ø10.5 mm, 41.3 g (see BOM)
NECK_L, NECK_R = 0.012, 0.0035                      # 7 mm neck (kept): 6 mm pulley + 0.45 mm cables + lock hub
PULLEY_R, PULLEY_W = 0.0030, 0.003
TIP_ANGLE = np.deg2rad(25.0)                        # fixed contra-angle, tip bent DOWN 25 deg
SHANK_L, SHANK_R = 0.005, 0.0012
SLEEVE_L, SLEEVE_RO, SLEEVE_RI = 0.014, 0.0012, 0.000825
ROD_L, ROD_R = 0.014, 0.0008
STROKE_HW, EXT_FULL = 0.0055, 0.005
BEND_EFFORT = ROLL_EFFORT = 0.150                   # N m (> 6 N side trip x 22 mm lever)
EXT_EFFORT, EXT_VEL = 12.0, 0.50

def cyl_inertia_local(m, r, L):
    a = m * (3 * r * r + L * L) / 12.0; return np.diag([a, a, m * r * r / 2.0])
def rot_y(b):
    c, s = np.cos(b), np.sin(b); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
def rot_x(a):
    c, s = np.cos(a), np.sin(a); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
def combine(parts):
    M = sum(q[0] for q in parts); com = sum(q[0] * np.asarray(q[1]) for q in parts) / M; I = np.zeros((3, 3))
    for m, c, Ic in parts:
        d = np.asarray(c) - com; I += Ic + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return M, com, I
def inertial_xml(M, com, I):
    return (f'<inertial><origin xyz="{com[0]:.6g} {com[1]:.6g} {com[2]:.6g}" rpy="0 0 0"/><mass value="{M:.6g}"/>'
            f'<inertia ixx="{I[0,0]:.4e}" ixy="{I[0,1]:.4e}" ixz="{I[0,2]:.4e}" iyy="{I[1,1]:.4e}" iyz="{I[1,2]:.4e}" izz="{I[2,2]:.4e}"/></inertial>')

def build_urdf(path=URDF):
    Ry90, Rx90 = rot_y(np.pi / 2), rot_x(np.pi / 2)              # cylinder z-axis -> link x-axis / link y-axis
    handle = (H_MASS, [H_L / 2, 0, 0], Ry90 @ cyl_inertia_local(H_MASS, H_R, H_L) @ Ry90.T)
    nm = RHO_STEEL * np.pi * NECK_R ** 2 * NECK_L
    neck = (nm + 0.0004, [NECK_L / 2, 0, 0], Ry90 @ cyl_inertia_local(nm + 0.0004, NECK_R, NECK_L) @ Ry90.T)
    tdir = np.array([np.cos(TIP_ANGLE), 0, -np.sin(TIP_ANGLE)]); tip_start = np.array([SHANK_L, 0, 0])
    beta = np.pi / 2 + TIP_ANGLE; Rb = rot_y(beta)                 # sleeve cylinder axis along the 25-deg tip axis
    pm = RHO_STEEL * np.pi * PULLEY_R ** 2 * PULLEY_W + 0.0001
    pulley = (pm, [0, 0, 0], Rx90 @ cyl_inertia_local(pm, PULLEY_R, PULLEY_W) @ Rx90.T)
    sm = RHO_STEEL * np.pi * SHANK_R ** 2 * SHANK_L
    shank = (sm, [SHANK_L / 2, 0, 0], Ry90 @ cyl_inertia_local(sm, SHANK_R, SHANK_L) @ Ry90.T)
    slm = RHO_STEEL * np.pi * (SLEEVE_RO ** 2 - SLEEVE_RI ** 2) * SLEEVE_L; sl_c = tip_start + tdir * SLEEVE_L / 2
    sleeve = (slm, sl_c, Rb @ cyl_inertia_local(slm, SLEEVE_RO, SLEEVE_L) @ Rb.T)
    M_t, c_t, I_t = combine([pulley, shank, sleeve])
    rm = RHO_STEEL * np.pi * ROD_R ** 2 * ROD_L
    M_s, c_s, I_s = combine([(rm, [ROD_L / 2, 0, 0], Ry90 @ cyl_inertia_local(rm, ROD_R, ROD_L) @ Ry90.T)])
    M_h, c_h, I_h = combine([handle]); M_n, c_n, I_n = combine([neck])
    cyl = lambda xyz, rpy, r, l: f'<origin xyz="{xyz}" rpy="{rpy}"/><geometry><cylinder radius="{r}" length="{l}"/></geometry>'
    urdf = f'''<?xml version="1.0"?>
<!-- Dental instrument v6 (final: Bowden motor pod, double-acting pneumatic extension, pivot locks). Units m, kg.
  Base frame at BACK of handle, +X to patient, +Z up.
  J0 neck_roll  revolute  axis X, origin x=H_L (front of handle), +/-90 deg
  J1 neck_bend  revolute  axis Y, origin x=NECK_L from J0, +/-45 deg (+ = down)
  J2 tip_extend prismatic along the 25-deg tip axis (origin x=SHANK_L, rpy 0 25deg 0), 0..5.5 mm, 0 = parked flush
  J3 tip_point  fixed marker at the rod end (x=ROD_L) -->
<robot name="dental_cable_neck_instrument_v6">
  <material name="alu"><color rgba="0.72 0.74 0.78 1"/></material><material name="steel"><color rgba="0.55 0.57 0.60 1"/></material>
  <material name="pulley"><color rgba="0.85 0.55 0.15 1"/></material><material name="sleeve"><color rgba="0.30 0.30 0.35 1"/></material>
  <material name="tipc"><color rgba="0.20 0.45 0.85 1"/></material><material name="red"><color rgba="0.9 0.1 0.1 1"/></material>
  <link name="handle">{inertial_xml(M_h, c_h, I_h)}
    <visual>{cyl(f"{H_L/2} 0 0", "0 1.5708 0", H_R, H_L)}<material name="alu"/></visual>
    <collision>{cyl(f"{H_L/2} 0 0", "0 1.5708 0", H_R, H_L)}</collision></link>
  <joint name="neck_roll" type="revolute"><parent link="handle"/><child link="neck"/>
    <origin xyz="{H_L} 0 0" rpy="0 0 0"/><axis xyz="1 0 0"/>
    <limit lower="-1.5708" upper="1.5708" effort="{ROLL_EFFORT}" velocity="3.0"/><dynamics damping="5e-06" friction="0"/></joint>
  <link name="neck">{inertial_xml(M_n, c_n, I_n)}
    <visual>{cyl(f"{NECK_L/2} 0 0", "0 1.5708 0", NECK_R, NECK_L)}<material name="steel"/></visual>
    <collision>{cyl(f"{NECK_L/2} 0 0", "0 1.5708 0", NECK_R, NECK_L)}</collision></link>
  <joint name="neck_bend" type="revolute"><parent link="neck"/><child link="tip_link"/>
    <origin xyz="{NECK_L} 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-0.7854" upper="0.7854" effort="{BEND_EFFORT}" velocity="3.0"/><dynamics damping="5e-06" friction="0"/></joint>
  <link name="tip_link">{inertial_xml(M_t, c_t, I_t)}
    <visual>{cyl("0 0 0", "1.5708 0 0", PULLEY_R, PULLEY_W)}<material name="pulley"/></visual>
    <visual>{cyl(f"{SHANK_L/2} 0 0", "0 1.5708 0", SHANK_R, SHANK_L)}<material name="steel"/></visual>
    <visual>{cyl(f"{sl_c[0]:.6g} 0 {sl_c[2]:.6g}", f"0 {beta:.5f} 0", SLEEVE_RO, SLEEVE_L)}<material name="sleeve"/></visual>
    <collision>{cyl("0 0 0", "1.5708 0 0", PULLEY_R, PULLEY_W)}</collision>
    <collision>{cyl(f"{sl_c[0]:.6g} 0 {sl_c[2]:.6g}", f"0 {beta:.5f} 0", SLEEVE_RO, SLEEVE_L)}</collision></link>
  <joint name="tip_extend" type="prismatic"><parent link="tip_link"/><child link="tip_rod"/>
    <origin xyz="{tip_start[0]} 0 0" rpy="0 {TIP_ANGLE:.5f} 0"/><axis xyz="1 0 0"/>
    <limit lower="0.0" upper="{STROKE_HW}" effort="{EXT_EFFORT}" velocity="{EXT_VEL}"/><dynamics damping="0.01" friction="0"/></joint>
  <link name="tip_rod">{inertial_xml(M_s, c_s, I_s)}
    <visual>{cyl(f"{ROD_L/2} 0 0", "0 1.5708 0", ROD_R, ROD_L)}<material name="tipc"/></visual>
    <collision>{cyl(f"{ROD_L/2} 0 0", "0 1.5708 0", ROD_R, ROD_L)}</collision></link>
  <joint name="tip_point_joint" type="fixed"><parent link="tip_rod"/><child link="tip_point"/><origin xyz="{ROD_L} 0 0" rpy="0 0 0"/></joint>
  <link name="tip_point"><inertial><origin xyz="0 0 0"/><mass value="1e-6"/><inertia ixx="1e-12" ixy="0" ixz="0" iyy="1e-12" iyz="0" izz="1e-12"/></inertial>
    <visual><geometry><sphere radius="0.0007"/></geometry><material name="red"/></visual></link>
</robot>
'''
    open(path, "w").write(urdf)
    return dict(handle_g=M_h * 1e3, neck_g=M_n * 1e3, tip_link_g=M_t * 1e3, rod_g=M_s * 1e3)

# =============================== pinky interface (from v1/v2, inlined) ===============================
FLEX_NEUTRAL, GAIN_BEND, GAIN_ROLL, SOFT_BEND, SOFT_ROLL = 10.0, 1.5, 4.0, 40.0, 85.0
P_REST, P_DB, P_MAX, CROSSTALK = 0.30, 0.45, 3.0, 1.2
WIRE_OFFSET, CS = 0.0005, +1.0                      # bend->extension wire path coupling (m/rad), sign
map_bend = lambda f: np.clip(GAIN_BEND * (f - FLEX_NEUTRAL), -SOFT_BEND, SOFT_BEND)    # pinky flex [deg] -> bend [deg]
map_roll = lambda a: np.clip(GAIN_ROLL * a, -SOFT_ROLL, SOFT_ROLL)                      # pinky abduction -> roll [deg]
map_ext = lambda pr: EXT_FULL * np.clip((pr - P_DB) / (P_MAX - P_DB), 0, 1)            # pad pressure [N] -> extension [m]
def smooth(t, t0, dur):
    x = np.clip((t - t0) / dur, 0, 1); return x * x * (3 - 2 * x)

class Notch:
    """RBJ biquad notch."""
    def __init__(s, f0, q, dt, x0):
        w0 = 2 * np.pi * f0 * dt; al = np.sin(w0) / (2 * q); c = np.cos(w0); a0 = 1 + al
        s.b = np.array([1, -2 * c, 1]) / a0; s.a = np.array([-2 * c, 1 - al]) / a0; s.xh = [x0, x0]; s.yh = [x0, x0]
    def __call__(s, x):
        y = s.b[0] * x + s.b[1] * s.xh[0] + s.b[2] * s.xh[1] - s.a[0] * s.yh[0] - s.a[1] * s.yh[1]
        s.xh = [x, s.xh[0]]; s.yh = [y, s.yh[0]]; return y
class TremorFilter:
    """8.8 + 11.2 Hz notches in series (physiological tremor band), little lag below 1 Hz."""
    def __init__(s, x0, dt=DT, notch=(8.8, 11.2), q=1.5): s.n = [Notch(f, q, dt, x0) for f in notch]
    def __call__(s, x):
        for f in s.n: x = f(x)
        return x

# =============================== transmission / air helpers ===============================
def rope_k(d, L):
    """7x19 stainless rope: 70 GPa effective on 60 % metallic area (ESTIMATE). Returns (k [N/m], break load [N])."""
    A = 0.60 * np.pi * (d / 2) ** 2; return 70e9 * A / L, 1800e6 * A * 0.85

def transmission_torque(e, de, K, k1r2, preload, r, bl, c):
    """e = th_m - th (joint-equivalent). Dead zone of width bl (gear play + Bowden lost motion), then spring K; a cable
    strand goes slack beyond 2*preload, after which only the tight strand (k r^2) carries load; + damping c*de."""
    h = bl / 2
    if abs(e) <= h: return 0.0
    x = e - np.sign(e) * h
    if k1r2 is not None:
        xs = 2 * preload * r / K
        tau = K * x if abs(x) <= xs else np.sign(x) * (K * xs + k1r2 * (abs(x) - xs))
    else: tau = K * x
    return tau + c * de

PATM, GAM, RAIR, TAIR, RHO_N = 1.013e5, 1.4, 287.0, 293.0, 1.204
def mdot(Pu, Pd, CA):
    """ISO-6358-style orifice mass flow [kg/s], positive from Pu to Pd; CA = Cd * area."""
    if CA <= 0.0 or Pu == Pd: return 0.0
    s = 1.0
    if Pd > Pu: Pu, Pd, s = Pd, Pu, -1.0
    r = Pd / Pu
    if r < 0.528: return s * 2.36e-3 * CA * Pu
    return s * 9.12e-3 * CA * Pu * np.sqrt(max(r ** (2 / GAM) - r ** ((GAM + 1) / GAM), 0.0))
orif = lambda d, cd=0.8: cd * np.pi * d * d / 4

# rod / sleeve mechanics
E_ST, ROD_D = 200e9, 2 * ROD_R
I_ROD = np.pi * ROD_D ** 4 / 64; I_SLV = np.pi * ((2 * SLEEVE_RO) ** 4 - (2 * SLEEVE_RI) ** 4) / 64
GUIDE_CLEARANCE = 10e-6; M_ROD = RHO_STEEL * np.pi * ROD_R ** 2 * ROD_L

# =============================== parameters ===============================
P0 = dict(
    drive="pod", mode="brake",
    # bend / roll drive
    pulley_r=3.0e-3, bend_tau=0.150, roll_tau=0.150, bend_bl=0.1, roll_bl=0.1, ki=60.0, kpc=0.5, motor_bw=40.0, motor_rate=10.0,
    lm_comp=1.0, lm_observer=True,
    # wrap-spring locks (spring-engaged / air-released; ESTIMATES)
    lock_K=15.0, lock_tau=0.20, lock_band_deg=0.5, lock_after=0.10, lock_after_contact=0.03, lock_release_deg=1.5,
    lock_release_free_deg=0.25, contact_on=0.5, contact_off=0.3,
    # supply + double-acting piston (Ø7 bore, Ø3 rod)
    P_sup_g=2.5e5, bore=7e-3, rod_d=3e-3, m_p=1.6e-3, F_seal=0.30, c_p=0.5, V_dead=0.04e-6, V_dead_r=0.03e-6, tau_valve=0.0015,
    d_fill=0.5e-3, d_vent=1.0e-3, d_line=1.0e-3, d_qev=1.0e-3, qev_dp=0.1e5, line_id=1.0e-3, rline_id=0.8e-3,
    d_rfill=0.5e-3, d_rvent=0.6e-3, Pr_bias=1.0e5, Pr_bias_cl=1.0e5, Pr_bias_contact=1.0e5, Kpr=1 / 0.1e5,
    V_acc=2.0e-6, d_chk=0.4e-3, d_dump=0.8e-3,
    Kp=3000.0, Ki=2.0e4, Kd=2.0, Kpp=1 / 0.3e5,
    # clamp (air-applied wedge collet on the piston rod; ESTIMATES)
    K_cl=60e3, F_cl=3.5, P_relief=1.6e5, d_relief=0.6e-3, pos_fault=0.6e-3, pos_fault_t=0.020,
    cl_band=0.1e-3, clamp_on_contact=True, cl_rel=0.3e-3, cl_rel_free=0.08e-3, cl_pos_tol=0.03e-3,
    # rod side
    Kw=36162.99, spring_F0=2.0, spring_k=100.0, c_damp=20.0, mu_sleeve=0.15,
    # supervisor
    p_release=0.40, p_rate=-25.0, p_arm=0.60, side_trip=6.0, axial_trip=5.0, spike_dF=3.0, spike_win=0.020, watchdog=0.020,
    park_tol=0.0002, f_noise=0.05, air_trip=1.5e5,
)

DRIVES = {   # Bowden length, cord wrap angle, posture variation of friction, air-line length, line-fill delay of locks/clamp
    "pod": dict(L_bowden=0.30, wrap=1.0 * np.pi, lm_var=0.30, line_L=0.30, t_fill=0.010, t_vent=0.006),
    "arm": dict(L_bowden=1.00, wrap=1.5 * np.pi, lm_var=0.40, line_L=1.10, t_fill=0.025, t_vent=0.008),
}
def params(drive="pod", **kw):
    P = dict(P0, drive=drive); D = DRIVES[drive]
    kb, _ = rope_k(1.0e-3, D["L_bowden"]); kn, _ = rope_k(0.45e-3, 0.14); ksh = 60e3 * 1.6 / D["L_bowden"]   # sheath 60 kN/m @1.6 m (EST.)
    k = 1 / (1 / kb + 1 / ksh + 1 / kn)
    mu, pre = 0.06, 4.0                                     # PTFE-lined coil sheath; 4 N preload (ESTIMATES)
    Ff = pre * (np.exp(mu * D["wrap"]) - 1)                 # capstan friction
    P.update(k_strand=k, preload=pre, lm_deg=float(np.rad2deg(2 * Ff / k / P["pulley_r"])), roll_lm_deg=float(np.rad2deg(2 * Ff / k / 0.004)),
             roll_K=2 * k * 0.004 ** 2, lm_var=D["lm_var"], line_L=D["line_L"], line_delay=D["line_L"] / 343 + 0.0005,
             brk_release=D["t_fill"], brk_engage=D["t_vent"], cl_engage=D["t_fill"], cl_release=D["t_vent"])
    P.update(kw); return P

# =============================== drives ===============================
class Drive:
    """Motor (joint-equivalent angle th_m, 40 Hz loop + rate cap) -> dead zone (gear play + Bowden lost motion that
    drifts with cord posture) -> elastic cable -> joint. Joint-encoder integral loop. Lost-motion feed-forward from
    the command direction, with an ONLINE OBSERVER (dual encoder: motor + joint) that re-estimates the dead zone while
    moving, so posture changes of the cord do not leave a reversal error. Wrap-spring lock with air delays."""
    def __init__(s, th0, K, k1r2, preload, r, bl_deg, lm_deg, tau_max, P, I, seed, locked=False):
        s.th_m = s.th_m_prev = th0; s.integ = 0.0; s.K, s.k1r2, s.pre, s.r = K, k1r2, preload, r
        s.bl = np.deg2rad(bl_deg); s.lm = np.deg2rad(lm_deg); s.lm_hat = s.lm; s.tau_max = tau_max; s.P = P
        s.c = 0.4 * np.sqrt(K * I); s.cl = 0.4 * np.sqrt(P["lock_K"] * I)
        s.rng = np.random.default_rng(seed); s.req = s.locked = locked; s.pend = 0.0; s.th_lock = th0
        s.steady_t = 0.0; s.tau = 0.0; s.rate = th0; s.cmd_prev = th0; s.cmd_lock = th0; s.dir = 0.0; s.prev_f = th0; s.dir_t = 0.0
    def enc(s, th):
        e = th + np.deg2rad(0.1) * np.sin(2 * th + 0.7) + np.deg2rad(0.02) * s.rng.normal()
        return np.round(e / (2 * np.pi / 16384)) * (2 * np.pi / 16384)
    def step(s, cmd, th, dth, powered, allow_lock, contact, t, force_lock=False):
        P = s.P
        s.rate += (cmd - s.rate) * (DT / 0.05)                         # 50 ms low-passed command
        if abs(s.rate - s.cmd_prev) < np.deg2rad(P["lock_band_deg"]): s.steady_t += DT
        else: s.steady_t = 0.0; s.cmd_prev = s.rate
        req = s.req
        if not powered or force_lock: req = True
        elif allow_lock:
            la = P["lock_after_contact"] if contact else P["lock_after"]   # pre-engage quickly when the shank senses load
            if not req and s.steady_t > la: req = True; s.cmd_lock = s.rate
            rel = P["lock_release_deg"] if contact else P["lock_release_free_deg"]
            if req and abs(s.rate - s.cmd_lock) > np.deg2rad(rel): req = False; s.steady_t = 0.0; s.cmd_prev = s.rate
        else: req = False
        if req and not s.req and (force_lock or not powered): s.cmd_lock = s.rate
        s.req = req
        if s.req != s.locked:                                          # pneumatic actuation delay (line fill / vent)
            s.pend += DT
            if s.pend >= (P["brk_engage"] if s.req else P["brk_release"]):
                s.locked, s.pend = s.req, 0.0
                if s.locked: s.th_lock = th
                else: s.integ = 0.0; s.th_m = th + s.dir * s.lm_hat / 2
        else: s.pend = 0.0
        if s.locked:
            tau = P["lock_K"] * (s.th_lock - th) - s.cl * dth
            if abs(tau) > P["lock_tau"]: s.th_lock = th + np.sign(s.th_lock - th) * P["lock_tau"] / P["lock_K"]; tau = np.sign(tau) * P["lock_tau"]
            s.th_m_prev = s.th_m; s.tau = tau; return tau
        e = s.enc(th); s.integ += P["ki"] * (cmd - e) * DT; tgt = cmd + s.integ + P["kpc"] * (cmd - e)
        if s.lm > 0:
            d = (s.rate - s.prev_f) / DT; s.prev_f = s.rate
            nd = 1.0 if d > np.deg2rad(0.5) else (-1.0 if d < -np.deg2rad(0.5) else s.dir)
            if nd != s.dir: s.dir, s.dir_t = nd, 0.0
            else: s.dir_t += DT
            if P["lm_observer"] and s.dir_t > 0.06 and abs(d) > np.deg2rad(3.0):
                # moving steadily one way: |th_m - th| = (gear play + lost motion)/2 + tau/K  ->  re-estimate lost motion
                est = 2 * (abs(s.th_m - e) - abs(s.tau) / s.K) - s.bl
                s.lm_hat += (np.clip(est, 0.3 * s.lm, 2.5 * s.lm) - s.lm_hat) * (DT / 0.10)
            tgt += s.dir * P["lm_comp"] * s.lm_hat / 2
        if powered: s.th_m += np.clip((tgt - s.th_m) * 2 * np.pi * P["motor_bw"] * DT, -P["motor_rate"] * DT, P["motor_rate"] * DT)
        dm = (s.th_m - s.th_m_prev) / DT; s.th_m_prev = s.th_m
        bl = s.bl + s.lm * (1 + P["lm_var"] * np.sin(2 * np.pi * t / 3.0))     # cord posture changes the Bowden friction
        tau = transmission_torque(s.th_m - th, dm - dth, s.K, s.k1r2, s.pre, s.r, bl, s.c)
        s.tau = float(np.clip(tau, -s.tau_max, s.tau_max)); return s.tau

# =============================== pybullet setup ===============================
def setup(gui=False):
    cid = p.connect(p.GUI if gui else p.DIRECT); p.setAdditionalSearchPath(pybullet_data.getDataPath()); p.setGravity(0, 0, -9.81)
    p.setTimeStep(DT); p.setPhysicsEngineParameter(numSolverIterations=30)
    flags = p.URDF_USE_SELF_COLLISION | p.URDF_USE_SELF_COLLISION_EXCLUDE_PARENT | p.URDF_USE_INERTIA_FROM_FILE
    rid = p.loadURDF(URDF, [0, 0, 0.10], useFixedBase=True, flags=flags)        # handle held at 10 cm, fixed base
    for j, c in ((J_ROLL, 5e-6), (J_BEND, 5e-6), (J_EXT, 0.0)):
        p.setJointMotorControl2(rid, j, p.VELOCITY_CONTROL, force=0)             # disable default motors -> TORQUE_CONTROL
        p.changeDynamics(rid, j, jointDamping=c, maxJointVelocity=500.0)
    if gui: p.resetDebugVisualizerCamera(0.09, 35, -20, [0.15, 0, 0.095])
    return cid, rid

# =============================== scenarios ===============================
def tremor(t, rng, a):
    x = sum(np.sin(2 * np.pi * f * t + rng.uniform(0, 6.3)) for f in rng.uniform(8, 12, 6))
    return a * x * (1 + 0.3 * np.sin(2 * np.pi * 0.4 * t)) / np.sqrt(3)
def stroke(t, t0, F, rise=0.08, hold=0.25):
    return F * (smooth(t, t0, rise) - smooth(t, t0 + rise + hold, rise))
W_SIDE, W_AX, W_PULL = 4.0, 3.0, 4.0
def scenario_main(seed=5):
    """10 s: free motion, then hold bend +20 / roll +30 deg at 5 mm and cut: 2 vertical 4 N scrapes, 2 lateral 4 N,
    2 axial 3 N pushes, one 4 N PULL-OUT (spoon pull), free motion, release (8.3 s), re-press (9.0 s)."""
    t = np.arange(int(10.0 / DT)) * DT; rng = np.random.default_rng(seed)
    hold = smooth(t, 2.1, 0.4) * (1 - smooth(t, 6.7, 0.4))
    flex = (10 + 15 * np.sin(2 * np.pi * 0.25 * t) + 5 * np.sin(2 * np.pi * 0.6 * t + 1)) * (1 - hold) + (10 + 20 / GAIN_BEND) * hold
    abd = 12 * np.sin(2 * np.pi * 0.15 * t + 0.5) * (1 - hold) + (30 / GAIN_ROLL) * hold
    pr = 0.3 + 1.2 * smooth(t, 0.6, 0.5) + 1.5 * smooth(t, 1.8, 0.4) - 1.0 * smooth(t, 7.0, 0.4) - 1.7 * smooth(t, 8.3, 0.08) + 1.0 * smooth(t, 9.0, 0.4)
    Fz = sum(stroke(t, t0, W_SIDE) for t0 in (2.8, 3.4)) + stroke(t, 6.25, -W_PULL)
    Fy = sum(stroke(t, t0, W_SIDE) for t0 in (4.0, 4.6)); Fax = sum(stroke(t, t0, W_AX) for t0 in (5.2, 5.8))
    one = np.ones_like(t)
    return dict(t=t, flex=flex, abd=abd, pr=pr, Fz=Fz, Fy=Fy, Fax=Fax, valid=one > 0, power=one > 0, Psup=one, rng=rng, name="main")

def scenario_retract(kind, side=0.0, load_at_t0=False, seed=9):
    """Hold at bend +20 / roll +30 / 5 mm. A side load (Fz; negative = PULL-OUT along the tip) is applied either from
    t = 0 (before locks/clamp engage: the v5 inconclusive case) or ramped in at 0.25-0.33 s (realistic). Event at 0.8 s."""
    t = np.arange(int(1.4 / DT)) * DT; rng = np.random.default_rng(seed); te = 0.8; z = 0 * t
    flex = z + 10 + 20 / GAIN_BEND; abd = z + 30 / GAIN_ROLL; pr = z + 3.0
    # load_at_t0: False = ramped in at 0.25 s after the hold has settled; "ramp" = 0 -> full over the first 100 ms (slower than the 3 N / 20 ms spike trip) (touching a
    # tooth while the clamp / locks are still open); "step" = full load at t = 0 (impact, worst case)
    prof = {False: smooth(t, 0.25, 0.08), "ramp": smooth(t, 0.0, 0.10), "step": np.ones_like(t)}[load_at_t0]
    Fz = z + side * prof; Fy = z.copy(); Fax = z.copy()
    valid = np.ones_like(t, bool); power = np.ones_like(t, bool); Psup = np.ones_like(t)
    if kind == "release": pr = 3.0 - 2.75 * smooth(t, te, 0.05)
    elif kind == "side_trip": Fz = Fz + 8.0 * np.clip((t - te) / 0.4, 0, 1)
    elif kind in ("axial_trip", "axial_yield"): Fax = 8.0 * np.clip((t - te) / 0.4, 0, 1)
    elif kind == "spike": Fz = Fz + np.where(t >= te, 4.0, 0.0)
    elif kind == "signal_loss": valid = t < te
    elif kind == "power_loss": power = t < te
    elif kind == "air_loss": Psup = np.clip(1 - (t - te) / 0.03, 0, 1)
    return dict(t=t, flex=flex, abd=abd, pr=pr, Fz=Fz, Fy=Fy, Fax=Fax, valid=valid, power=power, Psup=Psup, rng=rng,
                name=kind, t_event=te, init_ext=EXT_FULL, no_axial_trip=(kind == "axial_yield"))

# =============================== simulation ===============================
def run(scn, P, rec_every=40, gui=False):
    cid, rid = setup(gui); gid = p.connect(p.DIRECT)
    ghost = p.loadURDF(URDF, [0, 0, 0.10], useFixedBase=True, physicsClientId=gid)     # kinematic twin for the INTENDED tip
    t = scn["t"]; n = t.size; rng = scn["rng"]
    pr_m = scn["pr"] + tremor(t, rng, 0.06) + rng.normal(0, 0.01, n)
    fl_m = scn["flex"] + CROSSTALK * (scn["pr"] - P_REST) + tremor(t, rng, 0.8) + rng.normal(0, 0.05, n)
    ab_m = scn["abd"] + tremor(t, rng, 0.5) + rng.normal(0, 0.05, n)
    fb, fr, fp, fpx = (TremorFilter(x0) for x0 in (fl_m[0], ab_m[0], pr_m[0], pr_m[0]))
    bend_i, roll_i = np.deg2rad(map_bend(scn["flex"])), np.deg2rad(map_roll(scn["abd"]))
    ext_i = np.where(scn["pr"] > P["p_release"], map_ext(scn["pr"]), 0.0)
    q0 = scn.get("init_ext", float(ext_i[0]))
    for j, q in ((J_ROLL, roll_i[0]), (J_BEND, bend_i[0]), (J_EXT, q0)): p.resetJointState(rid, j, q)
    M = p.calculateMassMatrix(rid, [roll_i[0], bend_i[0], q0]); r = P["pulley_r"]; k = P["k_strand"]
    bend = Drive(bend_i[0], 2 * k * r * r, k * r * r, P["preload"], r, P["bend_bl"], P["lm_deg"], P["bend_tau"], P, M[1][1], 7)
    roll = Drive(roll_i[0], P["roll_K"], None, 0, 1, P["roll_bl"], P["roll_lm_deg"], P["roll_tau"], P, M[0][0], 8)
    allow_lock = P["mode"] == "brake"; contact = False
    spring = lambda q: P["spring_F0"] + P["spring_k"] * max(q, 0.0)
    # ---- pneumatics: pod valves -> 0.3 m lines -> handle (QEV on the extend side) -> double-acting cylinder ----
    A = np.pi * P["bore"] ** 2 / 4; A_ann = A - np.pi * P["rod_d"] ** 2 / 4; X_END = 6.0e-3; X0 = -1.0e-3
    CAf, CAv, CAl, CAq = orif(P["d_fill"]), orif(P["d_vent"]), orif(P["d_line"]), orif(P["d_qev"])
    V_h = np.pi * P["line_id"] ** 2 / 4 * P["line_L"]; V_rl = np.pi * P["rline_id"] ** 2 / 4 * P["line_L"]
    nd = max(1, int(P["line_delay"] / DT)); ubuf = [0.0] * nd
    F0w = spring(q0); Prb = PATM + P["Pr_bias"]
    x_p = q0 - CS * WO_ * bend_i[0] + F0w / P["Kw"]; v_p = 0.0
    Pc = PATM + (F0w + P["Pr_bias"] * A_ann) / A if q0 > 0 else PATM; P_h = Pc
    Pr = Prb if q0 > 0 else PATM + P["P_sup_g"]; Pacc = PATM + P["P_sup_g"]
    u = 0.0; ur = 0.0; integ = 0.0; dump_open = False
    q, dq = q0, 0.0; air_used = 0.0; ex_last = 0.0; pos_bad = 0.0; t_track = 0.0
    cl_req = cl_on = False; contact_t = 0.0; cl_pend = 0.0; x_lock = x_p; qf = q0; qf_prev = q0; q_steady = 0.0; q_lockcmd = q0; cl_slips = 0
    state = "PARKED" if scn["pr"][0] < P["p_release"] else "TRACK"; armed_low = state == "PARKED"; reason = "release" if armed_low else ""
    t_trig = -1.0 if armed_low else None; last_valid = 0.0; s_fl, s_ab, s_pr = fl_m[0], ab_m[0], pr_m[0]
    p_sup = p_sup_prev = pr_m[0]; Fh = []; held = (bend_i[0], roll_i[0])
    events = []; peaks = dict(tau_b=0.0, tau_r=0.0, F_w=0.0, Pc=0.0, F_side=0.0, F_clamp=0.0)
    rec = {k_: [] for k_ in ("t", "state", "q", "bend", "roll", "tip_err", "tau_b", "tau_r", "F_w", "pr", "Fz", "Fy", "Fax", "locked",
                             "ext_i", "bend_i", "roll_i", "v_rod", "Pc", "Pr", "Pacc", "clamp", "x_p", "lm_hat")}
    th = (bend_i[0], 0.0); tr = (roll_i[0], 0.0)
    ls = p.getLinkState(rid, L_TIP, computeForwardKinematics=True); trail = None
    for kk in range(n):
        tk = t[kk]; powered = bool(scn["power"][kk]); Ps = PATM + P["P_sup_g"] * scn["Psup"][kk]
        if scn["valid"][kk]: s_fl, s_ab, s_pr, last_valid = fl_m[kk], ab_m[kk], pr_m[kk], tk
        pf = fp(s_pr); bc = np.deg2rad(map_bend(fb(s_fl) - CROSSTALK * (fpx(s_pr) - P_REST))); rc = np.deg2rad(map_roll(fr(s_ab)))
        p_sup += (s_pr - p_sup) * (DT / 0.003)
        axis = np.array(p.getMatrixFromQuaternion(ls[1])).reshape(3, 3)[:, 0]          # tip axis (world) = link-3 x axis
        Fw = np.array([0, scn["Fy"][kk], scn["Fz"][kk]]) - scn["Fax"][kk] * axis       # tooth reaction on the tip
        Fpar = np.dot(Fw, axis); Fperp = np.linalg.norm(Fw - axis * Fpar)
        # ---------------- supervisor @ 1 kHz (shank strain gauge, pad sensor, supply pressure sensor) ----------------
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
        # ---------------- clamp logic ----------------
        q_cmd = float(map_ext(pf)) if state == "TRACK" else 0.0
        qf += (q_cmd - qf) * (DT / 0.05)
        pos_bad = pos_bad + DT if (state == "TRACK" and tk - t_track > 0.3 and (cl_on or q_steady > P["lock_after"]) and abs(ex_last) > P["pos_fault"]) else 0.0
        if abs(qf - qf_prev) < P["cl_band"]: q_steady += DT
        else: q_steady = 0.0; qf_prev = qf
        want = state == "TRACK" and powered and P["mode"] == "brake"
        la = P["lock_after_contact"] if contact else P["lock_after"]
        if want and not cl_req and q_steady > la and abs(ex_last) < (P["cl_pos_tol"] * (4 if contact else 1)) and abs(v_p) < 1e-3: cl_req, q_lockcmd = True, qf
        # v6 fix for "load arrives before the clamp is set": within 50 ms of contact onset the clamp is requested at once
        # (no steadiness / position-tolerance wait); if the rod was already pushed > pos_fault the supervisor retracts
        contact_t = contact_t + DT if contact else 0.0
        if want and not cl_req and P["clamp_on_contact"] and 0 < contact_t < 0.05 and abs(ex_last) < P["pos_fault"]: cl_req, q_lockcmd = True, qf
        if cl_req and (not want or abs(qf - q_lockcmd) > (P["cl_rel"] if contact else P["cl_rel_free"])): cl_req = False; q_steady = 0.0; qf_prev = qf
        if cl_req and Ps - PATM < 0.8e5: cl_req = False                      # air-applied: no air -> no clamp
        if cl_req != cl_on:
            cl_pend += DT
            if cl_pend >= (P["cl_engage"] if cl_req else P["cl_release"]): cl_on, cl_pend = cl_req, 0.0; x_lock = x_p
        else: cl_pend = 0.0
        # ---------------- valve commands (pod) ----------------
        # u  : extend side, proportional fill (NC) / vent (NO, open when de-energised) ; QEV in the handle dumps locally
        # ur : retract side, fill (NC) / vent (NC) -> blocked when de-energised
        # dump: accumulator -> retract chamber, NORMALLY OPEN (energised = closed)
        sup_ok = Ps - PATM > P["air_trip"]
        if state == "TRACK" and powered:
            x_t = q_cmd - CS * WO_ * bc + spring(q_cmd) / P["Kw"]
            ex = x_t - (x_p + rng.normal(0, 5e-6)); ex_last += (ex - ex_last) * (DT / 0.01)
            if not cl_on: integ = np.clip(integ + P["Ki"] * ex * DT, -4.0, 4.0)
            F_cmd = spring(q_cmd) + (Pr - PATM) * A_ann + P["Kp"] * ex + integ - P["Kd"] * v_p
            P_cmd = np.clip(PATM + max(F_cmd, 0.0) / A, PATM, Ps)
            u_cmd = np.clip(P["Kpp"] * (P_cmd - (Pc + rng.normal(0, 500.0))), -1.0, 1.0)
            # retract-side bias: stiffens free motion; dropped when the shank feels load before the clamp is set (push capacity)
            Pr_t = PATM + (P["Pr_bias_cl"] if cl_on else (P["Pr_bias_contact"] if contact else P["Pr_bias"]))
            ur_cmd = np.clip(P["Kpr"] * (Pr_t - (Pr + rng.normal(0, 500.0))), -1.0, 1.0) if sup_ok else 0.0
            dump_open = not sup_ok
        elif powered:
            u_cmd = -1.0
            ur_cmd = 1.0 if (sup_ok and Ps > Pr) else 0.0                    # drive home from supply
            dump_open = state == "RETRACT" or not sup_ok                     # + accumulator until parked; recharge when parked
        else:
            u_cmd, ur_cmd, dump_open = -1.0, 0.0, True
        u += (u_cmd - u) * (DT / P["tau_valve"]); ur += (ur_cmd - ur) * (DT / P["tau_valve"])
        # ---------------- extend side: pod valve -> line (delay + volume) -> QEV -> chamber ----------------
        V = P["V_dead"] + A * max(x_p - X0, 0.0)
        ubuf.append(u if powered else -1.0); ud = ubuf.pop(0)
        m_hin = mdot(Ps, P_h, CAf * max(ud, 0.0)); m_hout = mdot(P_h, PATM, CAv * max(-ud, 0.0)); air_used += max(m_hin, 0.0) * DT
        m_lc = mdot(P_h, Pc, CAl) if P_h >= Pc else 0.0                       # QEV inlet (check)
        m_q = mdot(Pc, PATM, CAq * np.clip((Pc - P_h - P["qev_dp"]) / 0.1e5, 0.0, 1.0))
        P_h = max(P_h + RAIR * TAIR / V_h * (m_hin - m_hout - m_lc) * DT, PATM * 0.999)
        mnet = m_lc - m_q - mdot(Pc, PATM, orif(P["d_relief"]) * np.clip((Pc - PATM - P["P_relief"]) / 0.05e5, 0.0, 1.0))  # relief = axial fuse
        Pc = max(Pc + GAM / V * (RAIR * TAIR * mnet - Pc * A * v_p) * DT, PATM * 0.98)
        # ---------------- retract side: pod fill/vent + accumulator dump -> 0.3 m line -> annulus ----------------
        Vr = P["V_dead_r"] + V_rl + A_ann * max(X_END - x_p, 0.0)
        m_rin = mdot(Ps, Pr, orif(P["d_rfill"]) * max(ur, 0.0)) if powered else 0.0
        m_rout = mdot(Pr, PATM, orif(P["d_rvent"]) * max(-ur, 0.0)) if powered else 0.0
        m_dump = mdot(Pacc, Pr, orif(P["d_dump"])) if dump_open else 0.0
        m_chk = mdot(Ps, Pacc, orif(P["d_chk"])) if Ps > Pacc else 0.0       # check valve: accumulator only charges
        air_used += max(m_rin, 0.0) * DT + m_chk * DT
        Pacc = Pacc + RAIR * TAIR / P["V_acc"] * (m_chk - m_dump) * DT
        Pr = max(Pr + GAM / Vr * (RAIR * TAIR * (m_rin - m_rout + m_dump) + Pr * A_ann * v_p) * DT, PATM * 0.98)
        # ---------------- piston: air + clamp (stiff spring, slips) + implicit seal friction ----------------
        F_w = P["Kw"] * (x_p + CS * WO_ * th[0] - q)                          # push-pull wire (tension pulls the rod home)
        F_air = (Pc - PATM) * A - (Pr - PATM) * A_ann
        F_cl = 0.0
        if cl_on:
            F_cl = P["K_cl"] * (x_lock - x_p) - 2 * np.sqrt(P["K_cl"] * P["m_p"]) * 0.5 * v_p
            if abs(F_cl) > P["F_cl"]: x_lock = x_p + np.sign(x_lock - x_p) * P["F_cl"] / P["K_cl"]; F_cl = np.sign(F_cl) * P["F_cl"]; cl_slips += 1
        Fo = F_air - F_w + F_cl - P["c_p"] * v_p
        w1 = v_p + DT / P["m_p"] * Fo
        v_p = 0.0 if abs(w1) <= DT / P["m_p"] * P["F_seal"] else w1 - DT / P["m_p"] * P["F_seal"] * np.sign(w1)
        x_p += v_p * DT
        if x_p < X0: x_p, v_p = X0, max(v_p, 0.0)
        if x_p > X_END: x_p, v_p = X_END, min(v_p, 0.0)
        # ---------------- rod: sleeve friction with drawer-effect pinch + eddy damper (implicit) ----------------
        Nn = Fperp * (2 * max(q, 1e-4) + (SLEEVE_L - q)) / (SLEEVE_L - q)
        F_oth = F_w - spring(q) + Fpar
        v1 = dq + DT / M_ROD * F_oth; fmax = P["mu_sleeve"] * Nn
        if abs(v1) <= DT / M_ROD * fmax: F_f = -M_ROD * v1 / DT; vb = 0.0
        else: F_f = -fmax * np.sign(v1); vb = v1 + DT / M_ROD * F_f
        v3 = vb / (1 + DT * P["c_damp"] / M_ROD); F_d = M_ROD * (v3 - vb) / DT
        p.setJointMotorControl2(rid, J_EXT, p.TORQUE_CONTROL, force=float(np.clip(F_w - spring(q) + F_f + F_d, -60, 60)))
        if np.any(Fw): p.applyExternalForce(rid, L_TIP, Fw.tolist(), ls[0], p.WORLD_FRAME)
        p.stepSimulation()
        sb, sr, se = p.getJointState(rid, J_BEND), p.getJointState(rid, J_ROLL), p.getJointState(rid, J_EXT)
        th, tr, q, dq = (sb[0], sb[1]), (sr[0], sr[1]), se[0], se[1]
        ls = p.getLinkState(rid, L_TIP, computeForwardKinematics=True)
        peaks["tau_b"] = max(peaks["tau_b"], abs(tb)); peaks["tau_r"] = max(peaks["tau_r"], abs(trq)); peaks["F_w"] = max(peaks["F_w"], abs(F_w))
        peaks["Pc"] = max(peaks["Pc"], Pc - PATM); peaks["F_side"] = max(peaks["F_side"], Fperp); peaks["F_clamp"] = max(peaks["F_clamp"], abs(F_cl))
        if gui and kk % 200 == 0:
            if trail is not None: p.addUserDebugLine(trail, ls[0], [1, 0, 0], 2, 3.0)
            trail = ls[0]
        if kk % rec_every == 0:
            for j, qq in ((J_ROLL, roll_i[kk]), (J_BEND, bend_i[kk]), (J_EXT, ext_i[kk])): p.resetJointState(ghost, j, qq, physicsClientId=gid)
            tip_i = np.array(p.getLinkState(ghost, L_TIP, computeForwardKinematics=True, physicsClientId=gid)[0])
            tip = np.array(ls[0])
            if Fperp > 0:      # quasi-static bending of rod + sleeve + guide clearance (rigid links in pybullet)
                dirp = (Fw - axis * Fpar) / Fperp; Lr = max(q, 0.0); Ls = SHANK_L + SLEEVE_L
                d = Fperp * Lr ** 3 / (3 * E_ST * I_ROD) + Fperp * Ls ** 2 * (2 * Ls + 3 * Lr) / (6 * E_ST * I_SLV) \
                    + Fperp * Ls * Lr * (Ls + 2 * Lr) / (2 * E_ST * I_SLV) + GUIDE_CLEARANCE / (SLEEVE_L - q) * Lr
                tip = tip + dirp * d
            for k_, v in (("t", tk), ("state", state), ("q", q), ("bend", th[0]), ("roll", tr[0]), ("tip_err", np.linalg.norm(tip - tip_i) * 1e3),
                          ("tau_b", tb), ("tau_r", trq), ("F_w", F_w), ("pr", s_pr), ("Fz", scn["Fz"][kk]), ("Fy", scn["Fy"][kk]),
                          ("Fax", scn["Fax"][kk]), ("locked", bend.locked), ("ext_i", ext_i[kk]), ("bend_i", bend_i[kk]), ("roll_i", roll_i[kk]),
                          ("v_rod", dq), ("Pc", Pc - PATM), ("Pr", Pr - PATM), ("Pacc", Pacc - PATM), ("clamp", cl_on), ("x_p", x_p), ("lm_hat", bend.lm_hat)):
                rec[k_].append(v)
    p.disconnect(gid); p.disconnect(cid)
    o = {k_: np.array(v) for k_, v in rec.items()}; o["peaks"] = peaks; o["air_used_Nl"] = air_used / RHO_N * 1e3; o["clamp_slip_steps"] = cl_slips
    return o, events
WO_ = WIRE_OFFSET

# =============================== evaluation ===============================
def eval_main(o, ev, P):
    t = o["t"]; trk = (o["state"] == "TRACK") & (t > 0.5)
    noload = (o["Fz"] == 0) & (o["Fy"] == 0) & (o["Fax"] == 0)
    free = trk & noload & ((t < 2.1) | ((t > 7.0) & (t < 8.25)))
    win = lambda mask: trk & mask
    mx = lambda mask: float(o["tip_err"][win(mask)].max()) if win(mask).any() else None
    m = dict(drive=P["drive"], tip_rms_free_mm=float(np.sqrt(np.mean(o["tip_err"][free] ** 2))), tip_max_free_mm=float(o["tip_err"][free].max()),
             tip_p99_free_mm=float(np.percentile(o["tip_err"][free], 99)),
             bend_rms_deg=float(np.rad2deg(np.sqrt(np.mean((o["bend"] - o["bend_i"])[free] ** 2)))),
             roll_rms_deg=float(np.rad2deg(np.sqrt(np.mean((o["roll"] - o["roll_i"])[free] ** 2)))),
             ext_rms_mm=float(np.sqrt(np.mean(((o["q"] - o["ext_i"]) * 1e3)[free] ** 2))),
             tip_side_z_4N_max_mm=mx(o["Fz"] > 0.05), tip_side_y_4N_max_mm=mx(np.abs(o["Fy"]) > 0.05),
             tip_axial_3N_max_mm=mx(o["Fax"] > 0.05), tip_pullout_4N_max_mm=mx(o["Fz"] < -0.05),
             peak_bend_tau_mNm=o["peaks"]["tau_b"] * 1e3, peak_roll_tau_mNm=o["peaks"]["tau_r"] * 1e3,
             peak_chamber_bar_g=o["peaks"]["Pc"] / 1e5, peak_wire_N=o["peaks"]["F_w"], peak_clamp_N=o["peaks"]["F_clamp"],
             air_used_Nl_10s=o["air_used_Nl"], lock_fraction_hold=float(np.mean(o["locked"][(t > 2.6) & (t < 6.5)])),
             triggers=[e for e in ev if "trigger" in e])
    m["false_triggers"] = [e for e in m["triggers"] if not (8.2 < e["t"] < 8.6 and e["trigger"] == "release")]
    return m

def eval_retract(o, ev, scn):
    te = scn["t_event"]; trg = [e for e in ev if "trigger" in e]; pk = [e for e in ev if e.get("parked")]; a = o["t"] >= te
    pre = [e for e in trg if e["t"] < te - 1e-6]
    return dict(event=scn["name"], trigger=trg[0]["trigger"] if trg else None, trigger_before_event=bool(pre),
                detect_ms=(trg[0]["t"] - te) * 1e3 if trg else None,
                park_after_trigger_ms=(pk[0]["t"] - trg[0]["t"]) * 1e3 if (pk and trg) else None,
                load_at_trigger_N=float(np.interp(trg[0]["t"], o["t"], np.abs(o["Fz"]) + np.abs(o["Fax"]))) if trg else None,
                peak_rod_speed_mm_s=float(np.abs(o["v_rod"][a]).max() * 1e3), final_q_mm=float(o["q"][-1] * 1e3),
                max_q_after_event_mm=float(o["q"][a].max() * 1e3), Pr_final_bar_g=float(o["Pr"][-1] / 1e5),
                clamp_on_before_event=bool(o["clamp"][(o["t"] > te - 0.05) & (o["t"] < te)].all()),
                locks_on_before_event=bool(o["locked"][(o["t"] > te - 0.05) & (o["t"] < te)].all()))

TESTS = [("release", 0.0, False), ("signal_loss", 0.0, False), ("power_loss", 0.0, False), ("air_loss", 0.0, False),
         ("release", 4.0, False), ("power_loss", 4.0, False), ("air_loss", 4.0, False),
         ("release", -4.0, False), ("signal_loss", -4.0, False), ("power_loss", -4.0, False), ("air_loss", -4.0, False),
         ("release", -5.9, False), ("power_loss", -5.9, False), ("air_loss", -5.9, False), ("power_loss", 5.9, False),
         ("power_loss", 5.9, "ramp"), ("power_loss", -5.9, "ramp"), ("release", -5.9, "ramp"),  # load arrives BEFORE engage
         ("air_loss", -5.9, "ramp"), ("power_loss", 4.0, "ramp"),
         ("power_loss", 5.9, "step"), ("power_loss", -5.9, "step"),                              # impact before engage
         ("side_trip", 0.0, False), ("axial_trip", 0.0, False), ("axial_yield", 0.0, False), ("spike", 0.0, False)]
def test_name(kind, side, t0):
    return kind + (f" {side:+g}N" if side else "") + ({"ramp": " (load 0-100 ms, before engage)", "step": " (load step at t=0)"}.get(t0, ""))
def _one_test(args):
    kind, side, t0, P = args
    scn = scenario_retract(kind, side, t0); o, ev = run(scn, P, rec_every=20)
    r = eval_retract(o, ev, scn); r["test"] = test_name(kind, side, t0)
    r["parked"] = r["park_after_trigger_ms"] is not None and r["final_q_mm"] < 0.2
    keep = {k_: o[k_] for k_ in ("t", "q", "Pc", "Pr")}
    return r, keep

def collision_sweep():
    cid, rid = setup(False); hits = 0; mind = {}
    pairs = {"rod-handle": (J_EXT, -1), "rod-neck": (J_EXT, J_ROLL), "tiplink-handle": (J_BEND, -1)}
    for rr in np.deg2rad([-90, -45, 0, 45, 90]):
        for b in np.deg2rad(np.linspace(-45, 45, 10)):
            for e in np.linspace(0, STROKE_HW, 5):
                for j, qq in ((J_ROLL, rr), (J_BEND, b), (J_EXT, e)): p.resetJointState(rid, j, qq)
                p.performCollisionDetection(); hits += len(p.getContactPoints(rid, rid))
                for nm, (a, c) in pairs.items():
                    cp = p.getClosestPoints(rid, rid, 0.05, linkIndexA=a, linkIndexB=c)
                    if cp: mind[nm] = min(mind.get(nm, 1e9), min(x[8] for x in cp) * 1e3)
    p.disconnect(cid); return dict(poses=250, contact_points=hits, min_clearance_mm=mind)

def envelope(step=0.25e-3, vox=0.25e-3):
    """In-mouth envelope from the URDF visual cylinders (link frame), swept over bend +-45, roll +-90, ext 0 / 5 mm."""
    cid = p.connect(p.DIRECT); rid = p.loadURDF(URDF, [0, 0, 0], useFixedBase=True); pts = {}
    for vs in p.getVisualShapeData(rid):
        li, gtype, dims, pos, orn = vs[1], vs[2], vs[3], vs[5], vs[6]
        if li < 0 or gtype != p.GEOM_CYLINDER: continue
        L, R = dims[0], dims[1]; g = np.arange(-R, R + 1e-12, step); zs = np.arange(-L / 2, L / 2 + 1e-12, step)
        X, Y, Z = np.meshgrid(g, g, zs, indexing="ij"); mk = X ** 2 + Y ** 2 <= R * R
        Rm = np.array(p.getMatrixFromQuaternion(orn)).reshape(3, 3); pts.setdefault(li, []).append(np.c_[X[mk], Y[mk], Z[mk]] @ Rm.T + np.array(pos))
    pts = {k: np.vstack(v) for k, v in pts.items()}
    def pose(rr, b, e):
        for j, qq in ((0, rr), (1, b), (2, e)): p.resetJointState(rid, j, qq)
        out = []
        for li, X in pts.items():
            ls = p.getLinkState(rid, li, computeForwardKinematics=True); Rm = np.array(p.getMatrixFromQuaternion(ls[5])).reshape(3, 3)
            out.append(X @ Rm.T + np.array(ls[4]))
        X = np.vstack(out); return X[X[:, 0] > H_L - 1e-6]
    res = {}
    for nm, (rr, b, e) in {"parked_bend0": (0, 0, 0), "ext5_bend0": (0, 0, 0.005), "ext5_bend+20": (0, np.deg2rad(20), 0.005),
                           "ext5_bend+45": (0, np.deg2rad(45), 0.005), "ext5_bend-45": (0, np.deg2rad(-45), 0.005)}.items():
        X = pose(rr, b, e); tipw = np.array(p.getLinkState(rid, L_TIP, computeForwardKinematics=True)[0])
        res[nm] = dict(length_beyond_handle_mm=(X[:, 0].max() - H_L) * 1e3, height_mm=np.ptp(X[:, 2]) * 1e3, width_mm=np.ptp(X[:, 1]) * 1e3,
                       tip_ahead_mm=(tipw[0] - H_L) * 1e3, tip_drop_mm=-tipw[2] * 1e3)
    lo = np.array([H_L - 1e-3, -0.035, -0.035]); hi = np.array([H_L + 0.045, 0.035, 0.035]); shp = np.ceil((hi - lo) / vox).astype(int); grid = np.zeros(shp, bool)
    for e in (0.0, 0.005):
        for b in np.deg2rad(np.arange(-45, 45.1, 3)):
            for rr in np.deg2rad(np.arange(-90, 90.1, 6)):
                X = pose(rr, b, e); X = X[X[:, 0] > H_L]; ij = np.floor((X - lo) / vox).astype(int); ij = ij[(ij >= 0).all(1) & (ij < shp).all(1)]
                grid[ij[:, 0], ij[:, 1], ij[:, 2]] = True
    idx = np.argwhere(grid) * vox + lo
    res["swept"] = dict(volume_cm3=grid.sum() * vox ** 3 * 1e6, length_mm=(idx[:, 0].max() - H_L) * 1e3, height_mm=np.ptp(idx[:, 2]) * 1e3,
                        width_mm=np.ptp(idx[:, 1]) * 1e3, z_min_mm=idx[:, 2].min() * 1e3, z_max_mm=idx[:, 2].max() * 1e3)
    res["neck"] = dict(diameter_mm=2 * NECK_R * 1e3, length_mm=NECK_L * 1e3)
    p.disconnect(cid); return res

# =============================== bill of materials (S = sourced figure, E = estimate) ===============================
BOM = [  # (assembly, item, qty, mass_g_total, basis, note)
    ("handle", "Al shell Ø10.5 x 0.6 mm x 120 mm + end caps", 1, 9.4, "E", "hard-anodised 6061"),
    ("handle", "Bowden terminations + tensioners + neck idler", 1, 3.0, "E", "4 cable ends"),
    ("handle", "roll drum Ø8 mm for the roll Bowden pair", 1, 2.0, "E", ""),
    ("handle", "quick-exhaust valves (extend side, clamp, locks)", 3, 3.0, "E", "miniature QEV, local exhaust"),
    ("handle", "air manifold", 1, 1.0, "E", ""),
    ("handle", "Ø7 mm bore cylinder, OD 9 mm, +4 mm length for the retract chamber + caps", 1, 2.0, "E", "double-acting"),
    ("handle", "piston + Ø3 mm rod + PTFE piston seal + rod seal (retract side)", 1, 1.9, "E", "rod seal new in v6"),
    ("handle", "air-applied wedge-collet rod clamp (Ø5 mm annular piston)", 1, 2.0, "E", "slips at ~3.5 N (axial fuse)"),
    ("handle", "push-pull wire to the head", 1, 0.5, "E", ""),
    ("handle", "chamber pressure sensor + hall position sensor", 1, 0.6, "E", ""),
    ("handle", "sensor PCB (encoders, strain-gauge amp; no drivers) + wiring", 1, 3.5, "E", ""),
    ("handle", "neck tube + pulley + shank + sleeve + rod", 1, 5.5, "E", "URDF masses + fasteners"),
    ("handle", "roll + pivot bearings", 1, 1.0, "E", ""),
    ("handle", "wrap-spring pivot locks with Ø3 mm air-release pistons", 2, 1.6, "E", "spring-engaged / air-released"),
    ("handle", "magnetic joint encoders", 2, 0.4, "E", ""),
    ("handle", "return spring + eddy damper + shank strain gauge", 1, 0.6, "E", ""),
    ("handle", "cord entry: 4 air lines + 4 Bowden cables + wires, strain relief", 1, 3.3, "E", "4th air line new in v6"),
    ("pod", "bend motor maxon DCX10L 11 g + GPX10 4-stage 8.2 g + encoder ~2 g", 1, 21.2, "S/E", "0.15 N m cont. gearhead"),
    ("pod", "roll motor, same", 1, 21.2, "S/E", ""),
    ("pod", "micro solenoid valves (Lee LHD class, Ø7 mm, <=4.5 g): ext fill (prop.), ext vent NO, retract fill, retract vent, accumulator dump NO, clamp, locks", 7, 31.5, "S", "count x 4.5 g"),
    ("pod", "valve manifold + check valve", 1, 3.5, "E", ""),
    ("pod", "retract accumulator 2 cm^3 (Al)", 1, 3.0, "E", "charged through check valve"),
    ("pod", "supply pressure sensor + retract pressure sensor", 2, 0.8, "E", ""),
    ("pod", "PCB: MCU, 2 motor drivers, 7 valve drivers, supervisor", 1, 6.0, "E", ""),
    ("pod", "housing ~60 x 30 x 22 mm (PA12 / Al) + forearm/sleeve clip", 1, 12.0, "E", ""),
    ("pod", "Bowden ends, tensioners, cable drums at the motors", 1, 4.0, "E", ""),
    ("cord pod->handle (0.25 m)", "4 Bowden (1.0 mm 7x19 in PTFE-lined coil sheath, ~12 g/m each)", 4, 12.0, "E", ""),
    ("cord pod->handle (0.25 m)", "4 air lines PU 1.6/0.8-1.0 mm (~1.5 g/m each)", 4, 1.5, "E", ""),
    ("cord pod->handle (0.25 m)", "sensor wires + braided jacket (~10 g/m)", 1, 2.5, "E", ""),
    ("cord console->pod (per m)", "1 air supply line 4 mm + power/data cable + jacket", 1, 30.0, "E", "per metre, rests on the chair"),
]
def bom_summary():
    tot = {}
    for asm, _, _, g, _, _ in BOM: tot[asm] = tot.get(asm, 0) + g
    return {k: round(v, 1) for k, v in tot.items()}

# =============================== plots ===============================
def summary_figure(o, m, res, trs, env, comp, path):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fig = plt.figure(figsize=(18, 18)); gs = fig.add_gridspec(4, 2, height_ratios=[1, 1, 0.9, 1.0], hspace=0.55)
    t = o["t"]
    a = fig.add_subplot(gs[0, 0]); a.plot(t, np.rad2deg(o["bend_i"]), "k", lw=1, label="bend intended"); a.plot(t, np.rad2deg(o["bend"]), "--", label=f"bend (RMS {m['bend_rms_deg']:.2f} deg)")
    a.plot(t, np.rad2deg(o["roll_i"]), "0.45", lw=1, label="roll intended"); a.plot(t, np.rad2deg(o["roll"]), "--", label=f"roll (RMS {m['roll_rms_deg']:.2f} deg)")
    a.fill_between(t, 0, 1, where=o["locked"], transform=a.get_xaxis_transform(), color="tab:green", alpha=0.12, label="pivot locks engaged")
    a.set_title("v6 main scenario: motor pod (0.3 m Bowden), double-acting piston"); a.legend(fontsize=7, ncol=2); a.set_ylabel("deg")
    a = fig.add_subplot(gs[0, 1]); a.plot(t, o["ext_i"] * 1e3, "k", lw=1, label="extension intended [mm]"); a.plot(t, o["q"] * 1e3, "--", label=f"rod [mm] (RMS {m['ext_rms_mm']:.3f})")
    a.plot(t, o["Pc"] / 1e5, color="tab:purple", lw=0.7, label="extend chamber [bar g]"); a.plot(t, o["Pr"] / 1e5, color="tab:brown", lw=0.7, label="retract chamber [bar g]")
    a.fill_between(t, 0, 1, where=o["clamp"], transform=a.get_xaxis_transform(), color="tab:orange", alpha=0.15, label="rod clamp on")
    a.plot(t, o["Fz"], lw=0.6, label="side Z [N] (<0 pull-out)"); a.plot(t, o["Fy"], lw=0.6, label="side Y [N]"); a.plot(t, o["Fax"], lw=0.6, label="axial [N]")
    a.legend(fontsize=7, ncol=2); a.set_title("extension, chamber pressures, loads")
    a = fig.add_subplot(gs[1, 0]); a.plot(t, o["tip_err"], color="tab:red", lw=0.8); a.axhline(0.4, ls=":", color="k", label="0.4 mm accepted under load")
    side = max(m["tip_side_z_4N_max_mm"], m["tip_side_y_4N_max_mm"])
    a.set_title(f"tip error vs intent: free RMS {m['tip_rms_free_mm']:.2f} / max {m['tip_max_free_mm']:.2f}; 4 N side {side:.2f}; 3 N axial {m['tip_axial_3N_max_mm']:.2f}; 4 N pull {m['tip_pullout_4N_max_mm']:.2f} mm", fontsize=9)
    a.fill_between(t, 0, 1, where=o["state"] != "TRACK", transform=a.get_xaxis_transform(), color="0.5", alpha=0.15, label="released / parked (not scored)")
    a.set_ylim(0, 1.6); a.set_ylabel("mm"); a.set_xlabel("s"); a.legend(fontsize=7)
    a = fig.add_subplot(gs[1, 1])
    for nm, oo in trs.items():
        if any(s_ in nm for s_ in ("-5.9", "air_loss", "power_loss 0", "release ")) or nm in ("power_loss", "air_loss", "release"):
            a.plot((oo["t"] - 0.8) * 1e3, oo["q"] * 1e3, lw=1, label=nm)
    a.axhline(0.2, ls=":", color="k"); a.set_xlim(-30, 150); a.set_xlabel("ms from event (release/air-loss ramps trip later)"); a.set_ylabel("extension [mm]"); a.legend(fontsize=5.5, ncol=2)
    a.set_title("retract traces (incl. 5.9 N PULL-OUT with power / air loss)")
    a = fig.add_subplot(gs[2, :]); names = [r["test"] for r in res]; vals = [r["park_after_trigger_ms"] if r["parked"] else np.nan for r in res]
    cols = ["tab:green" if r["parked"] and not r["trigger_before_event"] else ("tab:orange" if r["parked"] else "tab:red") for r in res]
    a.bar(range(len(res)), np.nan_to_num(vals, nan=0), color=cols)
    for i, v in enumerate(vals): a.text(i, (0 if np.isnan(v) else v) + 1, "NOT\nparked" if np.isnan(v) else f"{v:.0f}", ha="center", fontsize=7)
    a.set_xticks(range(len(res))); a.set_xticklabels([n_.replace(" (load", "\n(load") for n_ in names], rotation=60, ha="right", fontsize=6.5); a.set_ylabel("park time after trigger [ms]")
    a.set_title("every retract trip (green = parked; orange = parked but tripped before the event)")
    a = fig.add_subplot(gs[3, 0])
    labels = ["v4", "v5a", "v5b", "v6\nhandle", "v6 pod\n(forearm)", "hand instr.\n(max 25 g)", "contra-angle\n(66-98 g)"]
    vals = [92.8, 102.4, 40.2, bom_summary()["handle"], bom_summary()["pod"], 25, 82]
    a.bar(labels, vals, color=["0.6", "0.6", "0.6", "tab:blue", "tab:cyan", "tab:green", "tab:olive"]); a.set_ylabel("g")
    for i, v in enumerate(vals): a.text(i, v + 1, f"{v:.1f}", ha="center", fontsize=8)
    a.set_title(f"mass: v6 handle Ø{2*H_R*1e3:.1f} mm; pod off the hand; cord pod->handle ~{bom_summary()['cord pod->handle (0.25 m)']:.0f} g")
    a = fig.add_subplot(gs[3, 1]); sw = env["swept"]
    rows = [["neck", f"Ø{env['neck']['diameter_mm']:.0f} x {env['neck']['length_mm']:.0f} mm"],
            ["reach beyond handle parked / 5 mm", f"{env['parked_bend0']['length_beyond_handle_mm']:.1f} / {env['ext5_bend0']['length_beyond_handle_mm']:.1f} mm"],
            ["height bend 0 parked / 5 mm", f"{env['parked_bend0']['height_mm']:.1f} / {env['ext5_bend0']['height_mm']:.1f} mm"],
            ["height bend +20 / +45 (5 mm)", f"{env['ext5_bend+20']['height_mm']:.1f} / {env['ext5_bend+45']['height_mm']:.1f} mm"],
            ["swept volume (all poses)", f"{sw['volume_cm3']:.1f} cm^3, {sw['length_mm']:.1f} x {sw['width_mm']:.1f} x {sw['height_mm']:.1f} mm"],
            ["molar opening (1st / 2nd)", "35.1 +/- 4.9 / 29.2 +/- 4.7 mm"],
            ["contra-angle head height (with bur)", "11.4-15.5 (21.5-22.9) mm"],
            ["pod vs 1 m arm: free RMS / max", f"{comp['pod']['tip_rms_free_mm']:.2f}/{comp['pod']['tip_max_free_mm']:.2f} vs {comp['arm']['tip_rms_free_mm']:.2f}/{comp['arm']['tip_max_free_mm']:.2f} mm"],
            ["pod vs 1 m arm: worst loaded", f"{comp['pod']['worst_loaded_mm']:.2f} vs {comp['arm']['worst_loaded_mm']:.2f} mm"]]
    a.axis("off"); tb = a.table(cellText=rows, colLabels=["in-mouth envelope / drive choice", "v6"], loc="center", cellLoc="left", colWidths=[0.5, 0.5])
    tb.auto_set_font_size(False); tb.set_fontsize(8); tb.scale(1, 1.35); a.set_title("envelope (from URDF) and Bowden option check", pad=14)
    fig.savefig(path, dpi=85, bbox_inches="tight"); plt.close(fig)

# =============================== main ===============================
def worst_loaded(m):
    return max(v for v in (m["tip_side_z_4N_max_mm"], m["tip_side_y_4N_max_mm"], m["tip_axial_3N_max_mm"], m["tip_pullout_4N_max_mm"]) if v is not None)
def _main_job(args):
    drive, kw = args; P = params(drive, **kw); o, ev = run(scenario_main(), P, rec_every=40); m = eval_main(o, ev, P)
    m["worst_loaded_mm"] = worst_loaded(m); return drive, P, o, m

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--gui", action="store_true"); ap.add_argument("--quick", action="store_true")
    ap.add_argument("--drive", default="pod", choices=list(DRIVES)); a = ap.parse_args()
    masses = build_urdf(); print("URDF:", URDF, {k: round(v, 3) for k, v in masses.items()}, flush=True)
    if a.gui:
        P = params(a.drive); o, ev = run(scenario_main(), P, gui=True); print(json.dumps(eval_main(o, ev, P), indent=1, default=float)); return
    t0 = time.time()
    with Pool(min(8, os.cpu_count() or 2)) as pool:
        mains = pool.map(_main_job, [("pod", {}), ("arm", {})])
        comp = {d: m for d, _, _, m in mains}
        for d, m in comp.items(): print(d, {k: (round(v, 3) if isinstance(v, float) else v) for k, v in m.items() if k not in ("triggers",)}, flush=True)
        if a.quick: return
        drive, P, o, m = [x for x in mains if x[0] == a.drive][0]
        outs = pool.map(_one_test, [(k_, s_, z_, P) for k_, s_, z_ in TESTS])
    res = [r for r, _ in outs]; trs = {r["test"]: tr for r, tr in outs}
    for r in res: print(f"  {r['test']:32s} trig {str(r['trigger']):16s} pre-event {r['trigger_before_event']!s:5s} park {r['park_after_trigger_ms']} ms  final {r['final_q_mm']:.2f} mm", flush=True)
    sw = collision_sweep(); env = envelope(); print("collision", sw, flush=True)
    with open(os.path.join(HERE, "bom_v6.csv"), "w", newline="") as f:
        w = csv.writer(f); w.writerow(["assembly", "item", "qty", "mass_g_total", "basis(S=sourced,E=estimate)", "note"]); w.writerows(BOM)
    out = dict(params={k_: (float(v) if isinstance(v, (np.floating, float)) else v) for k_, v in P.items()}, urdf_masses_g=masses,
               bom_totals_g=bom_summary(), drive_comparison=comp, main=m, retract=res, collision_sweep=sw, envelope=env,
               runtime_s=time.time() - t0)
    json.dump(out, open(os.path.join(HERE, "metrics_v6.json"), "w"), indent=2, default=float)
    summary_figure(o, m, res, trs, env, comp, os.path.join(HERE, "v6_summary.png"))
    print("done in", round(time.time() - t0), "s", flush=True)

if __name__ == "__main__":
    main()
