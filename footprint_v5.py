#!/usr/bin/env python3
"""v5 handle mass/diameter budgets (layouts a, b vs v4) and in-mouth envelope / swept volume from the URDFs.
Writes footprint_v5.json and v5_handle_mouth_compare.png. Sources/estimates: README_v5.md."""
import json, os
import numpy as np
import pybullet as p

HERE = os.path.dirname(os.path.abspath(__file__))
H_L = 0.135
# ---------------- mass budgets [g] (S = sourced figure, E = estimate) ----------------
NECK_HEAD = [("neck tube + pulley + shank + sleeve + rod (URDF masses)", 5.5, "E"), ("roll bearings + pivot bearings", 1.0, "E"),
             ("2 wrap-spring pivot locks with Ø3 mm air-release pistons", 1.6, "E"), ("2 magnetic joint encoders", 0.4, "E"),
             ("return spring + eddy damper + shank strain gauge", 0.6, "E")]
PISTON = [("Ø7 mm bore cylinder (Al, hard-anodised, OD 9 mm) + caps", 1.7, "E"), ("piston + Ø3 mm rod + PTFE seal", 1.4, "E"),
          ("air-applied wedge collet rod clamp (Ø5 mm annular piston)", 2.0, "E"), ("push-pull wire to the head", 0.5, "E")]
BUDGET = {
  "v4": [("Al shell Ø13 x 0.6 mm x 120 mm + end caps", 11.9, "E"), ("bend motor DCX10L 11 g + GPX10 4-stage 8.2 g + encoder ~2 g", 21.2, "S/E"),
         ("roll motor, same", 21.2, "S/E"), ("cable drum, tensioner, roll coupling", 3.0, "E"), ("lead-screw motor (6 mm) + screw, nut, carriage, coupling", 8.0, "E"),
         ("2 electric pivot brakes", 6.0, "E"), ("PCB (MCU, 3 drivers) + sensors + wiring", 9.5, "E"), ("neck + head (v4, Ø8 mm)", 10.0, "E"), ("cord strain relief", 2.0, "E")],
  "v5a": [("Al shell Ø13 x 0.6 mm x 120 mm + end caps", 11.9, "E"), ("bend motor DCX10L 11 g + GPX10 4-stage 8.2 g + encoder ~2 g", 21.2, "S/E"),
          ("roll motor, same", 21.2, "S/E"), ("cable drum, tensioner, roll coupling", 3.0, "E"),
          ("4 micro solenoid valves (Lee LHD class, Ø7 mm, <=4.5 g each): fill, vent (NO), clamp, locks", 18.0, "S"), ("valve manifold", 2.0, "E")]
         + PISTON + [("pressure sensors x2 + hall position sensor", 0.9, "E"), ("PCB (MCU, 2 motor + 4 valve drivers) + wiring", 7.5, "E")]
         + NECK_HEAD + [("air fitting + cord strain relief", 2.0, "E")],
  "v5b": [("Al shell Ø10.5 x 0.6 mm x 120 mm + end caps", 9.4, "E"), ("Bowden terminations, tensioners, neck idler", 3.0, "E"), ("roll drum (Ø8 mm) for the roll Bowden pair", 2.0, "E"),
          ("3 quick-exhaust valves (piston, clamp, locks)", 3.0, "E"), ("manifold", 1.0, "E")]
         + PISTON + [("chamber pressure + hall position sensor", 0.6, "E"), ("sensor PCB (encoders, gauge amp; no drivers) + wiring", 3.5, "E")]
         + NECK_HEAD + [("cord entry: 3 air lines + 4 Bowden cables + wires strain relief", 3.0, "E")],
}
DIAM = {"v4": (13.0, "Ø10 mm motor + 2 x 0.6 mm wall + ~1.8 mm channel for cables/wire/leads"),
        "v5a": (13.0, "same Ø10 mm motors set the diameter; Ø7 mm valves and Ø9 mm cylinder fit behind them"),
        "v5b": (10.5, "Ø9 mm air cylinder + 2 x 0.6 mm wall + clearance; front grip zone could taper to ~10 mm")}
REF = dict(hand_instrument_g=(10, 25), hand_instrument_d_mm=(6.5, 11.0), optimal_hand_g=15, optimal_hand_d_mm=10,
           contra_angle_g=(66, 98), contra_angle_head_d_mm=(8.7, 9.8), contra_angle_head_h_mm=(11.4, 15.5), contra_angle_head_h_with_bur_mm=(21.5, 22.9),
           molar1_open_mm=(35.1, 4.9), molar2_open_mm=(29.2, 4.7), incisal_open_mm=(51.0, 6.7))

def link_points(rid, step):
    """volume sample points of every visual cylinder, per link, in the link's COM frame (pybullet visual frames are
    relative to the URDF link frame)."""
    pts = {}
    for vs in p.getVisualShapeData(rid):
        li, gtype, dims, pos, orn = vs[1], vs[2], vs[3], vs[5], vs[6]
        if li < 0 or gtype != p.GEOM_CYLINDER: continue
        L, R = dims[0], dims[1]
        g = np.arange(-R, R + 1e-12, step); zs = np.arange(-L / 2, L / 2 + 1e-12, step)
        X, Y, Z = np.meshgrid(g, g, zs, indexing="ij"); m = X ** 2 + Y ** 2 <= R * R
        loc = np.c_[X[m], Y[m], Z[m]]
        Rm = np.array(p.getMatrixFromQuaternion(orn)).reshape(3, 3)
        pts.setdefault(li, []).append(loc @ Rm.T + np.array(pos))
    return {k: np.vstack(v) for k, v in pts.items()}

def world(rid, li, P):
    ls = p.getLinkState(rid, li, computeForwardKinematics=True)
    Rm = np.array(p.getMatrixFromQuaternion(ls[5])).reshape(3, 3); return P @ Rm.T + np.array(ls[4])

def envelope(urdf, step=0.25e-3, vox=0.25e-3):
    cid = p.connect(p.DIRECT); rid = p.loadURDF(urdf, [0, 0, 0], useFixedBase=True)
    pts = link_points(rid, step)
    def pose(rr, b, e):
        for j, qq in ((0, rr), (1, b), (2, e)): p.resetJointState(rid, j, qq)
        return np.vstack([world(rid, li, P) for li, P in pts.items()])
    out = {}
    tip_chk = []
    for nm, (rr, b, e) in {"parked_bend0": (0, 0, 0), "ext5_bend0": (0, 0, 0.005), "ext5_bend+20": (0, np.deg2rad(20), 0.005),
                           "ext5_bend+45": (0, np.deg2rad(45), 0.005), "ext5_bend-45": (0, np.deg2rad(-45), 0.005), "parked_bend+45": (0, np.deg2rad(45), 0)}.items():
        X = pose(rr, b, e); X = X[X[:, 0] > H_L - 1e-6]
        tipw = np.array(p.getLinkState(rid, 3, computeForwardKinematics=True)[0])
        out[nm] = dict(length_beyond_handle_mm=(X[:, 0].max() - H_L) * 1e3, height_mm=np.ptp(X[:, 2]) * 1e3, width_mm=np.ptp(X[:, 1]) * 1e3,
                       tip_x_mm=(tipw[0] - H_L) * 1e3, tip_drop_mm=-tipw[2] * 1e3)
    # swept volume (bend +-45, roll +-90, ext 0 and 5 mm)
    lo = np.array([H_L - 1e-3, -0.035, -0.035]); hi = np.array([H_L + 0.045, 0.035, 0.035]); shp = np.ceil((hi - lo) / vox).astype(int)
    grid = np.zeros(shp, bool); prof = []
    for e in (0.0, 0.005):
        for b in np.deg2rad(np.arange(-45, 45.1, 3)):
            for rr in np.deg2rad(np.arange(-90, 90.1, 6)):
                X = pose(rr, b, e); X = X[X[:, 0] > H_L]
                ij = np.floor((X - lo) / vox).astype(int); ij = ij[(ij >= 0).all(1) & (ij < shp).all(1)]
                grid[ij[:, 0], ij[:, 1], ij[:, 2]] = True
    idx = np.argwhere(grid) * vox + lo
    out["swept"] = dict(volume_cm3=grid.sum() * vox ** 3 * 1e6, length_mm=(idx[:, 0].max() - H_L) * 1e3, height_mm=np.ptp(idx[:, 2]) * 1e3,
                        width_mm=np.ptp(idx[:, 1]) * 1e3, z_min_mm=idx[:, 2].min() * 1e3, z_max_mm=idx[:, 2].max() * 1e3)
    out["_xz"] = grid.any(1); out["_yz"] = grid.any(0); out["_lo"] = lo; out["_vox"] = vox
    out["_sil"] = {nm: pose(*v)[:, [0, 2]] for nm, v in {"0": (0, 0, 0), "5": (0, 0, 0.005), "+45": (0, np.deg2rad(45), 0.005), "-45": (0, np.deg2rad(-45), 0.005)}.items()}
    p.disconnect(cid); return out

def main():
    budgets = {k: dict(items=[dict(item=a, g=b, basis=c) for a, b, c in v], total_g=round(sum(b for _, b, _ in v), 1), diameter_mm=DIAM[k][0], diameter_basis=DIAM[k][1])
               for k, v in BUDGET.items()}
    env = {"v4": envelope(os.path.join(HERE, "dental_instrument_v4.urdf")), "v5": envelope(os.path.join(HERE, "dental_instrument_v5a.urdf"))}
    js = dict(budgets=budgets, references=REF, envelope={k: {kk: vv for kk, vv in v.items() if not kk.startswith("_")} for k, v in env.items()})
    json.dump(js, open(os.path.join(HERE, "footprint_v5.json"), "w"), indent=2, default=float)
    print(json.dumps({k: v["total_g"] for k, v in budgets.items()}), json.dumps(js["envelope"], indent=1, default=lambda x: round(float(x), 2)))
    # ---------------- figure ----------------
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig = plt.figure(figsize=(16, 11)); gs = fig.add_gridspec(2, 3)
    a = fig.add_subplot(gs[0, 0]); names = ["v4", "v5a", "v5b"]; cols = ["0.5", "tab:blue", "tab:green"]
    a.bar(names, [budgets[n]["total_g"] for n in names], color=cols)
    for i, n in enumerate(names): a.text(i, budgets[n]["total_g"] + 2, f"{budgets[n]['total_g']:.0f} g", ha="center")
    a.axhspan(*REF["hand_instrument_g"], color="tab:orange", alpha=0.2, label="manual instruments 10–25 g [S]")
    a.axhline(REF["optimal_hand_g"], color="tab:orange", ls="--", label="ergonomic target <=15 g [S]")
    a.axhspan(*REF["contra_angle_g"], color="tab:purple", alpha=0.12, label="contra-angle, without motor 66–98 g [S]")
    a.set_ylabel("handle mass [g] (cord not included)"); a.set_title("Handle mass"); a.legend(fontsize=7, loc="upper right"); a.set_ylim(0, 125)
    a = fig.add_subplot(gs[0, 1]); a.bar(names, [budgets[n]["diameter_mm"] for n in names], color=cols)
    for i, n in enumerate(names): a.text(i, budgets[n]["diameter_mm"] + 0.2, f"Ø{budgets[n]['diameter_mm']:.1f}", ha="center")
    a.axhspan(*REF["hand_instrument_d_mm"], color="tab:orange", alpha=0.2, label="manual instruments Ø6.5–11 mm [S]")
    a.axhline(REF["optimal_hand_d_mm"], color="tab:orange", ls="--", label="ergonomic optimum ~Ø10 mm [S]")
    a.set_ylabel("handle diameter [mm]"); a.set_title("Handle diameter"); a.legend(fontsize=7, loc="lower right"); a.set_ylim(0, 16)
    a = fig.add_subplot(gs[0, 2]); a.axis("off")
    e4, e5 = env["v4"], env["v5"]
    rows = [["", "v4", "v5 (a = b)"], ["neck Ø [mm]", "8.0", "7.0"],
            ["beyond handle, parked [mm]", f"{e4['parked_bend0']['length_beyond_handle_mm']:.1f}", f"{e5['parked_bend0']['length_beyond_handle_mm']:.1f}"],
            ["beyond handle, 5 mm [mm]", f"{e4['ext5_bend0']['length_beyond_handle_mm']:.1f}", f"{e5['ext5_bend0']['length_beyond_handle_mm']:.1f}"],
            ["head height, bend 0, 5 mm", f"{e4['ext5_bend0']['height_mm']:.1f}", f"{e5['ext5_bend0']['height_mm']:.1f}"],
            ["head height, bend +45, 5 mm", f"{e4['ext5_bend+45']['height_mm']:.1f}", f"{e5['ext5_bend+45']['height_mm']:.1f}"],
            ["swept volume [cm³]", f"{e4['swept']['volume_cm3']:.2f}", f"{e5['swept']['volume_cm3']:.2f}"],
            ["swept L x W x H [mm]", f"{e4['swept']['length_mm']:.0f} x {e4['swept']['width_mm']:.0f} x {e4['swept']['height_mm']:.0f}",
             f"{e5['swept']['length_mm']:.0f} x {e5['swept']['width_mm']:.0f} x {e5['swept']['height_mm']:.0f}"],
            ["contra-angle head Ø / height", "9.4–9.8 / 13.5–15.5 [S]", "21.5–22.9 with bur [S]"],
            ["molar opening (mean±SD)", "1st: 35.1±4.9 [S]", "2nd: 29.2±4.7 [S]"]]
    tb = a.table(cellText=rows, loc="center", cellLoc="center", colWidths=[0.46, 0.27, 0.27]); tb.auto_set_font_size(False); tb.set_fontsize(7.5); tb.scale(1.25, 1.6); a.set_title("In-mouth envelope")
    a = fig.add_subplot(gs[1, 0:2])
    for nm, c, ls in (("+45", "tab:red", "-"), ("0", "tab:blue", "-"), ("5", "tab:green", "-"), ("-45", "tab:purple", "-")):
        X = e5["_sil"][nm]; a.scatter((X[:, 0] - H_L) * 1e3, X[:, 1] * 1e3, s=0.3, color=c, alpha=0.25)
        a.scatter([], [], color=c, s=12, label={"0": "v5 parked, bend 0", "5": "v5 5 mm, bend 0", "+45": "v5 5 mm, bend +45", "-45": "v5 5 mm, bend -45"}[nm])
    X = e4["_sil"]["5"]; a.scatter((X[:, 0] - H_L) * 1e3, X[:, 1] * 1e3, s=0.2, color="0.6", alpha=0.08); a.scatter([], [], color="0.6", s=12, label="v4 5 mm, bend 0")
    a.add_patch(Rectangle((-40, -6.5), 40, 13, fc="0.85", ec="0.5")); a.add_patch(Rectangle((-40, -5.25), 40, 10.5, fc="none", ec="tab:green", ls="--"))
    a.text(-39, 7, "handle v4/v5a Ø13 (grey), v5b Ø10.5 (green dashed)", fontsize=7)
    # contra-angle head reference (Bien-Air CA 1:5: head Ø9.8, height 15.5, 22.9 with bur) drawn at the same reach
    a.add_patch(Rectangle((22, -15.5 + 4.9), 9.8, 15.5, fc="none", ec="k", ls=":")); a.plot([26.9, 26.9], [-10.6, -18.0], "k:", lw=2)
    a.text(20, 6.5, "contra-angle head Ø9.8 x 15.5 mm\n+ 19 mm bur (22.9 mm) [S]", fontsize=7)
    a.plot([24, 44], [-14, -24], color="tab:brown", lw=1.5); a.text(30, -26, "hand excavator shank ~Ø2 mm (E)", fontsize=7, color="tab:brown")
    for yy, lab in ((35.1, "1st-molar opening 35.1 mm"), (29.2, "2nd-molar 29.2 mm"), (19.8, "2nd-molar mean-2SD 19.8 mm")):
        a.annotate("", xy=(48, 6), xytext=(48, 6 - yy), arrowprops=dict(arrowstyle="<->", color="0.4")); a.text(48.5, 6 - yy, lab, fontsize=7, color="0.3")
    a.set_aspect("equal"); a.set_xlim(-42, 62); a.set_ylim(-32, 10); a.set_xlabel("mm beyond the handle end"); a.set_ylabel("mm (vertical)")
    a.set_title("Side view of the in-mouth part (roll 0) with references"); a.legend(fontsize=7, loc="lower left")
    a = fig.add_subplot(gs[1, 2]); lo, vox = e5["_lo"], e5["_vox"]
    ext = [(lo[1]) * 1e3, (lo[1] + e5["_yz"].shape[0] * vox) * 1e3, (lo[2]) * 1e3, (lo[2] + e5["_yz"].shape[1] * vox) * 1e3]
    a.imshow(e5["_yz"].T, origin="lower", extent=ext, cmap="Blues", alpha=0.8)
    a.contour(e4["_yz"].T, levels=[0.5], origin="lower", extent=ext, colors="0.4", linewidths=0.8)
    a.set_title(f"Swept volume, end view (roll ±90, bend ±45, 0–5 mm)\nv5 {e5['swept']['volume_cm3']:.2f} cm³ (blue), v4 outline grey"); a.set_xlabel("y [mm]"); a.set_ylabel("z [mm]")
    fig.tight_layout(); fig.savefig(os.path.join(HERE, "v5_handle_mouth_compare.png"), dpi=90); plt.close(fig)

if __name__ == "__main__":
    main()
