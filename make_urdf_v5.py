"""v5 URDFs: v4 neck with the pulley carry-over fixed (0.45 mm cable on a 3.0 mm wrap radius -> Ø7 mm neck),
pneumatic tip extension (Ø7 mm single-acting piston in the handle + return spring) and air-released wrap-spring
locks at both pivots. Two handle layouts:
  a: bend + roll motors stay in the handle  (Ø13 mm, ~102 g, estimate)
  b: motors + valves in the console, Bowden remote drive, quick-exhaust valves in the handle (Ø10.5 mm, ~40 g, estimate)
Base frame = back end of the handle, +X toward the patient, +Z up. Reuses v1 helpers; earlier files untouched.
  python make_urdf_v5.py   -> dental_instrument_v5a.urdf, dental_instrument_v5b.urdf"""
import os, numpy as np
from make_urdf import (RHO_STEEL, H_L, NECK_L, PULLEY_W, TIP_ANGLE, cyl_inertia_local, rot_x, rot_y, combine, inertial_xml)
LAYOUTS = {"a": dict(H_R=0.0065, H_MASS=0.1024), "b": dict(H_R=0.00525, H_MASS=0.0402)}   # see README_v5 mass budget
NECK_R = 0.0035         # 7 mm neck: 6 mm pulley + 0.45 mm cables + wrap-spring lock hub + roll bearing
PULLEY_R = 0.0030       # cable wrap radius 3.0 mm (v4 URDF still drew 3.5 mm)

SHANK_L, SHANK_R = 0.005, 0.0012          # 5 mm shank (v2: 4 mm) -> rod-neck gap >= 0.5 mm at -45 deg
SLEEVE_L, SLEEVE_RO, SLEEVE_RI = 0.014, 0.0012, 0.000825  # 14 mm guide sleeve, 2.4 mm OD
ROD_L, ROD_R = 0.014, 0.0008              # 1.6 mm rod = sleeve length -> FLUSH when parked
STROKE_HW = 0.0055                        # 5 mm working + 0.5 mm; at 5 mm still 9 mm (5.6 x d) guided
BEND_EFFORT = 0.150                       # N*m: > 6 N side trip x 22 mm lever (133 mN*m)
ROLL_EFFORT = 0.150
EXT_EFFORT, EXT_VEL = 12.0, 0.50

def build(layout):
    H_R, H_MASS_V3 = LAYOUTS[layout]["H_R"], LAYOUTS[layout]["H_MASS"]
    Ry90, Rx90 = rot_y(np.pi / 2), rot_x(np.pi / 2)
    handle = (H_MASS_V3, [H_L / 2, 0, 0], Ry90 @ cyl_inertia_local(H_MASS_V3, H_R, H_L) @ Ry90.T)
    nm = RHO_STEEL * np.pi * NECK_R**2 * NECK_L
    neck = (nm + 0.0004, [NECK_L / 2, 0, 0], Ry90 @ cyl_inertia_local(nm + 0.0004, NECK_R, NECK_L) @ Ry90.T)  # + encoder chip
    tdir = np.array([np.cos(TIP_ANGLE), 0, -np.sin(TIP_ANGLE)]); tip_start = np.array([SHANK_L, 0, 0])
    beta = np.pi / 2 + TIP_ANGLE; Rb = rot_y(beta)
    pm = RHO_STEEL * np.pi * PULLEY_R**2 * PULLEY_W + 0.0001                           # + diametral magnet
    pulley = (pm, [0, 0, 0], Rx90 @ cyl_inertia_local(pm, PULLEY_R, PULLEY_W) @ Rx90.T)
    sm = RHO_STEEL * np.pi * SHANK_R**2 * SHANK_L
    shank = (sm, [SHANK_L / 2, 0, 0], Ry90 @ cyl_inertia_local(sm, SHANK_R, SHANK_L) @ Ry90.T)
    slm = RHO_STEEL * np.pi * (SLEEVE_RO**2 - SLEEVE_RI**2) * SLEEVE_L; sl_c = tip_start + tdir * SLEEVE_L / 2
    sleeve = (slm, sl_c, Rb @ cyl_inertia_local(slm, SLEEVE_RO, SLEEVE_L) @ Rb.T)
    M_t, c_t, I_t = combine([pulley, shank, sleeve])
    rm = RHO_STEEL * np.pi * ROD_R**2 * ROD_L
    M_s, c_s, I_s = combine([(rm, [ROD_L / 2, 0, 0], Ry90 @ cyl_inertia_local(rm, ROD_R, ROD_L) @ Ry90.T)])
    M_h, c_h, I_h = combine([handle]); M_n, c_n, I_n = combine([neck])
    cyl = lambda xyz, rpy, r, l: f'<origin xyz="{xyz}" rpy="{rpy}"/><geometry><cylinder radius="{r}" length="{l}"/></geometry>'
    urdf = f'''<?xml version="1.0"?>
<!-- Dental instrument v5{layout} (pneumatic extension + air-released pivot locks). Units m, kg. Base frame at back of handle, +X to patient, +Z up.
  J0 neck_roll  revolute  X   +/-90 deg
  J1 neck_bend  revolute  Y   +/-45 deg (+ = down); 0.45 mm 7x19 cable loop on r 3.0 mm pulley, encoder + wrap-spring lock
  J2 tip_extend prismatic along the 25-deg tip axis; q = 0 PARKED (flush), 5 mm working stroke; Ø7 mm single-acting
                piston in the handle drives a push wire; return spring + eddy damper retract when the chamber vents
  J3 tip_point  fixed marker at the rod end -->
<robot name="dental_cable_neck_instrument_v5{layout}">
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
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), f"dental_instrument_v5{layout}.urdf"); open(out, "w").write(urdf)
    print(f"wrote {out}: layout {layout}, handle {M_h*1e3:.1f} g, neck {M_n*1e3:.2f} g, tip_link {M_t*1e3:.3f} g, rod {M_s*1e3:.3f} g")

if __name__ == "__main__":
    for lay in LAYOUTS: build(lay)
