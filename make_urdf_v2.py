"""v2 URDF: roll + bend + telescoping tip extension (prismatic, translation motor).

Base frame = back end of the handle, +X toward the patient, +Z up.
Reuses the v1 helpers (make_urdf.py is untouched)."""
import os, numpy as np
from make_urdf import (RHO_STEEL, H_L, H_R, NECK_L, NECK_R, PULLEY_R, PULLEY_W, SHANK_L, SHANK_R,
                       TIP_ANGLE, H_MASS, cyl_inertia_local, rot_x, rot_y, combine, inertial_xml)

SLEEVE_L, SLEEVE_RO, SLEEVE_RI = 0.012, 0.0010, 0.00065   # fixed outer guide sleeve, 2.0 mm OD
ROD_L, ROD_R = 0.018, 0.0006                              # telescoping tip rod, 1.2 mm dia, 18 mm
STROKE = 0.009                                            # 0..9 mm hardware stroke (0.5..8.5 mm commanded)
H_MASS_V2 = H_MASS + 0.006   # + translation motor (lead-screw micro-stepper) replaces tensioner motor; + spring tensioner

def build():
    Ry90, Rx90 = rot_y(np.pi / 2), rot_x(np.pi / 2)
    handle = (H_MASS_V2, [H_L / 2, 0, 0], Ry90 @ cyl_inertia_local(H_MASS_V2, H_R, H_L) @ Ry90.T)
    nm = RHO_STEEL * np.pi * NECK_R**2 * NECK_L
    neck = (nm, [NECK_L / 2, 0, 0], Ry90 @ cyl_inertia_local(nm, NECK_R, NECK_L) @ Ry90.T)

    tdir = np.array([np.cos(TIP_ANGLE), 0, -np.sin(TIP_ANGLE)])
    tip_start = np.array([SHANK_L, 0, 0]); beta = np.pi / 2 + TIP_ANGLE; Rb = rot_y(beta)
    pm = RHO_STEEL * np.pi * PULLEY_R**2 * PULLEY_W
    pulley = (pm, [0, 0, 0], Rx90 @ cyl_inertia_local(pm, PULLEY_R, PULLEY_W) @ Rx90.T)
    sm = RHO_STEEL * np.pi * SHANK_R**2 * SHANK_L
    shank = (sm, [SHANK_L / 2, 0, 0], Ry90 @ cyl_inertia_local(sm, SHANK_R, SHANK_L) @ Ry90.T)
    slm = RHO_STEEL * np.pi * (SLEEVE_RO**2 - SLEEVE_RI**2) * SLEEVE_L
    sl_c = tip_start + tdir * SLEEVE_L / 2
    sleeve = (slm, sl_c, Rb @ cyl_inertia_local(slm, SLEEVE_RO, SLEEVE_L) @ Rb.T)
    M_t, c_t, I_t = combine([pulley, shank, sleeve])

    # slider frame: origin at tip_start, x along the tip axis (joint origin rpy pitches x onto tdir)
    rm = RHO_STEEL * np.pi * ROD_R**2 * ROD_L
    M_s, c_s, I_s = combine([(rm, [ROD_L / 2, 0, 0], Ry90 @ cyl_inertia_local(rm, ROD_R, ROD_L) @ Ry90.T)])
    M_h, c_h, I_h = combine([handle]); M_n, c_n, I_n = combine([neck])

    urdf = f'''<?xml version="1.0"?>
<!-- Dental instrument v2: 3-DOF neck/tip. Units m, kg. Base frame at back of handle, +X to patient, +Z up.
     J0 neck_roll   revolute  about X  (roll drive)
     J1 neck_bend   revolute  about Y  (cable/pulley, rotation motor drum at rear; spring-preloaded then locked)
     J2 tip_extend  prismatic along the 25-deg tip axis (translation motor via push-pull wire through the neck)
     J3 tip_point_joint fixed marker at the working end of the telescoping rod -->
<robot name="dental_cable_neck_instrument_v2">
  <material name="alu"><color rgba="0.72 0.74 0.78 1"/></material>
  <material name="steel"><color rgba="0.55 0.57 0.60 1"/></material>
  <material name="pulley"><color rgba="0.85 0.55 0.15 1"/></material>
  <material name="sleeve"><color rgba="0.30 0.30 0.35 1"/></material>
  <material name="tipc"><color rgba="0.20 0.45 0.85 1"/></material>
  <material name="red"><color rgba="0.9 0.1 0.1 1"/></material>

  <!-- HANDLE 135 x 9 mm, {M_h*1e3:.0f} g incl. rotation motor + drum, translation motor, spring tensioner -->
  <link name="handle">
    {inertial_xml(M_h, c_h, I_h)}
    <visual><origin xyz="{H_L/2} 0 0" rpy="0 1.5708 0"/><geometry><cylinder radius="{H_R}" length="{H_L}"/></geometry><material name="alu"/></visual>
    <collision><origin xyz="{H_L/2} 0 0" rpy="0 1.5708 0"/><geometry><cylinder radius="{H_R}" length="{H_L}"/></geometry></collision>
  </link>

  <!-- J0 at x = 135 mm, +/-90 deg -->
  <joint name="neck_roll" type="revolute">
    <parent link="handle"/><child link="neck"/>
    <origin xyz="{H_L} 0 0" rpy="0 0 0"/><axis xyz="1 0 0"/>
    <limit lower="-1.5708" upper="1.5708" effort="0.02" velocity="3.0"/>
    <dynamics damping="5e-06" friction="0.0"/>
  </joint>
  <link name="neck">
    {inertial_xml(M_n, c_n, I_n)}
    <visual><origin xyz="{NECK_L/2} 0 0" rpy="0 1.5708 0"/><geometry><cylinder radius="{NECK_R}" length="{NECK_L}"/></geometry><material name="steel"/></visual>
    <collision><origin xyz="{NECK_L/2} 0 0" rpy="0 1.5708 0"/><geometry><cylinder radius="{NECK_R}" length="{NECK_L}"/></geometry></collision>
  </link>

  <!-- J1 at the pulley centre, 12 mm past J0, +/-45 deg (+ = tip down) -->
  <joint name="neck_bend" type="revolute">
    <parent link="neck"/><child link="tip_link"/>
    <origin xyz="{NECK_L} 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-0.7854" upper="0.7854" effort="0.03" velocity="3.0"/>
    <dynamics damping="5e-06" friction="0.0"/>
  </joint>
  <!-- pulley + shank + fixed 12 mm guide sleeve (2.0 mm OD) on the 25-deg tip axis: {M_t*1e3:.2f} g -->
  <link name="tip_link">
    {inertial_xml(M_t, c_t, I_t)}
    <visual><origin xyz="0 0 0" rpy="1.5708 0 0"/><geometry><cylinder radius="{PULLEY_R}" length="{PULLEY_W}"/></geometry><material name="pulley"/></visual>
    <visual><origin xyz="{SHANK_L/2} 0 0" rpy="0 1.5708 0"/><geometry><cylinder radius="{SHANK_R}" length="{SHANK_L}"/></geometry><material name="steel"/></visual>
    <visual><origin xyz="{sl_c[0]:.6g} 0 {sl_c[2]:.6g}" rpy="0 {beta:.5f} 0"/><geometry><cylinder radius="{SLEEVE_RO}" length="{SLEEVE_L}"/></geometry><material name="sleeve"/></visual>
    <collision><origin xyz="0 0 0" rpy="1.5708 0 0"/><geometry><cylinder radius="{PULLEY_R}" length="{PULLEY_W}"/></geometry></collision>
    <collision><origin xyz="{sl_c[0]:.6g} 0 {sl_c[2]:.6g}" rpy="0 {beta:.5f} 0"/><geometry><cylinder radius="{SLEEVE_RO}" length="{SLEEVE_L}"/></geometry></collision>
  </link>

  <!-- J2 tip_extend: origin at the sleeve entry (4 mm past the pulley centre), frame pitched by the
       25-deg tip angle so local +X = tip axis. 0 = retracted (6 mm exposed), 9 mm hardware stroke.
       At full stroke the rod still overlaps the sleeve by 3 mm (guide-length concern, see report). -->
  <joint name="tip_extend" type="prismatic">
    <parent link="tip_link"/><child link="tip_rod"/>
    <origin xyz="{tip_start[0]} 0 0" rpy="0 {TIP_ANGLE:.5f} 0"/><axis xyz="1 0 0"/>
    <limit lower="0.0" upper="{STROKE}" effort="3.0" velocity="0.02"/>
    <dynamics damping="0.01" friction="0.0"/>
  </joint>
  <!-- telescoping rod 1.2 mm x 18 mm steel: {M_s*1e3:.3f} g -->
  <link name="tip_rod">
    {inertial_xml(M_s, c_s, I_s)}
    <visual><origin xyz="{ROD_L/2} 0 0" rpy="0 1.5708 0"/><geometry><cylinder radius="{ROD_R}" length="{ROD_L}"/></geometry><material name="tipc"/></visual>
    <collision><origin xyz="{ROD_L/2} 0 0" rpy="0 1.5708 0"/><geometry><cylinder radius="{ROD_R}" length="{ROD_L}"/></geometry></collision>
  </link>

  <joint name="tip_point_joint" type="fixed">
    <parent link="tip_rod"/><child link="tip_point"/><origin xyz="{ROD_L} 0 0" rpy="0 0 0"/>
  </joint>
  <link name="tip_point">
    <inertial><origin xyz="0 0 0"/><mass value="1e-6"/><inertia ixx="1e-12" ixy="0" ixz="0" iyy="1e-12" iyz="0" izz="1e-12"/></inertial>
    <visual><geometry><sphere radius="0.0007"/></geometry><material name="red"/></visual>
  </link>
</robot>
'''
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "dental_instrument_v2.urdf")
    open(out, "w").write(urdf)
    print(f"wrote {out}: handle {M_h*1e3:.1f} g, neck {M_n*1e3:.2f} g, tip_link {M_t*1e3:.3f} g, rod {M_s*1e3:.3f} g")

if __name__ == "__main__":
    build()
