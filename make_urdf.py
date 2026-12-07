"""Generate dental_instrument.urdf with physically consistent masses/inertias.

Frame convention (all SI units, metres / kg):
  base frame = back end of the handle, +X along the handle toward the patient,
  +Z up, +Y to the left. The neck pitch joint bends the tip toward -Z (downward)
  for positive angles.
"""
import numpy as np, os

RHO_AL, RHO_STEEL = 2700.0, 7900.0

# ---- geometry (metres) ----
H_L, H_R = 0.135, 0.0045         # handle 135 mm x 9 mm dia
NECK_L, NECK_R = 0.012, 0.0030   # neck 12 mm x 6 mm dia (houses cable pair)
PULLEY_R, PULLEY_W = 0.0025, 0.003  # 2.5 mm radius pulley (cable wrap radius)
SHANK_L, SHANK_R = 0.004, 0.0012    # short straight shank after the pulley
TIP_L, TIP_R = 0.018, 0.00075       # 18 mm working tip, 1.5 mm dia
TIP_ANGLE = np.deg2rad(25.0)        # fixed contra-angle, tip bent DOWN 25 deg

# handle mass: aluminium tube shell + internals (2 micro-motors, drum, tensioner)
H_MASS = 0.045

def cyl_inertia_local(m, r, L):
    """Solid cylinder, axis along local z."""
    a = m * (3 * r * r + L * L) / 12.0
    return np.diag([a, a, m * r * r / 2.0])

def rot_y(b):
    c, s = np.cos(b), np.sin(b); return np.array([[c,0,s],[0,1,0],[-s,0,c]])
def rot_x(a):
    c, s = np.cos(a), np.sin(a); return np.array([[1,0,0],[0,c,-s],[0,s,c]])

def combine(parts):
    """parts: list of (mass, com_xyz, I_about_own_com_in_link_frame)."""
    M = sum(p[0] for p in parts)
    com = sum(p[0] * np.asarray(p[1]) for p in parts) / M
    I = np.zeros((3, 3))
    for m, c, Ic in parts:
        d = np.asarray(c) - com
        I += Ic + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return M, com, I

def inertial_xml(M, com, I):
    return (f'<inertial><origin xyz="{com[0]:.6g} {com[1]:.6g} {com[2]:.6g}" rpy="0 0 0"/>'
            f'<mass value="{M:.6g}"/>'
            f'<inertia ixx="{I[0,0]:.4e}" ixy="{I[0,1]:.4e}" ixz="{I[0,2]:.4e}" '
            f'iyy="{I[1,1]:.4e}" iyz="{I[1,2]:.4e}" izz="{I[2,2]:.4e}"/></inertial>')

def build():
    # handle: cylinder axis along x -> rotate local z onto x (pitch +90 deg)
    Ry90 = rot_y(np.pi / 2)
    hI = Ry90 @ cyl_inertia_local(H_MASS, H_R, H_L) @ Ry90.T
    handle = (H_MASS, [H_L / 2, 0, 0], hI)

    neck_m = RHO_STEEL * np.pi * NECK_R**2 * NECK_L
    nI = Ry90 @ cyl_inertia_local(neck_m, NECK_R, NECK_L) @ Ry90.T
    neck = (neck_m, [NECK_L / 2, 0, 0], nI)

    # tip_link = pulley (axis along y) + shank (along x) + angled tip rod
    Rx90 = rot_x(np.pi / 2)
    pm = RHO_STEEL * np.pi * PULLEY_R**2 * PULLEY_W
    pulley = (pm, [0, 0, 0], Rx90 @ cyl_inertia_local(pm, PULLEY_R, PULLEY_W) @ Rx90.T)
    sm = RHO_STEEL * np.pi * SHANK_R**2 * SHANK_L
    shank = (sm, [SHANK_L / 2, 0, 0], Ry90 @ cyl_inertia_local(sm, SHANK_R, SHANK_L) @ Ry90.T)
    tdir = np.array([np.cos(TIP_ANGLE), 0, -np.sin(TIP_ANGLE)])
    tip_start = np.array([SHANK_L, 0, 0])
    beta = np.pi / 2 + TIP_ANGLE           # rotates local z onto tdir
    Rb = rot_y(beta)
    tm = RHO_STEEL * np.pi * TIP_R**2 * TIP_L
    tip_c = tip_start + tdir * TIP_L / 2
    tiprod = (tm, tip_c, Rb @ cyl_inertia_local(tm, TIP_R, TIP_L) @ Rb.T)
    tip_end = tip_start + tdir * TIP_L

    M_h, c_h, I_h = combine([handle])
    M_n, c_n, I_n = combine([neck])
    M_t, c_t, I_t = combine([pulley, shank, tiprod])

    urdf = f'''<?xml version="1.0"?>
<!-- Dental hand instrument with 2-DOF cable-driven neck (concept v1).
     Units: m, kg. Base frame at back of handle, +X toward patient, +Z up.
     Joint index 0 = neck_roll  (about handle axis X, driven via roll drive)
     Joint index 1 = neck_bend  (pitch about Y at the neck pulley, cable/tendon driven)
     Joint index 2 = tip_point_joint (fixed, frame at the working tip end) -->
<robot name="dental_cable_neck_instrument">
  <material name="alu"><color rgba="0.72 0.74 0.78 1"/></material>
  <material name="steel"><color rgba="0.55 0.57 0.60 1"/></material>
  <material name="pulley"><color rgba="0.85 0.55 0.15 1"/></material>
  <material name="tipc"><color rgba="0.20 0.45 0.85 1"/></material>
  <material name="red"><color rgba="0.9 0.1 0.1 1"/></material>

  <!-- HANDLE (base link, fixed in the sim = hand grip). 135 mm x 9 mm, Al shell
       + rotation motor/drum (rear), translation motor/tensioner (middle): {M_h*1000:.1f} g -->
  <link name="handle">
    {inertial_xml(M_h, c_h, I_h)}
    <visual><origin xyz="{H_L/2} 0 0" rpy="0 1.5708 0"/><geometry><cylinder radius="{H_R}" length="{H_L}"/></geometry><material name="alu"/></visual>
    <collision><origin xyz="{H_L/2} 0 0" rpy="0 1.5708 0"/><geometry><cylinder radius="{H_R}" length="{H_L}"/></geometry></collision>
  </link>

  <!-- J0 neck_roll: rotation about the handle axis (+X) at the handle/neck interface,
       x = {H_L*1000:.0f} mm from the back of the handle. Limit +/-90 deg. -->
  <joint name="neck_roll" type="revolute">
    <parent link="handle"/><child link="neck"/>
    <origin xyz="{H_L} 0 0" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-1.5708" upper="1.5708" effort="0.02" velocity="3.0"/>
    <dynamics damping="5e-06" friction="0.0"/>
  </joint>

  <!-- NECK: steel tube {NECK_L*1000:.0f} mm x {2*NECK_R*1000:.0f} mm, carries the antagonistic cable pair: {M_n*1000:.2f} g -->
  <link name="neck">
    {inertial_xml(M_n, c_n, I_n)}
    <visual><origin xyz="{NECK_L/2} 0 0" rpy="0 1.5708 0"/><geometry><cylinder radius="{NECK_R}" length="{NECK_L}"/></geometry><material name="steel"/></visual>
    <collision><origin xyz="{NECK_L/2} 0 0" rpy="0 1.5708 0"/><geometry><cylinder radius="{NECK_R}" length="{NECK_L}"/></geometry></collision>
  </link>

  <!-- J1 neck_bend: pitch about +Y at the pulley centre, {NECK_L*1000:.0f} mm beyond J0.
       Positive angle bends the tip DOWN (-Z). Limit +/-45 deg. Pulley radius {PULLEY_R*1000:.1f} mm. -->
  <joint name="neck_bend" type="revolute">
    <parent link="neck"/><child link="tip_link"/>
    <origin xyz="{NECK_L} 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.7854" upper="0.7854" effort="0.03" velocity="3.0"/>
    <dynamics damping="5e-06" friction="0.0"/>
  </joint>

  <!-- TIP LINK: pulley + {SHANK_L*1000:.0f} mm shank + {TIP_L*1000:.0f} mm working tip bent down {np.rad2deg(TIP_ANGLE):.0f} deg: {M_t*1000:.2f} g -->
  <link name="tip_link">
    {inertial_xml(M_t, c_t, I_t)}
    <visual><origin xyz="0 0 0" rpy="1.5708 0 0"/><geometry><cylinder radius="{PULLEY_R}" length="{PULLEY_W}"/></geometry><material name="pulley"/></visual>
    <visual><origin xyz="{SHANK_L/2} 0 0" rpy="0 1.5708 0"/><geometry><cylinder radius="{SHANK_R}" length="{SHANK_L}"/></geometry><material name="steel"/></visual>
    <visual><origin xyz="{tip_c[0]:.6g} 0 {tip_c[2]:.6g}" rpy="0 {beta:.5f} 0"/><geometry><cylinder radius="{TIP_R}" length="{TIP_L}"/></geometry><material name="tipc"/></visual>
    <collision><origin xyz="0 0 0" rpy="1.5708 0 0"/><geometry><cylinder radius="{PULLEY_R}" length="{PULLEY_W}"/></geometry></collision>
    <collision><origin xyz="{tip_c[0]:.6g} 0 {tip_c[2]:.6g}" rpy="0 {beta:.5f} 0"/><geometry><cylinder radius="{TIP_R}" length="{TIP_L}"/></geometry></collision>
  </link>

  <!-- J2 fixed marker at the working end of the tip (for tip-position error) -->
  <joint name="tip_point_joint" type="fixed">
    <parent link="tip_link"/><child link="tip_point"/>
    <origin xyz="{tip_end[0]:.6g} 0 {tip_end[2]:.6g}" rpy="0 0 0"/>
  </joint>
  <link name="tip_point">
    <inertial><origin xyz="0 0 0"/><mass value="1e-6"/><inertia ixx="1e-12" ixy="0" ixz="0" iyy="1e-12" iyz="0" izz="1e-12"/></inertial>
    <visual><geometry><sphere radius="0.0008"/></geometry><material name="red"/></visual>
  </link>
</robot>
'''
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "dental_instrument.urdf")
    open(out, "w").write(urdf)
    print(f"wrote {out}\n masses g: handle {M_h*1e3:.1f}, neck {M_n*1e3:.2f}, tip_link {M_t*1e3:.3f}")
    print(f" tip end in tip_link frame (mm): {tip_end*1e3}")

if __name__ == "__main__":
    build()
