"""MuJoCo model built from the v5 CAD (legs on the sides of a low box; otherwise as model_v4) (cad/biped_v5, 10 servos): per leg hip yaw (C046, 5 V), hip roll (12 V), hip pitch (C044, 5 V),
knee (12 V), ankle (12 V). Masses and inertias from the printed part meshes (40 % infill, 4 walls: about 60 % of solid PLA), servos
as boxes at their real place (12 V 59 g weighed, C044 / C046 57 g), boards, Nano, splitters and cables as small masses in the torso.

Bodies: torso (low box between the hips, towers, lid, both yaw servos, electronics), yawbr_{l,r} (yaw bracket + hip-roll servo), hip_{l,r} (cross bracket),
thigh_{l,r} (thigh + hip-pitch servo + knee servo), shank_{l,r} (shank + ankle servo), foot_{l,r}.
Not trained yet; used for mass, centre of mass and gravity loads (static_load.py), and later for training.
"""
import json, os
import numpy as np
import mujoco
import model_v3
from model_v3 import combine, inertial_xml, SERVO_BOX

HERE = os.path.dirname(os.path.abspath(__file__)); REPO = os.path.dirname(os.path.dirname(HERE))
CAD = os.path.join(REPO, "cad", "biped_v5")
P = json.load(open(os.path.join(CAD, "biped_v5_params.json")))
FILL, PLA = 0.6, 1.24e-3
MASS = {"yaw": 0.057, "roll": 0.059, "pitch": 0.057, "knee": 0.059, "ankle": 0.059}   # C046, 12 V, C044, 12 V, 12 V
ELEC_G = dict(boards=2 * 10.0, nano=5.5, splitters=2 * 3.0, cables=12.0)
JOINTS = [f"{j}_{s}" for s in "lr" for j in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle")]


def part_inertial(name):
    import trimesh
    m = trimesh.load(os.path.join(CAD, f"{name}.stl"))
    mass = m.volume * PLA * FILL / 1000.0; mm = m.copy(); mm.density = mass / m.volume
    return mass, np.array(m.center_mass) / 1000.0, np.array(mm.moment_inertia) * 1e-6


def servo_inertial(key, mass):
    sv = P["servos"][key]; ex, ez = np.array(sv["ex"]), np.array(sv["ez"]); ey = np.cross(ez, ex)
    c = (np.array(sv["p"]) - 12.5 * ex) / 1000.0
    a, b_, d = SERVO_BOX / 1000.0
    Il = mass / 12.0 * np.diag([b_ ** 2 + d ** 2, a ** 2 + d ** 2, a ** 2 + b_ ** 2])
    R = np.column_stack([ex, ey, ez]); return mass, c, R @ Il @ R.T


def build_xml(dt=0.002, masses=None):
    sm = {**MASS, **(masses or {})}
    zy, zr, zp, zk, za, hy = (P[k] / 1000 for k in ("Z_YAW", "Z_ROLL", "Z_PITCH", "Z_KNEE", "Z_ANKLE", "HY"))
    t_items = [part_inertial("torso"), part_inertial("lid"), servo_inertial("yaw_l", sm["yaw"]), servo_inertial("yaw_r", sm["yaw"])]
    zb = (P["Z_BOARD"] + 4) / 1000
    for k, g in ELEC_G.items():
        z = (P["TORSO_TOP"] + 3) / 1000 if k == "nano" else zb if k == "boards" else (P["Z_FLOOR"] + 8) / 1000
        t_items.append((g / 1000, np.array([0, 0, z]), np.eye(3) * 2e-7))
    torso = combine(t_items, np.array([0, 0, zy]))
    legs = ""
    for s, sg in (("l", 1), ("r", -1)):
        o = lambda z: np.array([0, sg * hy, z])
        yb = combine([part_inertial(f"yawbr_{s}"), servo_inertial(f"roll_{s}", sm["roll"])], o(zy))
        hip = combine([part_inertial(f"hip_{s}")], o(zr))
        thigh = combine([part_inertial(f"thigh_{s}"), servo_inertial(f"pitch_{s}", sm["pitch"]), servo_inertial(f"knee_{s}", sm["knee"])], o(zp))
        shank = combine([part_inertial(f"shank_{s}"), servo_inertial(f"ankle_{s}", sm["ankle"])], o(zk))
        foot = combine([part_inertial(f"foot_{s}")], o(za))
        legs += f"""
      <body name="yawbr_{s}" pos="0 {sg*hy:.4f} 0">
        <joint name="hip_yaw_{s}" axis="0 0 1" range="-0.79 0.79"/>
        {inertial_xml(*yb)}
        <body name="hip_{s}" pos="0 0 {zr-zy:.4f}">
          <joint name="hip_roll_{s}" axis="1 0 0" range="-0.52 0.52"/>
          {inertial_xml(*hip)}
          <body name="thigh_{s}" pos="0 0 {zp-zr:.4f}">
            <joint name="hip_pitch_{s}" axis="0 1 0" range="-1.05 1.05"/>
            {inertial_xml(*thigh)}
            <geom type="box" size="0.016 0.021 0.035" pos="0 0 -0.04" contype="2" conaffinity="1" mass="0" rgba=".8 .62 .36 1"/>
            <body name="shank_{s}" pos="0 0 {zk-zp:.4f}">
              <joint name="knee_{s}" axis="0 1 0" range="-0.17 1.92"/>
              {inertial_xml(*shank)}
              <geom type="box" size="0.016 0.021 0.025" pos="0 0 -0.03" contype="2" conaffinity="1" mass="0" rgba=".7 .55 .35 1"/>
              <body name="foot_{s}" pos="0 0 {za-zk:.4f}">
                <joint name="ankle_{s}" axis="0 1 0" range="-0.79 0.79"/>
                {inertial_xml(*foot)}
                <geom name="foot_{s}" type="box" size="0.0600 0.026 0.002" pos="0.0080 0 {0.002-za:.4f}" contype="2" conaffinity="1" mass="0" rgba=".9 .5 .3 1"/>
              </body>
            </body>
          </body>
        </body>
      </body>"""
    tx, ty = P["TX"] / 1000, P["TY"] / 1000; zf, zt = P["Z_FLOOR"] / 1000, P["TORSO_TOP"] / 1000
    xml = f"""
<mujoco>
  <compiler angle="radian"/>
  <option timestep="{dt}" integrator="implicitfast"/>
  <visual><global offwidth="960" offheight="540"/></visual>
  <worldbody>
    <light pos="0 0 2" dir="0 0 -1"/>
    <geom name="floor" type="plane" size="3 3 0.1" contype="1" conaffinity="1" friction="0.9 0.02 0.001" rgba=".85 .87 .85 1"/>
    <body name="torso" pos="0 0 {zy:.4f}">
      <freejoint name="root"/>
      {inertial_xml(*torso)}
      <geom name="torso" type="box" size="{tx:.4f} {ty:.4f} {(zt-zf)/2:.4f}" pos="0 0 {(zt+zf)/2-zy:.4f}" contype="2" conaffinity="1" mass="0" rgba=".9 .9 .95 1"/>
      <site name="imu" pos="0 0 {zt-zy+0.003:.4f}"/>
      {legs}
    </body>
  </worldbody>
  <actuator>{"".join(f'<motor name="{j}" joint="{j}" gear="1"/>' for j in JOINTS)}</actuator>
</mujoco>"""
    return xml, list(JOINTS)


def build(dt=0.002, masses=None):
    xml, j = build_xml(dt, masses); return mujoco.MjModel.from_xml_string(xml), j


if __name__ == "__main__":
    m, j = build(); d = mujoco.MjData(m); mujoco.mj_forward(m, d)
    print(f"total {m.body_subtreemass[1]*1000:.0f} g, CoM height (legs straight) {d.subtree_com[1][2]*1000:.0f} mm")
    print({m.body(i).name: round(m.body_mass[i] * 1000) for i in range(1, m.nbody)})
