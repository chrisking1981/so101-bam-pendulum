"""Cables of biped v4: 20 cm servo cables with a plug on each end, two separate daisy chains.

  12 V board (left in the torso) -> 1->2 splitter (low in the torso):  A -> hip roll L -> knee L -> ankle L
                                                                      B -> hip roll R -> knee R -> ankle R
  5 V board (right in the torso) -> 1->2 splitter (low in the torso):  A -> hip yaw L (C046) -> hip pitch L (C044)
                                                                     B -> hip yaw R (C046) -> hip pitch R (C044)
2026-12-01, as Chris built it: the legs are mirrored (leg servos' front horns inward, cable clips OUTSIDE), and the hip-pitch cable
goes from the yaw servo's out socket through the deck slot / side-wall opening of the torso and down the outside of the leg.
The 12 V leg cables still leave through the slot in the back wall.
The 12 V and 5 V servos never share a cable, a splitter or a board. Every servo has two sockets (in, out) on its back face
(S.x = -1.6, S.y = +-5.2, plug along -S.z, from the official STEP); the last servo of each chain uses one.
Every cable is 200 mm: what the route does not use is coiled up as slack (inside the torso, or in a loop at the thigh / shank clip).
Checks that each cable still reaches with the joints at their limits (yaw +-45, roll +-30, hip pitch +-60, knee 0..90, ankle +-45).

    uv run --no-project --python 3.12 --with trimesh --with manifold3d --with scipy --with networkx python cad/biped_v4_electronics.py
"""
import json, itertools
from pathlib import Path
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent; D = HERE / "biped_v4"
P = json.load(open(D / "biped_v4_params.json"))
SHAFT_X, CABLE = 12.5, 200.0
HY, ZD, ZB, ZL, TX = P["HY"], P["Z_DECK"], P["Z_BOARD"], P["Z_LID"], P["TX"]
DECK_TOP = ZD + 3.0


def w(key, sx, sy, sz):
    sv = P["servos"][key]; ex, ez = np.array(sv["ex"]), np.array(sv["ez"]); ey = np.cross(ez, ex)
    return np.array(sv["p"]) + (sx - SHAFT_X) * ex + sy * ey + sz * ez


def plug(key, port):
    sy = 5.2 if port == "in" else -5.2
    return w(key, -1.6, sy, -17.7), w(key, -1.6, sy, -23.0), w(key, -1.6, sy, -28.0)   # socket, end of plug body, cable exit


def link_of(key):
    s = key[-1]
    return {"yaw": "torso", "roll": f"yawbr_{s}", "pitch": f"thigh_{s}", "knee": f"thigh_{s}", "ankle": f"shank_{s}"}[key.split("_")[0]]


ring = lambda p, n: np.array(p) + np.array(n) * (1.6 + P["CABLE_D"] / 2 + 0.2)
CL = P["clips"]
meshes = {}
# boards: servo socket on top (biped_v4.py: box x -6..2, y yc +-4, 6 high). Splitters low between the yaw servos (gap y +-6.5)
board_top = ZB + 1.6
FLOOR_TOP = P["Z_FLOOR"] + 3.0
boards = {"12v": dict(src=np.array([-2.0, 14.5, board_top + 6.0])), "5v": dict(src=np.array([-2.0, -14.5, board_top + 6.0]))}
split = {}
for volt, cx in (("12v", 4.0), ("5v", -15.0)):
    c = np.array([cx, 0.0, FLOOR_TOP + 3.5])
    spl = trimesh.creation.box([14.0, 9.0, 7.0]); spl.apply_translation(c)
    meshes[f"split_{volt}"] = (spl, "torso", "#f2f2ee", f"Verdeelstukje 1 -> 2 ({volt.upper()})")
    top = c[2] + 3.5
    split[volt] = dict(sin=np.array([cx + 5, 0, top]), A=np.array([cx, 0, top]), B=np.array([cx - 5, 0, top]))

wires = []


def wire(name, volt, pts, slack_at=None, coil=None):
    """pts: [(point, link)]. The coil (slack) goes after index slack_at: coil = (centre, link, normal axis 'x'/'y'/'z')."""
    pts = [(np.array(p, float), l) for p, l in pts]
    L = sum(np.linalg.norm(a[0] - b[0]) for a, b in zip(pts, pts[1:]))
    anchors = [(p.tolist(), l) for p, l in pts]
    extra = CABLE - L
    if extra > 6 and slack_at is not None:
        c, link, ax = coil; c = np.array(c, float)
        u, v, nrm = {"z": ([1, 0, 0], [0, 1, 0], [0, 0, 1]), "y": ([1, 0, 0], [0, 0, 1], [0, 1, 0]), "x": ([0, 1, 0], [0, 0, 1], [1, 0, 0])}[ax]
        u, v, nrm = map(np.array, (u, v, nrm))
        r0 = 6.0; turns = max(1, int(np.ceil(extra / (2 * np.pi * r0) - 0.15))); r = extra / (2 * np.pi * turns)
        co = [(c + r * np.cos(2 * np.pi * k / 14) * u + r * np.sin(2 * np.pi * k / 14) * v + nrm * 1.8 * k / 14, link) for k in range(14 * turns + 1)]
        pts = pts[:slack_at + 1] + co + pts[slack_at + 1:]
    wires.append(dict(name=name, volt=volt, route_mm=round(L, 1), pts=[dict(p=[round(float(x), 2) for x in p], link=l) for p, l in pts], raw=anchors))


over = ZL - 3.0                       # height where cables cross over the boards
XO = -TX - 3.5                        # cables run down outside the back wall, behind the yaw bracket's sweep
# ---- 12 V: board -> splitter (down through the central deck hole)
sp = split["12v"]
wire("12V: bordje -> verdeelstukje", "12v",
     [(boards["12v"]["src"], "torso"), (boards["12v"]["src"] + [0, 0, 3], "torso"), ([-4, 4, over - 2], "torso"), ([-4, 0, ZD - 2], "torso"),
      ([sp["sin"][0], 0, sp["sin"][2] + 6], "torso"), (sp["sin"], "torso")], slack_at=3, coil=([14, 0, 270], "torso", "y"))
for side, s_ in (("l", 1), ("r", -1)):
    nm = "L" if side == "l" else "R"
    port = sp["A" if side == "l" else "B"]
    _, r_pe, r_pc = plug(f"roll_{side}", "in")
    wire(f"12V: verdeelstukje -> heup-rol {nm}", "12v",
         [(port, "torso"), (port + [0, 0, 5], "torso"), ([-TX + 1, s_ * 7, FLOOR_TOP + 8], "torso"), ([XO, s_ * 12, FLOOR_TOP + 6], "torso"),
          ([XO, s_ * 32, FLOOR_TOP - 6], "torso"), ([r_pc[0] - 2, s_ * (HY + 3), 232], f"yawbr_{side}"), (r_pc, f"yawbr_{side}"), (r_pe, f"yawbr_{side}")],
         slack_at=1, coil=([port[0] + (4 if side == "l" else -4), 0, 268 + (6 if side == "l" else 0)], "torso", "y"))
    _, ro_pe, ro_pc = plug(f"roll_{side}", "out"); _, k_pe, k_pc = plug(f"knee_{side}", "in")
    tclip = ring(*CL[f"thigh_{side}"][0])
    wire(f"12V: heup-rol -> knie {nm}", "12v",
         [(ro_pe, f"yawbr_{side}"), (ro_pc, f"yawbr_{side}"), ([-28, s_ * (HY + 9), 205], f"yawbr_{side}"),
          ([-20, s_ * (HY + 15), 192], f"hip_{side}"), ([-10, s_ * (HY + 24), 168], f"hip_{side}"),
          ([-8, s_ * (HY + 24.5), 156], f"thigh_{side}"), (tclip, f"thigh_{side}"),
          ([k_pc[0], s_ * (HY + 25.5), 104], f"thigh_{side}"), (k_pc, f"thigh_{side}"), (k_pe, f"thigh_{side}")],
         slack_at=6, coil=(tclip + [-9, 0, -8], f"thigh_{side}", "y"))
    _, ko_pe, ko_pc = plug(f"knee_{side}", "out"); _, a_pe, a_pc = plug(f"ankle_{side}", "in")
    sclip = ring(*CL[f"shank_{side}"][0])
    wire(f"12V: knie -> enkel {nm}", "12v",
         [(ko_pe, f"thigh_{side}"), (ko_pc, f"thigh_{side}"), ([ko_pc[0], s_ * (HY + 25.5), 86], f"thigh_{side}"),
          ([ko_pc[0] * 0.5, s_ * (HY + 25.5), 76], f"shank_{side}"), (sclip, f"shank_{side}"),
          ([a_pc[0], s_ * (HY + 25.5), 46], f"shank_{side}"), (a_pc, f"shank_{side}"), (a_pe, f"shank_{side}")],
         slack_at=4, coil=(sclip + [-9, 0, -4], f"shank_{side}", "y"))
# ---- 5 V: board -> splitter -> per side: yaw (C046) -> out socket -> through the side opening -> hip pitch (C044)
sp = split["5v"]
wire("5V: bordje -> verdeelstukje", "5v",
     [(boards["5v"]["src"], "torso"), (boards["5v"]["src"] + [0, 0, 3], "torso"), ([-4, -4, over - 2], "torso"), ([-6, 0, ZD - 2], "torso"),
      ([sp["sin"][0], 0, sp["sin"][2] + 6], "torso"), (sp["sin"], "torso")], slack_at=3, coil=([-14, 0, 266], "torso", "y"))
TY = P["TY"]
for side, s_ in (("l", 1), ("r", -1)):
    nm = "L" if side == "l" else "R"
    port = sp["A" if side == "l" else "B"]
    _, y_pe, y_pc = plug(f"yaw_{side}", "in"); _, yo_pe, yo_pc = plug(f"yaw_{side}", "out")
    wire(f"5V: verdeelstukje -> heup-yaw {nm} (C046)", "5v",
         [(port, "torso"), (port + [0, 0, 5], "torso"), ([-8, s_ * 3, ZD - 2], "torso"), ([-8, s_ * 3, DECK_TOP + 4], "torso"),
          (y_pc + [0, -s_ * 4, 3], "torso"), (y_pc, "torso"), (y_pe, "torso")],
         slack_at=3, coil=([-12, s_ * 14, over - 6], "torso", "z"))
    _, p_pe, p_pc = plug(f"pitch_{side}", "in")
    wire(f"5V: heup-yaw {nm} -> heup-pitch {nm} (C044)", "5v",
         [(yo_pe, "torso"), (yo_pc, "torso"), ([0, s_ * (TY + 2), ZD + 1.5], "torso"),
          ([-2, s_ * (HY + 21), P["Z_FLOOR"] - 6], f"yawbr_{side}"),
          ([-6, s_ * (HY + 24), P["Z_ROLL"] + 4], f"yawbr_{side}"), ([-6, s_ * (HY + 27), P["Z_ROLL"] - 14], f"hip_{side}"),
          ([p_pc[0], s_ * (HY + 29), p_pc[2] + 8], f"thigh_{side}"), (p_pc, f"thigh_{side}"), (p_pe, f"thigh_{side}")],
         slack_at=3, coil=([-2, s_ * (HY + 24), P["Z_FLOOR"] - 16], f"yawbr_{side}", "y"))

# plug bodies: both ends of every cable
plugs = []
for key in P["servos"]:
    for port in ("in", "out"):
        if port == "out" and (key.startswith("pitch") or key.startswith("ankle")): continue
        sock, pe, _ = plug(key, port); c = (sock + pe) / 2
        sv = P["servos"][key]; ez = np.array(sv["ez"]); ex = np.array(sv["ex"]); ey = np.cross(ez, ex)
        bx = trimesh.creation.box([3.5, 7.5, np.linalg.norm(pe - sock)])
        R = np.eye(4); R[:3, :3] = np.column_stack([ex, ey, ez]); R[:3, 3] = c; bx.apply_transform(R)
        plugs.append((bx, link_of(key)))
for volt in ("12v", "5v"):
    for k in ("sin", "A", "B"):
        bx = trimesh.creation.box([3.5, 7.5, 5.0]); bx.apply_translation(split[volt][k] + [0, 0, 1.0]); plugs.append((bx, "torso"))
    bx = trimesh.creation.box([3.5, 7.5, 5.0]); bx.apply_translation(boards[volt]["src"] - [0, 0, 2.5]); plugs.append((bx, "torso"))

# ---------------------------------------------------------------- reach check with the joints at their limits (MuJoCo FK)
import sys, mujoco
sys.path.insert(0, str(HERE.parent / "sim" / "biped6")); import model_v4
m, J = model_v4.build(); d = mujoco.MjData(m)
rest_origin = {"torso": np.array([0, 0, P["Z_YAW"]])}
for s, sg in (("l", 1), ("r", -1)):
    for b, z in (("yawbr", "Z_YAW"), ("hip", "Z_ROLL"), ("thigh", "Z_PITCH"), ("shank", "Z_KNEE"), ("foot", "Z_ANKLE")):
        rest_origin[f"{b}_{s}"] = np.array([0, sg * HY, P[z]])


def route_len(raw, q):
    d.qpos[:] = 0; d.qpos[2] = P["Z_YAW"] / 1000; d.qpos[3] = 1
    for j, v in q.items(): d.qpos[m.joint(j).qposadr[0]] = v
    mujoco.mj_kinematics(m, d)
    pts = []
    for p, l in raw:
        b = m.body(l).id; pts.append(d.xmat[b].reshape(3, 3) @ ((np.array(p) - rest_origin[l]) / 1000) + d.xpos[b])
    return 1000 * sum(np.linalg.norm(a - b) for a, b in zip(pts, pts[1:]))


lim = {"hip_yaw": (-0.79, 0.79), "hip_roll": (-0.52, 0.52), "hip_pitch": (-1.05, 1.05), "knee": (0.0, 1.57), "ankle": (-0.79, 0.79)}
report = {}
for wi in wires:
    best, worst_q = 0.0, None
    for combo in itertools.product(*[lim[k] for k in lim]):
        q = {f"{k}_{sd}": v for sd in "lr" for k, v in zip(lim, combo)}
        # route without the coil: only the anchor points matter for the stretch
        L = route_len(wi["raw"], q)
        if L > best: best, worst_q = L, {k: round(np.degrees(v)) for k, v in zip(lim, combo)}
    report[wi["name"]] = dict(route_rest=wi["route_mm"], route_worst=round(best, 1), worst_pose_deg=worst_q, ok=bool(best <= CABLE - 10))
for wi in wires: wi.pop("raw")

# ---------------------------------------------------------------- outputs
out = {}
for k, (mm_, link, col, lab) in meshes.items():
    mm_.export(D / f"elec_{k}.stl"); out[k] = dict(link=link, color=col, label=lab)
pm = {}
for mm_, l in plugs: pm.setdefault(l, []).append(mm_)
for l, ms in pm.items():
    trimesh.util.concatenate(ms).export(D / f"elec_plugs_{l}.stl"); out[f"plugs_{l}"] = dict(link=l, color="#f2f2ee", label=None)
json.dump(dict(parts=out, wires=wires, cable_mm=CABLE, reach=report), open(D / "electronics.json", "w"), indent=1)
for k, v in report.items():
    print(f"{k:44s} rest {v['route_rest']:6.1f} mm, worst pose {v['route_worst']:6.1f} mm, slack left {CABLE - v['route_worst']:6.1f} mm  {'OK' if v['ok'] else 'TE KORT ' + str(v['worst_pose_deg'])}")
