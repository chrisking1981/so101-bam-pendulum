"""Cables of biped v6 (Vertex Mini joint order): 20 cm servo cables with a plug on each end, two separate daisy chains.

  12 V board (left, front of the box) -> 1->2 splitter:  A -> hip roll L -> knee L -> ankle L    B -> hip roll R -> knee R -> ankle R
  5 V board (right, front of the box) -> 1->2 splitter:  A -> hip pitch L (C046) -> thigh yaw L (C044, sockets on top)
                                                          B -> hip pitch R (C046) -> thigh yaw R (C044)
The 12 V and 5 V servos never share a cable, splitter or board. Inside the box the cables run over the hip-pitch servos to a port in
each side wall just behind and above the hip-pitch axis (short way across the joint); outside they run along the back of
the yoke to the roll servo and down the leg.
Each cable must reach with the joints at their limits (hip pitch +-60, roll 15 in / 30 out, yaw +-45, knee 0..90, ankle +-45).

    uv run --project ~/projects/bam --with trimesh --with manifold3d --with scipy --with networkx python cad/biped_v6_electronics.py
"""
import json, itertools, sys
from pathlib import Path
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent; D = HERE / "biped_v6"
P = json.load(open(D / "biped_v6_params.json"))
SHAFT_X, CABLE = 12.5, 200.0
W, YR, ZH, ZB0 = P["W"], P["YR"], P["Z_HIP"], P["Z_BOX0"]
FLOOR = ZB0 + 3.0; TOP_IN = P["Z_BOX1"] - 4.0


def w(key, sx, sy, sz):
    sv = P["servos"][key]; ex, ez = np.array(sv["ex"]), np.array(sv["ez"]); ey = np.cross(ez, ex)
    return np.array(sv["p"]) + (sx - SHAFT_X) * ex + sy * ey + sz * ez


def plug(key, port):
    sy = 5.2 if port == "in" else -5.2
    return w(key, -1.6, sy, -17.7), w(key, -1.6, sy, -23.0), w(key, -1.6, sy, -28.0)


def link_of(key):
    s = key[-1]
    return {"pitch": "torso", "roll": f"yoke_{s}", "yaw": f"hipr_{s}", "knee": f"thigh_{s}", "ankle": f"shank_{s}"}[key.split("_")[0]]


ring = lambda p, n: np.array(p) + np.array(n) * (1.6 + P["CABLE_D"] / 2 + 0.2)
CL = P["clips"]; meshes = {}
B = P["BOARD"]; xc = (B["x"][0] + B["x"][1]) / 2
boards = {"12v": np.array([xc - 6, B["yc"], P["Z_BOARD"] + 1.6 + 6]), "5v": np.array([xc - 6, -B["yc"], P["Z_BOARD"] + 1.6 + 6])}
split = {}
for volt, sy in (("12v", 6.0), ("5v", -6.0)):
    c = np.array([0.0, sy, FLOOR + 3.5]); spl = trimesh.creation.box([14.0, 9.0, 7.0]); spl.apply_translation(c)
    meshes[f"split_{volt}"] = (spl, "torso", "#f2f2ee", f"Verdeelstukje 1 -> 2 ({volt.upper()})")
    top = c[2] + 3.5
    split[volt] = dict(sin=np.array([5.0, sy, top]), A=np.array([0.0, sy, top]), B=np.array([-5.0, sy, top]))
wires = []


def wire(name, volt, pts, slack_at=None, coil=None):
    pts = [(np.array(p, float), l) for p, l in pts]
    L = sum(np.linalg.norm(a[0] - b[0]) for a, b in zip(pts, pts[1:])); anchors = [(p.tolist(), l) for p, l in pts]
    extra = CABLE - L
    if extra > 6 and slack_at is not None:
        c, link, ax = coil; c = np.array(c, float)
        u, v, nrm = {"z": ([1, 0, 0], [0, 1, 0], [0, 0, 1]), "y": ([1, 0, 0], [0, 0, 1], [0, 1, 0]), "x": ([0, 1, 0], [0, 0, 1], [1, 0, 0])}[ax]
        u, v, nrm = map(np.array, (u, v, nrm))
        turns = max(1, int(np.ceil(extra / (2 * np.pi * 6.0) - 0.15))); r = extra / (2 * np.pi * turns)
        co = [(c + r * np.cos(2 * np.pi * k / 14) * u + r * np.sin(2 * np.pi * k / 14) * v + nrm * 1.8 * k / 14, link) for k in range(14 * turns + 1)]
        pts = pts[:slack_at + 1] + co + pts[slack_at + 1:]
    wires.append(dict(name=name, volt=volt, route_mm=round(L, 1), pts=[dict(p=[round(float(x), 2) for x in p], link=l) for p, l in pts], raw=anchors))


PORT = lambda s: np.array([-19.5, s * (W - 1.5), ZH + 22.5])          # side-wall port just behind/above the hip-pitch axis
OUT = lambda s: np.array([-20.0, s * (W + 6.0), ZH + 21.0])
OVER = lambda s, x: np.array([x, s * 36.0, ZH + 21.0])                 # over the hip-pitch servo, inside the box
for volt in ("12v", "5v"):
    s = 1 if volt == "12v" else -1; sp = split[volt]
    wire(f"{volt.upper()}: bordje -> verdeelstukje", volt,
         [(boards[volt], "torso"), (boards[volt] + [0, 0, 3], "torso"), ([22, s * 10, FLOOR + 14], "torso"), (sp["sin"] + [0, 0, 5], "torso"), (sp["sin"], "torso")],
         slack_at=2, coil=([22, s * 8, FLOOR + 16], "torso", "z"))
for side, s in (("l", 1), ("r", -1)):
    nm = "L" if side == "l" else "R"
    # 12 V: splitter -> hip roll (on the yoke, sockets at its back)
    port = split["12v"]["A" if side == "l" else "B"]
    _, r_pe, r_pc = plug(f"roll_{side}", "in")
    wire(f"12V: verdeelstukje -> heup-rol {nm}", "12v",
         [(port, "torso"), (port + [0, 0, 5], "torso"), ([port[0] + 2, s * 8, ZH + 19], "torso"), (OVER(s, -12), "torso"), (PORT(s) + [0, -s * 4, 0], "torso"),
          (PORT(s), "torso"), (OUT(s), "torso"), ([r_pc[0] - 4, s * (YR - 6), ZH + 10], f"yoke_{side}"), (r_pc, f"yoke_{side}"), (r_pe, f"yoke_{side}")],
         slack_at=1, coil=([10, s * 14, TOP_IN - 6], "torso", "z"))
    # 12 V: hip roll -> knee: down the inner side of the leg, through the thigh clip
    _, ro_pe, ro_pc = plug(f"roll_{side}", "out"); _, k_pe, k_pc = plug(f"knee_{side}", "in")
    tclip = ring(*CL[f"thigh_{side}"][0])
    wire(f"12V: heup-rol -> knie {nm}", "12v",
         [(ro_pe, f"yoke_{side}"), (ro_pc, f"yoke_{side}"), ([-28, s * (YR - 9), ZH - 6], f"yoke_{side}"),
          ([-24, s * (YR - 16), ZH - 22], f"hipr_{side}"), ([-17, s * (YR - 24), P["Z_YAW"] - 4], f"thigh_{side}"),
          (tclip + [0, 0, 8], f"thigh_{side}"), (tclip, f"thigh_{side}"), ([k_pc[0], s * (YR - 28), 104], f"thigh_{side}"), (k_pc, f"thigh_{side}"), (k_pe, f"thigh_{side}")],
         slack_at=6, coil=(tclip + [-9, 0, -6], f"thigh_{side}", "y"))
    # 12 V: knee -> ankle
    _, ko_pe, ko_pc = plug(f"knee_{side}", "out"); _, a_pe, a_pc = plug(f"ankle_{side}", "in")
    sclip = ring(*CL[f"shank_{side}"][0])
    wire(f"12V: knie -> enkel {nm}", "12v",
         [(ko_pe, f"thigh_{side}"), (ko_pc, f"thigh_{side}"), ([ko_pc[0], s * (YR - 25.5), 86], f"thigh_{side}"),
          ([ko_pc[0] * 0.5, s * (YR - 25.5), 76], f"shank_{side}"), (sclip, f"shank_{side}"),
          ([a_pc[0], s * (YR - 25.5), 46], f"shank_{side}"), (a_pc, f"shank_{side}"), (a_pe, f"shank_{side}")],
         slack_at=4, coil=(sclip + [-9, 0, -4], f"shank_{side}", "y"))
    # 5 V: splitter -> hip pitch (C046, in the box; sockets on its inner face)
    port5 = split["5v"]["A" if side == "l" else "B"]
    io = ("in", "out") if side == "l" else ("out", "in")        # mirror the two sockets on the right, so both sides route the same
    _, p_pe, p_pc = plug(f"pitch_{side}", io[0])
    wire(f"5V: verdeelstukje -> heup-pitch {nm} (C046)", "5v",
         [(port5, "torso"), (port5 + [0, 0, 5], "torso"), ([p_pc[0] + 6, s * 2, p_pc[2]], "torso"), (p_pc, "torso"), (p_pe, "torso")],
         slack_at=1, coil=([-24, -s * 4 + (0 if side == "l" else 0), TOP_IN - (4 if side == "l" else 9)], "torso", "z"))
    # 5 V: hip pitch -> thigh yaw (C044, sockets under the thigh shelf, outboard)
    _, po_pe, po_pc = plug(f"pitch_{side}", io[1]); _, y_pe, y_pc = plug(f"yaw_{side}", io[0])
    wire(f"5V: heup-pitch -> dij-yaw {nm} (C044)", "5v",
         [(po_pe, "torso"), (po_pc, "torso"), ([po_pc[0], s * 6, ZH + 17], "torso"), (OVER(s, -18) + [0, 0, -2], "torso"), (PORT(s) + [0, -s * 4, -2], "torso"),
          (PORT(s) + [0, 0, -3], "torso"), (OUT(s) + [0, 0, -4], "torso"), ([-27, s * (YR - 4), ZH - 2], f"yoke_{side}"), ([-26, s * (YR + 16), ZH - 14], f"hipr_{side}"),
          (y_pc + [-6, 0, 2], f"hipr_{side}"), (y_pc, f"hipr_{side}"), (y_pe, f"hipr_{side}")],
         slack_at=2, coil=([-30, s * 26, TOP_IN - 3], "torso", "z"))

plugs = []
for key in P["servos"]:
    for port in ("in", "out"):
        if key.startswith("ankle") and port == "out": continue
        if key.startswith("yaw") and port != ("in" if key.endswith("l") else "out"): continue
        sock, pe, _ = plug(key, port); c = (sock + pe) / 2
        sv = P["servos"][key]; ez = np.array(sv["ez"]); ex = np.array(sv["ex"]); ey = np.cross(ez, ex)
        bx = trimesh.creation.box([3.5, 7.5, np.linalg.norm(pe - sock)])
        R = np.eye(4); R[:3, :3] = np.column_stack([ex, ey, ez]); R[:3, 3] = c; bx.apply_transform(R); plugs.append((bx, link_of(key)))
for volt in ("12v", "5v"):
    for k in ("sin", "A", "B"):
        bx = trimesh.creation.box([3.5, 7.5, 5.0]); bx.apply_translation(split[volt][k] + [0, 0, 1.0]); plugs.append((bx, "torso"))
    bx = trimesh.creation.box([3.5, 7.5, 5.0]); bx.apply_translation(boards[volt] - [0, 0, 2.5]); plugs.append((bx, "torso"))

# reach check at the joint limits (MuJoCo forward kinematics of sim/biped6/model_v6.py)
import mujoco
sys.path.insert(0, str(HERE.parent / "sim" / "biped6")); import model_v6
m, J = model_v6.build(); d = mujoco.MjData(m); O = model_v6.origins()


def route_len(raw, q):
    d.qpos[:] = 0; d.qpos[2] = ZH / 1000; d.qpos[3] = 1
    for j, v in q.items(): d.qpos[m.joint(j).qposadr[0]] = v
    mujoco.mj_kinematics(m, d); pts = []
    for p, l in raw:
        bi = m.body(l).id; pts.append(d.xmat[bi].reshape(3, 3) @ ((np.array(p) - O[l]) / 1000) + d.xpos[bi])
    return 1000 * sum(np.linalg.norm(a - b) for a, b in zip(pts, pts[1:]))


report = {}
for wi in wires:
    best = 0.0
    for combo in itertools.product((-1.05, 1.05), ("in", "out"), (-0.79, 0.79), (0.0, 1.57), (-0.79, 0.79)):
        q = {}
        for sd, sg in (("l", 1), ("r", -1)):
            rl = {"in": -0.26, "out": 0.52}[combo[1]] * sg
            q.update({f"hip_pitch_{sd}": combo[0], f"hip_roll_{sd}": rl, f"thigh_yaw_{sd}": combo[2], f"knee_{sd}": combo[3], f"ankle_{sd}": combo[4]})
        best = max(best, route_len(wi["raw"], q))
    report[wi["name"]] = dict(route_rest=wi["route_mm"], route_worst=round(best, 1), ok=bool(best <= CABLE - 10))
for wi in wires: wi.pop("raw")
out = {}
for k, (mm_, link, col, lab) in meshes.items():
    mm_.export(D / f"elec_{k}.stl"); out[k] = dict(link=link, color=col, label=lab)
pm = {}
for mm_, l in plugs: pm.setdefault(l, []).append(mm_)
for l, ms in pm.items():
    trimesh.util.concatenate(ms).export(D / f"elec_plugs_{l}.stl"); out[f"plugs_{l}"] = dict(link=l, color="#f2f2ee", label=None)
json.dump(dict(parts=out, wires=wires, cable_mm=CABLE, reach=report), open(D / "electronics.json", "w"), indent=1)
for k, v in report.items():
    print(f"{k:44s} rest {v['route_rest']:6.1f} mm, worst pose {v['route_worst']:6.1f} mm, slack left {CABLE - v['route_worst']:6.1f} mm  {'OK' if v['ok'] else 'TE KORT'}")
