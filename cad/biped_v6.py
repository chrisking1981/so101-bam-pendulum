"""Ten-servo biped, version 6: the joint order of Giel Oomen's Vertex Mini with our servos.

Per leg, from the body out: hip pitch (C046 1:147, 5 V) INSIDE the box, its horn through the side wall; a yoke on that horn holds
the hip roll (12 V, body up); a cross bracket on the roll horns holds the thigh-yaw servo (C044 1:191, 5 V) lying flat under it, horn
down, sockets up (close to the hip for the cables); the thigh hangs on that horn with the knee (12 V) at its bottom; shank and foot with the ankle (12 V) as in v3.
The box (120 x 112 x 64 mm, Vertex Mini size) holds both hip-pitch servos (side wall = their front plate), the two USB boards in
front of them, splitters, Nano on the lid. The legs hang outside the side walls, so nothing hangs on a thin piece.

Standing on one leg, gravity puts about 0.09 Nm on the hip pitch (17 % of a C046 at 5 V, ~0.55 Nm) but 0.22-0.37 Nm on the thigh yaw:
below the hip pitch the yaw axis tilts with the thigh. So the stronger C044 goes to the yaw, the C046 to the hip pitch.

    uv run --no-project --python 3.12 --with build123d --with trimesh --with manifold3d --with lxml --with networkx python cad/biped_v6.py
"""
from pathlib import Path
import json
import numpy as np
import build123d as b
import trimesh

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
OUT = HERE / "biped_v6"; OUT.mkdir(exist_ok=True)

# ---------------------------------------------------------------- servo data (S frame of the official STEP)
SHAFT_X = 12.5
FRONT_HORN, BACK_HORN = 19.44, -18.04
CASE = dict(x=(-22.7, 22.7), y=(-12.4, 12.4), zf=17.2, zb=-17.7)
BACK_HOLES, FRONT_HOLES = [(-20.3, -10.25), (-20.3, 10.25)], [(-16.5, -10.25), (-16.5, 10.25)]
BACK_AT_HOLES, FRONT_AT_HOLES = -15.9, 15.9
CLR = 0.25
# ---------------------------------------------------------------- design choices
PLATE, WALL, HUB_R = 4.0, 3.0, 12.5
M3, M3_CENTER, PITCH_R = 3.4, 6.5, 7.0
M2_CLEAR, M2_HEAD, UNDER_HEAD = 2.2, 4.6, 2.5
HOLD_FROM = -6.0
W = 56.0                       # box half width (outer face of the side walls)
TXB = 60.0                     # box half depth
Z_ANKLE, L_SHANK, L_THIGH = 22.0, 60.0, 106.0
Z_KNEE = Z_ANKLE + L_SHANK     # 82
Z_HIP = Z_KNEE + L_THIGH       # 188: hip pitch and hip roll axes
YP = W - (CASE["zf"] + CLR + WALL)             # hip-pitch shaft point (the side wall is the servo's front plate)
YR = W + 27.0                  # leg axis (roll, yaw, knee, ankle) at y = +-83
YAW_BOSS = 3.0
Z_FRAME0, Z_FRAME1 = Z_HIP - 21.0, Z_HIP - 17.0    # cross bracket frame under the roll servo (as in v3)
Z_YAW = Z_FRAME0 - (-CASE["zb"] + CLR + WALL)       # thigh-yaw shaft point: case hangs under the frame, front horn DOWN, sockets up
Z_BOX0, Z_BOX1 = Z_HIP - 17.0, Z_HIP + 44.0        # box floor bottom (just under the hip-pitch holders), lid underside: 64 mm tall


class Servo:
    """A servo placed in the world: ez = world direction of S.z (front horn), ex = world direction of S.x, p = shaft point."""
    def __init__(self, name, p, ez, ex):
        self.name, self.p = name, np.array(p, float)
        self.ez, self.ex = np.array(ez, float), np.array(ex, float)
        self.ey = np.cross(self.ez, self.ex)

    def w(self, sx, sy, sz):
        return self.p + (sx - SHAFT_X) * self.ex + sy * self.ey + sz * self.ez

    def location(self):
        R = np.column_stack([self.ex, self.ey, self.ez])
        t = self.p - SHAFT_X * self.ex
        return b.Location(b.Plane(origin=tuple(t), x_dir=tuple(R[:, 0]), z_dir=tuple(R[:, 2])))


def box(x0, x1, y0, y1, z0, z1):
    return b.Pos(min(x0, x1), min(y0, y1), min(z0, z1)) * b.Box(abs(x1 - x0), abs(y1 - y0), abs(z1 - z0), align=(b.Align.MIN,) * 3)


def cyl(center, axis, r, a0, a1):
    """Cylinder of radius r along unit axis from center + a0*axis to center + a1*axis."""
    axis = np.array(axis, float); c = np.array(center, float) + a0 * axis
    return b.Solid.make_cylinder(r, a1 - a0, b.Plane(origin=tuple(c), z_dir=tuple(axis)))


def horn_plate(sv, face, outward, thick, extra):
    """Disc plate on one horn of servo sv (face = S.z of the horn face, outward = +1/-1 along ez), union with `extra` (arm),
    with the 4 x M3 horn pattern and centre hole."""
    n = sv.ez * outward
    c = sv.w(SHAFT_X, 0, face)
    disc = cyl(c, n, HUB_R, 0, thick)
    part = disc + extra
    return part


def horn_holes(sv, face, outward):
    n = sv.ez * outward; c = sv.w(SHAFT_X, 0, face)
    o = PITCH_R / np.sqrt(2)
    cut = cyl(c, n, M3_CENTER / 2, -1, 30)
    for a in (-1, 1):
        for bb in (-1, 1):
            p = sv.w(SHAFT_X + a * o, bb * o, face)
            cut += cyl(p, n, M3 / 2, -1, 30)
    return cut


def holder(sv, x_lo=HOLD_FROM):
    """SO-101-style holder around the far end of servo sv's case: back plate, front plate, end wall, two side walls,
    with 4 screw feet. Returns (solid, cut) in world coordinates."""
    xs0, xs1 = CASE["x"][0] - CLR - WALL, x_lo                     # along S.x
    ys0, ys1 = CASE["y"][0] - CLR - WALL, CASE["y"][1] + CLR + WALL
    zb_in, zf_in = CASE["zb"] - CLR, CASE["zf"] + CLR               # inner faces of the back / front plates
    loc = sv.location()
    back = loc * box(xs0, xs1, ys0, ys1, zb_in - WALL, zb_in)
    front = loc * box(xs0, xs1, ys0, ys1, zf_in, zf_in + WALL)
    end = loc * box(xs0, CASE["x"][0] - CLR, ys0, ys1, zb_in - WALL, zf_in + WALL)
    side = loc * box(xs0, xs1, ys0, CASE["y"][0] - CLR, zb_in - WALL, zf_in + WALL) + loc * box(xs0, xs1, CASE["y"][1] + CLR, ys1, zb_in - WALL, zf_in + WALL)
    solid = back + front + end + side
    cut = None
    for (hx, hy), z_case, z_in, sgn in [(h, BACK_AT_HOLES, zb_in, -1) for h in BACK_HOLES] + [(h, FRONT_AT_HOLES, zf_in, +1) for h in FRONT_HOLES]:
        # foot from the plate to the case surface at the hole
        foot = loc * b.Pos(hx, hy, min(z_case, z_in)) * b.Cylinder(2.6, abs(z_in - z_case), align=(b.Align.CENTER, b.Align.CENTER, b.Align.MIN))
        solid += foot
        outer = z_in + sgn * WALL
        cb_len = abs(outer - z_case) - UNDER_HEAD
        # hole and counterbore run on 6 mm past the plate, so anything built onto the outside of the plate (strips, walls) is
        # drilled through as well (2026-11-30: on the shank the outer strips closed the front screw holes halfway)
        EXT = 6.0
        if sgn > 0:
            h0, h1, c0, c1 = z_case - 1, outer + EXT, outer - cb_len, outer + EXT
        else:
            h0, h1, c0, c1 = outer - EXT, z_case + 1, outer - EXT, outer + cb_len
        hole = loc * b.Pos(hx, hy, h0) * b.Cylinder(M2_CLEAR / 2, h1 - h0, align=(b.Align.CENTER, b.Align.CENTER, b.Align.MIN))
        cbore = loc * b.Pos(hx, hy, c0) * b.Cylinder(M2_HEAD / 2, c1 - c0, align=(b.Align.CENTER, b.Align.CENTER, b.Align.MIN))
        cut = hole + cbore if cut is None else cut + hole + cbore
    return solid, cut



# ---------------------------------------------------------------- servo placement
servos = {}
for side, s in (("l", 1), ("r", -1)):
    servos[f"pitch_{side}"] = Servo(f"pitch_{side}", (0, s * YP, Z_HIP), ez=(0, s, 0), ex=(1, 0, 0))        # in the box, body backward, horn out
    servos[f"roll_{side}"] = Servo(f"roll_{side}", (0, s * YR, Z_HIP), ez=(1, 0, 0), ex=(0, 0, -1))        # body up, horns front/back
    servos[f"yaw_{side}"] = Servo(f"yaw_{side}", (0, s * YR, Z_YAW), ez=(0, 0, -1), ex=(0, -s, 0))         # lying flat under the frame, horn down, body outward
    servos[f"knee_{side}"] = Servo(f"knee_{side}", (0, s * YR, Z_KNEE), ez=(0, s, 0), ex=(0, 0, -1))       # body up in the thigh
    servos[f"ankle_{side}"] = Servo(f"ankle_{side}", (0, s * YR, Z_ANKLE), ez=(0, s, 0), ex=(0, 0, -1))


def clevis(sv, down_to, joiner):
    parts = None
    for face, out in ((FRONT_HORN, 1), (BACK_HORN, -1)):
        n = sv.ez * out; c = sv.w(SHAFT_X, 0, face)
        disc = cyl(c, n, HUB_R, 0, PLATE)
        lat = np.cross(n, [0, 0, 1]); lat /= np.linalg.norm(lat)
        corners = [c + lat * HUB_R, c - lat * HUB_R]
        xs = [q[0] for q in corners] + [q[0] + n[0] * PLATE for q in corners]
        ys = [q[1] for q in corners] + [q[1] + n[1] * PLATE for q in corners]
        arm = box(min(xs), max(xs), min(ys), max(ys), down_to, c[2])
        plate = disc + arm
        parts = plate if parts is None else parts + plate
    return parts + joiner


def finish(solid, cuts):
    for c in cuts:
        if c is not None:
            solid -= c
    return solid


# ---------------------------------------------------------------- electronics in the box
STANDOFF, BOARD_T = 3.0, 1.6
Z_BOARD = Z_BOX0 + WALL + STANDOFF
TORSO_TOP = Z_BOX1 + WALL
BOARD = dict(x=(TXB - WALL - 1 - 25.0, TXB - WALL - 1), L=42.0, yc=23.0)   # boards in front of the pitch servos, 42 along y, USB-C outward
BOARD_HOLES = [(dx, dy) for dx in (-8.4, 8.4) for dy in (-10.5, 10.5)]
CABLE_D = 3.5


def clip(p, n, z_len=7.0):
    p, n = np.array(p, float), np.array(n, float); t = np.array([-n[1], n[0], 0.0])
    r_in, r_out, pad = CABLE_D / 2, CABLE_D / 2 + 1.3, 1.6
    cen = p + n * (pad + r_in + 0.2)
    corners = [p - t * 4, p + t * 4, p - t * 4 + n * pad, p + t * 4 + n * pad]
    xs, ys = [q[0] for q in corners], [q[1] for q in corners]
    body = box(min(xs), max(xs), min(ys), max(ys), p[2] - z_len / 2, p[2] + z_len / 2) + cyl(cen, (0, 0, 1), r_out, -z_len / 2, z_len / 2)
    body -= cyl(cen, (0, 0, 1), r_in, -z_len, z_len)
    m0, m1 = cen + n * 0.5 - t * 1.3, cen + n * (r_out + 1) + t * 1.3
    body -= box(min(m0[0], m1[0]), max(m0[0], m1[0]), min(m0[1], m1[1]), max(m0[1], m1[1]), p[2] - z_len, p[2] + z_len)
    return body


def clip_spots(side):
    s = 1 if side == "l" else -1
    shank_in = s * (YR + BACK_HORN - PLATE)
    return {"thigh": [((0.0, s * (YR + CASE["zb"] - CLR - WALL), Z_KNEE + 30.0), (0, -s, 0))],
            "shank": [((-7.0, shank_in, 64.0), (0, -s, 0))]}


# ---------------------------------------------------------------- parts
def make_torso():
    """Box 120 x 112 x 64 mm. Each hip-pitch servo lies inside, body backward; the side wall is its front plate (with a hole for the
    horn) and an SO-101 holder grips its far end. Boards in front of the servos on standoffs (USB-C through the front corners of the
    side walls), a cable port per side wall toward the leg, lid on top."""
    sol = box(-TXB, TXB, -W, W, Z_BOX0, Z_BOX0 + WALL)
    for x0, x1 in ((-TXB, -TXB + WALL), (TXB - WALL, TXB)):
        sol += box(x0, x1, -W, W, Z_BOX0, Z_BOX1)
    for y0, y1 in ((-W, -W + WALL), (W - WALL, W)):
        sol += box(-TXB, TXB, y0, y1, Z_BOX0, Z_BOX1)
    cuts = []
    for side, s in (("l", 1), ("r", -1)):
        sv = servos[f"pitch_{side}"]
        sol -= sv.location() * box(CASE["x"][0] - CLR, CASE["x"][1] + CLR, CASE["y"][0] - CLR, CASE["y"][1] + CLR, CASE["zb"] - CLR, CASE["zf"] + CLR)
        h, c = holder(sv); sol += h; cuts.append(c)
        # the side wall around the case front: four M2 feet on the front screw holes come with the holder; open the horn
        cuts.append(cyl(sv.w(SHAFT_X, 0, 0), (0, s, 0), HUB_R + 1.5, 10, 40))
        for xs in (-1, 1):                                                   # chamfer the bottom outer corners (thigh at hip pitch +-60)
            cuts.append(b.Pos(xs * (TXB - 11), s * (W - 1), Z_BOX0 - 1) * b.Rot(s * 45, 0, 0) * b.Box(24, 20, 20))
        cuts.append(box(-25, -14, s * (W - WALL - 1), s * (W + 1), Z_HIP + 17, Z_HIP + 28) if s > 0 else
                    box(-25, -14, -W - 1, -W + WALL + 1, Z_HIP + 17, Z_HIP + 28))                    # cable port toward the leg, just behind/above the pitch axis
        yc = s * BOARD["yc"]; xc = (BOARD["x"][0] + BOARD["x"][1]) / 2
        cuts.append(box(xc - 6, xc + 6, s * (W - WALL - 1), s * (W + 1), Z_BOARD - 1, Z_BOARD + 6) if s > 0 else
                    box(xc - 6, xc + 6, -W - 1, -W + WALL + 1, Z_BOARD - 1, Z_BOARD + 6))          # USB-C at the outer end of the board
        for dx, dy in BOARD_HOLES:
            sol += cyl((xc + dx, yc + dy, Z_BOX0 + WALL), (0, 0, 1), 2.5, 0, STANDOFF)
            cuts.append(cyl((xc + dx, yc + dy, Z_BOX0), (0, 0, 1), 0.9, 0, WALL + STANDOFF + 1))
    return finish(sol, cuts)


def make_lid():
    sol = box(-TXB, TXB, -W, W, Z_BOX1, TORSO_TOP); cuts = []
    for yy in (-7.62, 7.62):
        for k in range(15):
            xx = -43.16 / 2 + 3.81 + 2.54 * k
            cuts.append(box(xx - 0.8, xx + 0.8, yy - 0.8, yy + 0.8, Z_BOX1 - 1, TORSO_TOP + 1))
    return finish(sol, cuts)


def make_yoke(side):
    """On the hip-pitch front horn (outside the side wall): a horn disc in the wall hole, a vertical plate up past the roll servo's
    holder, and that holder (roll servo body up, horns front and back). Turns with the hip pitch."""
    s = 1 if side == "l" else -1
    pitch, roll = servos[f"pitch_{side}"], servos[f"roll_{side}"]
    face = s * (YP + FRONT_HORN)                                    # pitch horn face (y)
    disc = cyl((0, face, Z_HIP), (0, s, 0), HUB_R, 0, (W + PLATE) * s - face if s > 0 else -((W + PLATE) * s - face))
    y0, y1 = sorted((s * (W + 0.5), s * (W + PLATE)))
    h, hc = holder(roll)
    z_top = Z_HIP + (SHAFT_X - CASE["x"][0]) + CLR + WALL
    plate = box(-HUB_R, HUB_R, y0, y1, Z_HIP - HUB_R, z_top)
    yi = s * (YR + CASE["y"][0] - CLR - WALL) if s > 0 else s * (YR - CASE["y"][1] - CLR - WALL)
    b0, b1 = sorted((s * (W + 0.5), yi))
    bridge = box(-HUB_R, HUB_R, b0, b1, Z_HIP + 18.5, z_top)        # plate -> inner side of the roll holder
    return finish(disc + plate + bridge + h, [hc, horn_holes(pitch, FRONT_HORN, 1)])


def make_hipr(side):
    """Cross bracket: clevis on both roll horns down to a frame; under the frame the holder of the thigh-yaw servo (lying flat, body
    outward, horn down). Opening in the frame for the yaw servo's plugs (they point up)."""
    s = 1 if side == "l" else -1
    roll, yaw = servos[f"roll_{side}"], servos[f"yaw_{side}"]
    y_far = YR + (SHAFT_X - CASE["x"][0]) + CLR + WALL
    frame = box(BACK_HORN - PLATE, FRONT_HORN + PLATE, *sorted((s * (YR - HUB_R), s * y_far)), Z_FRAME0, Z_FRAME1)
    h, hc = holder(yaw)
    body = clevis(roll, Z_FRAME0, frame) + h
    c0, c1 = yaw.w(-4.6, -9.8, -16.0), yaw.w(1.6, 9.8, -16.0)
    plugs = box(min(c0[0], c1[0]), max(c0[0], c1[0]), min(c0[1], c1[1]), max(c0[1], c1[1]), Z_FRAME0 - 6, Z_FRAME1 + 1)
    return finish(body, [hc, plugs, horn_holes(roll, FRONT_HORN, 1), horn_holes(roll, BACK_HORN, -1),
                         yaw.location() * box(CASE["x"][0] - CLR, CASE["x"][1] + CLR, CASE["y"][0] - CLR, CASE["y"][1] + CLR, CASE["zb"] - CLR, CASE["zf"] + CLR)])


def make_thigh(side):
    """Hangs on the thigh-yaw front horn (pointing down): a horn disc that turns clear of the yaw holder, a plate, and the knee holder
    (knee servo far end up) below it."""
    s = 1 if side == "l" else -1
    yaw, knee = servos[f"yaw_{side}"], servos[f"knee_{side}"]
    hk, ck = holder(knee)
    face = Z_YAW - FRONT_HORN                                                 # yaw front horn face (down)
    z_hold = Z_YAW - (CASE["zf"] + CLR + WALL)                                # underside of the yaw holder's lower plate
    z_k_top = Z_KNEE + (SHAFT_X - CASE["x"][0]) + CLR + WALL                  # top of the knee holder
    xw = CASE["y"][1] + CLR + WALL; kw = -(CASE["zb"] - CLR - WALL)
    disc = cyl((0, s * YR, face), (0, 0, -1), HUB_R, 0, face - (z_hold - 1.0))
    plate = box(-xw, xw, s * YR - kw, s * YR + kw, z_k_top - WALL, z_hold - 1.0)
    body = finish(hk + disc + plate, [ck, horn_holes(yaw, FRONT_HORN, 1),
                                       knee.location() * box(CASE["x"][0] - CLR, CASE["x"][1] + CLR, CASE["y"][0] - CLR, CASE["y"][1] + CLR, CASE["zb"] - CLR, CASE["zf"] + CLR)])
    for p, n in clip_spots(side)["thigh"]:
        body += clip(p, n)
    return body


def make_shank(side):
    knee, ankle = servos[f"knee_{side}"], servos[f"ankle_{side}"]
    h, hc = holder(ankle)
    z_top_ankle = Z_ANKLE + (SHAFT_X - CASE["x"][0]) + CLR + WALL
    s = 1 if side == "l" else -1
    yo = [s * YR + s * FRONT_HORN, s * YR + s * (FRONT_HORN + PLATE)]
    yi = [s * YR + s * BACK_HORN, s * YR + s * (BACK_HORN - PLATE)]
    body = clevis(knee, Z_ANKLE + 18.5, h)
    for ys, face in ((yo, CASE["zf"] + CLR), (yi, CASE["zb"] - CLR)):
        yy = ys + [s * YR + s * face]
        body += box(-HUB_R, HUB_R, min(yy), max(yy), Z_ANKLE + 18.5, z_top_ankle)
    body = finish(body, [hc, horn_holes(knee, FRONT_HORN, 1), horn_holes(knee, BACK_HORN, -1),
                         ankle.location() * box(CASE["x"][0] - CLR, HOLD_FROM + 2, CASE["y"][0] - CLR, CASE["y"][1] + CLR, CASE["zb"] - CLR, CASE["zf"] + CLR)])
    for p, n in clip_spots(side)["shank"]:
        body += clip(p, n)
    return body


def make_foot(side):
    ankle = servos[f"ankle_{side}"]
    s = 1 if side == "l" else -1
    sole = box(-52, 68, s * YR - 26, s * YR + 26, 0, 4)
    foot = clevis(ankle, 2, sole)
    return finish(foot, [horn_holes(ankle, FRONT_HORN, 1), horn_holes(ankle, BACK_HORN, -1)])


parts = {"torso": make_torso(), "lid": make_lid()}
for side in "lr":
    parts[f"yoke_{side}"] = make_yoke(side); parts[f"hipr_{side}"] = make_hipr(side); parts[f"thigh_{side}"] = make_thigh(side)
    parts[f"shank_{side}"] = make_shank(side); parts[f"foot_{side}"] = make_foot(side)
for k, v in parts.items():
    print(f"{k:8s} solids {len(v.solids())}  valid {v.is_valid}  volume {v.volume:7.0f} mm3  bbox {np.round([v.bounding_box().size.X, v.bounding_box().size.Y, v.bounding_box().size.Z], 1)}")

step = b.import_step(str(HERE / "vendor" / "STS3215_03a.step"))
horn_cut = b.Pos(SHAFT_X, 0, 16.2) * b.Cylinder(10.5, 5, align=(b.Align.CENTER, b.Align.CENTER, b.Align.MIN))
step_case = step - horn_cut
placed = {k: sv.location() * step_case for k, sv in servos.items()}
report = {}
for pk, part in parts.items():
    for sk, sv in placed.items():
        inter = part & sv
        v = sum(x.volume for x in inter.solids()) if inter else 0.0
        if v > 0.05:
            report[f"{pk} x {sk}"] = round(v, 2)
print("overlaps > 0.05 mm3:", report if report else "none")

# joint sweeps: hip pitch -60/0/60 x roll -15 (inward) / 0 / 30 (outward) x yaw -45/0/45, leg against the torso and against the yoke
LINK = {"yoke": ["yoke", "roll"], "hipr": ["hipr", "yaw"], "thigh": ["thigh", "knee"], "shank": ["shank", "ankle"], "foot": ["foot"]}
sweep = {}
for side in "lr":
    s_ = 1 if side == "l" else -1
    def grp(names): 
        g = None
        for n in names:
            x = parts[f"{n}_{side}"] if f"{n}_{side}" in parts else placed[f"{n}_{side}"]
            g = x if g is None else g + x
        return g
    yoke, hipr, lower = grp(LINK["yoke"]), grp(LINK["hipr"]), grp(LINK["thigh"]) + grp(LINK["shank"]) + grp(LINK["foot"])
    for pd in (-60, 0, 60):
        for rd in (-15 * s_, 0, 30 * s_):
            for yd in (-45, 0, 45):
                Rp = b.Pos(0, 0, Z_HIP) * b.Rot(0, pd, 0) * b.Pos(0, 0, -Z_HIP)
                Rr = b.Pos(0, s_ * YR, Z_HIP) * b.Rot(rd, 0, 0) * b.Pos(0, -s_ * YR, -Z_HIP)
                Ry = b.Pos(0, s_ * YR, 0) * b.Rot(0, 0, yd) * b.Pos(0, -s_ * YR, 0)
                below = Rp * Rr * (hipr + Ry * lower)
                for nm, other in (("torso", parts["torso"]), ("yoke", Rp * yoke)):
                    if nm == "yoke" and yd == 0 and rd == 0: continue
                    inter = other & below
                    v = sum(x.volume for x in inter.solids()) if inter else 0.0
                    if v > 0.5: sweep[f"{side} pitch {pd} roll {rd} yaw {yd} vs {nm}"] = round(v, 1)
                if rd == 0 and yd == 0:
                    inter = parts["torso"] & (Rp * yoke)
                    v = sum(x.volume for x in inter.solids()) if inter else 0.0
                    if v > 0.5: sweep[f"{side} pitch {pd}: yoke vs torso"] = round(v, 1)
print("sweep collisions:", sweep if sweep else "none")
json.dump(dict(overlaps=report, sweep=sweep), open(OUT / "fit_report.json", "w"), indent=1)


def mesh_of(shape, tol=0.05):
    vs, fs = shape.tessellate(tol)
    m = trimesh.Trimesh(np.array([[v.X, v.Y, v.Z] for v in vs]), np.array(fs))
    m.merge_vertices(digits_vertex=4)
    if not m.is_watertight:
        trimesh.repair.fill_holes(m); trimesh.repair.fix_normals(m)
    if not m.is_watertight:
        import tempfile; f = tempfile.mktemp(suffix=".stl"); b.export_stl(shape, f, tolerance=tol); m = trimesh.load(f); m.merge_vertices(digits_vertex=4)
    return m


meshes = {k: mesh_of(v) for k, v in parts.items()}
for k, m in meshes.items():
    m.export(OUT / f"{k}.stl")
servo_meshes = {k: mesh_of(v, 0.15) for k, v in placed.items()}
for k, m in servo_meshes.items():
    m.export(OUT / f"servo_{k}.stl")
print("meshes not watertight:", [k for k, m in list(meshes.items()) + list(servo_meshes.items()) if not m.is_watertight] or "none")


def tbox(x0, x1, y0, y1, z0, z1):
    m = trimesh.creation.box(extents=[x1 - x0, y1 - y0, z1 - z0]); m.apply_translation([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2]); return m


xc = (BOARD["x"][0] + BOARD["x"][1]) / 2
for side, s_ in (("l", 1), ("r", -1)):
    yc = s_ * BOARD["yc"]; zb, zt = Z_BOARD, Z_BOARD + BOARD_T
    tbox(BOARD["x"][0], BOARD["x"][1], yc - 21, yc + 21, zb, zt).export(OUT / f"elec_board_{side}.stl")
    trimesh.util.concatenate([
        tbox(xc - 5, xc + 5, yc - s_ * 21, yc - s_ * 13, zt, zt + 10.5),                 # screw terminal (inner end)
        trimesh.creation.cylinder(4.0, 10.0, transform=trimesh.transformations.translation_matrix([xc + 7, yc - s_ * 7, zt + 5])),
        tbox(xc - 4.5, xc + 4.5, yc + s_ * 14.5, yc + s_ * 22, zt, zt + 3.3),             # USB-C (outer end)
        tbox(xc - 9, xc - 3, yc - 4, yc + 4, zt, zt + 6)]).export(OUT / f"elec_parts_{side}.stl")   # servo socket
tbox(-21.6, 21.6, -9, 9, TORSO_TOP + 2.5, TORSO_TOP + 4.1).export(OUT / "elec_nano.stl")
json.dump(dict(W=W, TXB=TXB, YP=YP, YR=YR, HY=YR, Z_HIP=Z_HIP, Z_YAW=Z_YAW, Z_KNEE=Z_KNEE, Z_ANKLE=Z_ANKLE, Z_BOX0=Z_BOX0, Z_BOX1=Z_BOX1,
               Z_FLOOR=Z_BOX0, Z_BOARD=Z_BOARD, TORSO_TOP=TORSO_TOP, BOARD=BOARD, CABLE_D=CABLE_D,
               clips={f"{k}_{sd}": [[list(p), list(n)] for p, n in v] for sd in "lr" for k, v in clip_spots(sd).items()},
               volumes_mm3={k: float(m.volume) for k, m in meshes.items()},
               servos={k: dict(p=sv.p.tolist(), ez=sv.ez.tolist(), ex=sv.ex.tolist()) for k, sv in servos.items()}),
          open(OUT / "biped_v6_params.json", "w"), indent=1)
print("wrote", OUT, "Z_HIP", Z_HIP, "Z_YAW", round(Z_YAW, 2), "YP", YP)
