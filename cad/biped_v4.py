"""Ten-servo biped, version 4: v3 legs plus a hip yaw per leg, wider hips, the USB boards inside a closed torso box.

Per leg, top to bottom: hip yaw (C046 1:147, 5 V), hip roll (12 V), hip pitch (C044 1:191, 5 V), knee (12 V), ankle pitch (12 V).
This is the order of most small bipeds (Open Duck Mini, Disney BDX, Giel Oomen's Vertex Mini). The yaw joint has a vertical axis, so
gravity puts almost no torque on it: the place for the weakest servo, the spare C046s of the SO-101 leader arm.

What changed from v3:
- Hip yaw: the yaw servo lies flat in the torso, body pointing inward, front horn down through the torso floor. A yaw bracket on
  that horn holds the hip-roll servo (as the v3 torso did). Everything below the hip roll is the v3 leg.
- Hips 45 mm from the middle instead of 35 (feet 90 mm apart instead of 70).
- Torso: a closed box (117 x 54 x 63 mm, about a Mac mini) around both yaw servos, with the two USB servo boards on a deck inside
  and a lid with the Nano on top. No board rack: the boards are screwed straight onto standoffs (their own 21 x 16.8 mm holes).

Sources and servo data as in biped_v3.py (official STS3215 STEP; SO-101 horn faces). World frame: x forward, y left, z up, ground
z = 0, all joints at zero, mm.

    uv run --no-project --python 3.12 --with build123d --with trimesh --with manifold3d --with lxml --with networkx python cad/biped_v4.py
"""
from pathlib import Path
import json
import numpy as np
import build123d as b
import trimesh

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
OUT = HERE / "biped_v4"; OUT.mkdir(exist_ok=True)

# ---------------------------------------------------------------- servo data (S frame of the official STEP)
SHAFT_X = 12.5
FRONT_HORN, BACK_HORN = 19.44, -18.04
CASE = dict(x=(-22.7, 22.7), y=(-12.4, 12.4), zf=17.2, zb=-17.7)
BACK_HOLES, FRONT_HOLES = [(-20.3, -10.25), (-20.3, 10.25)], [(-16.5, -10.25), (-16.5, 10.25)]
BACK_AT_HOLES, FRONT_AT_HOLES = -15.9, 15.9
CLR = 0.25
# ---------------------------------------------------------------- design choices
HY = 45.0                     # half hip width (leg axes at y = +-45)
Z_ANKLE, L_SHANK, L_THIGH, H_HIP = 22.0, 60.0, 80.0, 39.0
Z_KNEE = Z_ANKLE + L_SHANK    # 82
Z_PITCH = Z_KNEE + L_THIGH    # 162
Z_ROLL = Z_PITCH + H_HIP      # 201
PLATE, WALL, HUB_R = 4.0, 3.0, 12.5
M3, M3_CENTER, PITCH_R = 3.4, 6.5, 7.0
HORN_HEAD = 6.4               # counterbore for the horn screw heads (M3 head 5.5-6 mm)
M2_CLEAR, M2_HEAD, UNDER_HEAD = 2.2, 4.6, 2.5
HOLD_FROM = -6.0              # holders grip the case from its far end (S.x -22.7) to S.x = -6 (connectors start at -2.6)
YB_TOP = Z_ROLL + (SHAFT_X - CASE["x"][0]) + CLR + WALL   # top of the hip-roll holder (239.45)
YAW_BOSS = 3.0                # horn boss on the yaw bracket, it turns inside a hole in the torso floor
Z_YAW_HORN = YB_TOP + PLATE + YAW_BOSS                     # face of the yaw servo's front horn (pointing down)
Z_YAW = Z_YAW_HORN + FRONT_HORN                            # yaw servo shaft point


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
# 2026-12-01: Chris built the legs mirrored (each leg's own parts swapped left/right) so the cable clips sit on the outside and the
# hip-pitch cable reaches the yaw servo through the side opening. So in every leg the pitch, knee and ankle servos have their front
# (driven) horn facing INWARD. LEG_DIR = +1 is the original layout (front horns outward). Joint axes are the same; only the servo's
# direction of rotation relative to the joint flips (handle in the hardware config).
LEG_DIR = -1
servos = {}
for side, s in (("l", 1), ("r", -1)):
    servos[f"yaw_{side}"] = Servo(f"yaw_{side}", (0, s * HY, Z_YAW), ez=(0, 0, -1), ex=(0, s, 0))          # lying flat, body inward, front horn down
    servos[f"roll_{side}"] = Servo(f"roll_{side}", (0, s * HY, Z_ROLL), ez=(1, 0, 0), ex=(0, 0, -1))      # body up, horns front/back
    servos[f"pitch_{side}"] = Servo(f"pitch_{side}", (0, s * HY, Z_PITCH), ez=(0, s * LEG_DIR, 0), ex=(0, 0, 1))   # body DOWN in the thigh, front horn outward
    servos[f"knee_{side}"] = Servo(f"knee_{side}", (0, s * HY, Z_KNEE), ez=(0, s * LEG_DIR, 0), ex=(0, 0, -1))      # body UP in the thigh
    servos[f"ankle_{side}"] = Servo(f"ankle_{side}", (0, s * HY, Z_ANKLE), ez=(0, s * LEG_DIR, 0), ex=(0, 0, -1))


def clevis(sv, down_to, joiner):
    """Two horn plates on servo sv (front and back horn), each extended down (along world -z) to z = down_to, joined by `joiner`."""
    parts = None
    for face, out in ((FRONT_HORN, 1), (BACK_HORN, -1)):
        n = sv.ez * out; c = sv.w(SHAFT_X, 0, face)
        disc = cyl(c, n, HUB_R, 0, PLATE)
        # arm from the hub down to down_to, width 2*HUB_R across
        p0 = c + n * 0; lat = np.cross(n, [0, 0, 1]); lat /= np.linalg.norm(lat)
        corners = [p0 + lat * HUB_R, p0 - lat * HUB_R]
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


# ---------------------------------------------------------------- torso box with the boards inside, cable clips
CABLE_D = 3.5                       # bore of the cable clips (servo cable about 3 mm)
TX = 27.0                                                        # torso half depth (x)
TY = HY + (CASE["x"][1] - SHAFT_X) + CLR + WALL                  # torso half width: just past the yaw servo's front end (58.45)
Z_FLOOR = Z_YAW - (CASE["zf"] + CLR) - WALL                      # bottom of the torso floor
Z_DECK = Z_YAW - CASE["zb"] + CLR                                # underside of the board deck (= the yaw holders' top plates)
STANDOFF, BOARD_T = 3.0, 1.6
Z_BOARD = Z_DECK + WALL + STANDOFF                               # underside of the boards
Z_LID = Z_BOARD + BOARD_T + 13.0                                 # underside of the lid (the screw terminal is about 11 mm tall)
TORSO_TOP = Z_LID + WALL
BOARD = dict(x=(-21.0, 21.0), w=25.0, yc=14.5)                   # Seeed bus servo board 42 x 25, USB-C at the back (-x)
BOARD_HOLES = [(xx, dy) for xx in (-1.0, 20.0 - 2.0) for dy in (-8.4, 8.4)]   # 21 x 16.8 mm, near the terminal end (+x)
LID_M3 = [(xx, yy) for xx in (-TX + 5.5, TX - 5.5) for yy in (-TY + 5.5, TY - 5.5)]


def clip(p, n, z_len=7.0):
    """Cable clip on a flat face: p = point on the face, n = outward normal (+-x or +-y). A ring around a vertical cable with a 2.6 mm
    mouth so the cable clicks in, on a 1.6 mm pad, like the cable clips moulded on the SO-101 arm parts."""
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
    S = 1 if side == "l" else -1; s = S * LEG_DIR   # S: which side; s: which way the leg servos face
    thigh_in = S * HY + s * (CASE["zb"] - CLR - WALL)
    shank_in = S * HY + s * (BACK_HORN - PLATE)
    return {"thigh": [((-7.0, thigh_in, 122.0), (0, -s, 0))],
            "shank": [((-7.0, shank_in, 64.0), (0, -s, 0))]}


def make_torso():
    """Closed box around both yaw servos: floor with a hole for each yaw horn (the bracket's horn boss turns in it) and a cable hole
    a slot in the back wall for the leg cables (outside the yaw bracket's sweep), a deck on top of the servos (the yaw holders' top plates, widened) with the two boards on standoffs, walls up to the
    lid, USB-C holes in the back wall, four M3 bosses for the lid."""
    sol, cuts = None, []
    for side in "lr":
        h, c = holder(servos[f"yaw_{side}"]); sol = h if sol is None else sol + h; cuts.append(c)
    sol += box(-TX, TX, -TY, TY, Z_FLOOR, Z_FLOOR + WALL)                                  # floor
    sol += box(-TX, TX, -TY, TY, Z_DECK, Z_DECK + WALL)                                     # deck
    for x0, x1 in ((-TX, -TX + WALL), (TX - WALL, TX)):
        sol += box(x0, x1, -TY, TY, Z_FLOOR, Z_LID)                                          # back, front wall
    for y0, y1 in ((-TY, -TY + WALL), (TY - WALL, TY)):
        sol += box(-TX, TX, y0, y1, Z_FLOOR, Z_LID)                                          # side walls
    for xx, yy in LID_M3:
        sol += cyl((xx, yy, Z_DECK), (0, 0, 1), 4.0, 0, Z_LID - Z_DECK)
        cuts.append(cyl((xx, yy, Z_LID - 8), (0, 0, 1), 1.25, 0, 9))                        # M3 tapped / self-tapping, 8 deep
    for s in (1, -1):
        yaw = servos["yaw_l" if s > 0 else "yaw_r"]
        cuts.append(cyl((0, s * HY, Z_FLOOR - 1), (0, 0, 1), HUB_R + 1.5, 0, WALL + 2))      # yaw horn + boss
        cuts.append(box(-TX - 1, -TX + WALL + 1, s * 4.0, s * 17.0, Z_FLOOR + WALL + 1, Z_FLOOR + WALL + 12))  # cable slot in the back wall, to the leg
        cuts.append(cyl((0, s * HY, Z_DECK - 1), (0, 0, 1), HUB_R + 0.5, 0, WALL + 2))       # yaw back horn under the deck
        p0, p1 = yaw.w(-3.6, -9.5, -17.7), yaw.w(0.6, 9.5, -17.7)                            # yaw servo connectors: plugs come up
        cuts.append(box(min(p0[0], p1[0]), max(p0[0], p1[0]), min(p0[1], p1[1]), max(p0[1], p1[1]), Z_DECK - 1, Z_DECK + WALL + 1))
        yc = s * BOARD["yc"]
        cuts.append(box(-TX - 1, -TX + WALL + 1, yc - 6, yc + 6, Z_BOARD - 1, Z_BOARD + 6))  # USB-C hole
        for hx, hy in BOARD_HOLES:
            sol += cyl((hx, yc + hy, Z_DECK + WALL), (0, 0, 1), 2.5, 0, STANDOFF)
            cuts.append(cyl((hx, yc + hy, Z_DECK), (0, 0, 1), 0.9, 0, WALL + STANDOFF + 1))  # M2 self-tapping
    cuts.append(box(-10, 10, -6, 6, Z_DECK - 1, Z_DECK + WALL + 1))                           # cables from the deck down to the floor
    # 2026-12-01: the yaw servos (without horn) slide in from the short side walls, as Chris did on the first print: an opening a little
    # bigger than the servo's end face, from the floor to the deck, and a slot in the deck for the servo's connector housings (they stand
    # 1.5 mm proud of the back face) up to the plug cutout. The servo cables come in through the same opening.
    for s in (1, -1):
        cuts.append(box(-SIDE_OPEN / 2, SIDE_OPEN / 2, s * (TY - WALL - 1), s * (TY + 1), Z_FLOOR + WALL, Z_DECK))
        cuts.append(box(-DECK_SLOT / 2, DECK_SLOT / 2, s * 28.5, s * (TY + 1), Z_DECK - 1, Z_DECK + WALL + 1))
    return finish(sol, cuts)


SIDE_OPEN, DECK_SLOT = 27.0, 19.0    # servo end face 24.8 wide; connector housings span x -8.6..8.6


DECK_GAP = 0.3
def split_torso(full):
    """The deck is a separate plate (2026-12-01: with the deck printed in, the yaw servos were sealed between floor and deck and could not
    be fitted). Torso = floor, walls, yaw holders without their top plates, lid bosses: the servos drop in from above and are screwed
    through the floor. Deck = the yaw holders' top plates (with their screw feet) + board standoffs, resting on the holder walls, screwed
    into the servos' back holes; it clears the walls and the lid bosses by DECK_GAP."""
    inner = box(-TX + WALL, TX - WALL, -TY + WALL, TY - WALL, Z_DECK, Z_LID + 1)
    bosses = [cyl((xx, yy, Z_DECK - 1), (0, 0, 1), 4.0, 0, Z_LID - Z_DECK + 2) for xx, yy in LID_M3]
    feet = []
    for side in "lr":
        loc = servos[f"yaw_{side}"].location(); zb_in = CASE["zb"] - CLR
        for hx, hy in BACK_HOLES:
            feet.append(loc * b.Pos(hx, hy, zb_in) * b.Cylinder(2.6, abs(zb_in - BACK_AT_HOLES), align=(b.Align.CENTER, b.Align.CENTER, b.Align.MIN)))
    region = inner
    for bo in bosses: region -= bo
    deck = full & region
    for f in feet: deck += full & f
    shell = box(-TX + WALL + DECK_GAP, TX - WALL - DECK_GAP, -TY + WALL + DECK_GAP, TY - WALL - DECK_GAP, Z_DECK - 20, Z_LID + 1)
    deck = deck & shell
    for xx, yy in LID_M3: deck -= cyl((xx, yy, Z_DECK - 1), (0, 0, 1), 4.0 + DECK_GAP, 0, Z_LID - Z_DECK + 2)
    lower = full - region
    for xx, yy in LID_M3: lower += full & cyl((xx, yy, Z_DECK - 1), (0, 0, 1), 4.0, 0, Z_LID - Z_DECK + 2)
    for side in "lr":
        loc = servos[f"yaw_{side}"].location(); zb_in = CASE["zb"] - CLR
        for hx, hy in BACK_HOLES:
            lower -= loc * b.Pos(hx, hy, zb_in) * b.Cylinder(2.6 + DECK_GAP, abs(zb_in - BACK_AT_HOLES), align=(b.Align.CENTER, b.Align.CENTER, b.Align.MIN))
    return lower, deck


LID_RIM = 6.0                       # 2026-12-02: open lid (Chris wants to reach the boards): a rim, corner pads round the M3 holes
LID_STRIP = 24.0                    # and one strip across the middle (front to back) that carries the Nano 33 IoT


def make_lid():
    """Open lid: a 6 mm rim, corner pads round the four M3 holes and a 24 mm strip across the middle with the Nano 33 IoT seat (one
    1.6 mm hole per header pin, as on the test-bench link). Two large windows left and right give access to the boards and cables."""
    sol = box(-TX, TX, -TY, TY, Z_LID, TORSO_TOP); cuts = []
    for sy in (-1, 1):
        y0, y1 = sorted((sy * LID_STRIP / 2, sy * (TY - LID_RIM)))
        win = box(-TX + LID_RIM, TX - LID_RIM, y0, y1, Z_LID - 1, TORSO_TOP + 1)
        for xx, yy in LID_M3:                                   # keep a square pad round each M3 hole
            win -= box(xx - 5.5, xx + 5.5, yy - 5.5, yy + 5.5, Z_LID - 2, TORSO_TOP + 2)
        cuts.append(win)
    for yy in (-7.62, 7.62):
        for k in range(15):
            xx = -43.16 / 2 + 3.81 + 2.54 * k
            cuts.append(cyl((xx, yy, Z_LID - 1), (0, 0, 1), 0.8, 0, WALL + 2))
    for xx, yy in LID_M3:
        cuts.append(cyl((xx, yy, Z_LID - 1), (0, 0, 1), M3 / 2, 0, WALL + 2))
    return finish(sol, cuts)


def make_yaw_bracket(side):
    """On the yaw servo's front horn: a horn boss and plate, and below it the holder for the hip-roll servo (body up, horns front and
    back), as the v3 torso held it. The boss turns in the floor hole; the plate stays 2 mm under the floor."""
    roll, yaw = servos[f"roll_{side}"], servos[f"yaw_{side}"]
    s = 1 if side == "l" else -1
    h, hc = holder(roll)
    x0, x1 = CASE["zb"] - CLR - WALL, CASE["zf"] + CLR + WALL
    y0, y1 = s * HY + CASE["y"][0] - CLR - WALL, s * HY + CASE["y"][1] + CLR + WALL
    plate = box(x0, x1, min(y0, y1), max(y0, y1), YB_TOP, YB_TOP + PLATE)
    boss = cyl((0, s * HY, YB_TOP + PLATE), (0, 0, 1), HUB_R, 0, YAW_BOSS)
    body = h + plate + boss
    # 2026-12-01: holder end wall + plate + boss is 10 mm, too thick for the 6 mm horn screws, and their heads sat in the roll servo's
    # space. Counterbore each horn screw from the holder side so 4 mm (= PLATE, as on every other bracket) is left under the horn and
    # the heads sit inside the end wall/plate, clear of the roll servo.
    cb = []
    for a in (-1, 1):
        for bb in (-1, 1):
            p = yaw.w(SHAFT_X + a * PITCH_R / np.sqrt(2), bb * PITCH_R / np.sqrt(2), FRONT_HORN)
            cb.append(cyl((p[0], p[1], YB_TOP - WALL - 1), (0, 0, 1), HORN_HEAD / 2, 0, (Z_YAW_HORN - PLATE) - (YB_TOP - WALL - 1)))
    return finish(body, [hc, horn_holes(yaw, FRONT_HORN, 1)] + cb)


def make_hip(side):
    """Cross bracket: one clevis on the hip-roll horns (plates across x), one on the hip-pitch horns (plates across y), joined by a
    frame plate between the two axes. The hip-pitch servo body hangs down in the leg, so no holder can swing into anything here."""
    roll, pitch = servos[f"roll_{side}"], servos[f"pitch_{side}"]
    S = 1 if side == "l" else -1; s = S * LEG_DIR   # S: which side; s: which way the leg servos face
    z_frame0, z_frame1 = Z_ROLL - 21.0, Z_ROLL - 17.0          # below the roll servo case sweep, above the pitch servo case sweep
    ys = [S * HY + s * (BACK_HORN - PLATE), S * HY + s * (FRONT_HORN + PLATE)]
    frame = box(BACK_HORN - PLATE, FRONT_HORN + PLATE, min(ys), max(ys), z_frame0, z_frame1)
    body = clevis(roll, z_frame0, frame) + clevis(pitch, z_frame1, frame)
    return finish(body, [horn_holes(roll, FRONT_HORN, 1), horn_holes(roll, BACK_HORN, -1),
                         horn_holes(pitch, FRONT_HORN, 1), horn_holes(pitch, BACK_HORN, -1)])


def make_thigh(side):
    """Holds the hip-pitch servo (far end down) at the top and the knee servo (far end up) at the bottom."""
    pitch, knee = servos[f"pitch_{side}"], servos[f"knee_{side}"]
    hp, cp = holder(pitch); hk, ck = holder(knee)
    S = 1 if side == "l" else -1; s = S * LEG_DIR   # S: which side; s: which way the leg servos face
    xw = CASE["y"][1] + CLR + WALL
    z0, z1 = Z_KNEE + (SHAFT_X - CASE["x"][0]) - 17.0, Z_PITCH - (SHAFT_X - CASE["x"][0]) + 17.0
    body = hp + hk
    for face, sgn in ((CASE["zf"] + CLR, 1), (CASE["zb"] - CLR, -1)):
        yy = [S * HY + s * face, S * HY + s * (face + sgn * WALL)]
        body += box(-xw, xw, min(yy), max(yy), z0, z1)
    body = finish(body, [cp, ck])
    for p, n in clip_spots(side)["thigh"]:
        body += clip(p, n)
    return body


def make_shank(side):
    """Clevis on both knee horns, down to a holder for the ankle servo (far end up)."""
    knee, ankle = servos[f"knee_{side}"], servos[f"ankle_{side}"]
    h, hc = holder(ankle)
    z_top_ankle = Z_ANKLE + (SHAFT_X - CASE["x"][0]) + CLR + WALL
    S = 1 if side == "l" else -1; s = S * LEG_DIR   # S: which side; s: which way the leg servos face
    yo = [S * HY + s * FRONT_HORN, S * HY + s * (FRONT_HORN + PLATE)]
    yi = [S * HY + s * BACK_HORN, S * HY + s * (BACK_HORN - PLATE)]
    body = clevis(knee, Z_ANKLE + 18.5, h)
    for ys, face in ((yo, CASE["zf"] + CLR), (yi, CASE["zb"] - CLR)):
        yy = ys + [S * HY + s * face]
        body += box(-HUB_R, HUB_R, min(yy), max(yy), Z_ANKLE + 18.5, z_top_ankle)
    body = finish(body, [hc, horn_holes(knee, FRONT_HORN, 1), horn_holes(knee, BACK_HORN, -1),
                         ankle.location() * box(CASE["x"][0] - CLR, HOLD_FROM + 2, CASE["y"][0] - CLR, CASE["y"][1] + CLR, CASE["zb"] - CLR, CASE["zf"] + CLR)])
    for p, n in clip_spots(side)["shank"]:
        body += clip(p, n)
    return body


def make_foot(side):
    """The printed feet are the original ones (front horn outward, wide 4 mm rim inside). With LEG_DIR = -1 the ankle servo is turned
    round, so the foot sits 1.4 mm (FRONT_HORN + BACK_HORN) further in to meet the horns; the clevis spacing is the same either way."""
    s = 1 if side == "l" else -1
    ankle = Servo(f"ankle_{side}_orig", (0, s * HY, Z_ANKLE), ez=(0, s, 0), ex=(0, 0, -1))
    sole = box(-52, 68, s * HY - 26, s * HY + 26, 0, 4)          # 120 mm, the same foot as v5/v6 (2026-11-30)
    foot = finish(clevis(ankle, 2, sole), [horn_holes(ankle, FRONT_HORN, 1), horn_holes(ankle, BACK_HORN, -1)])
    if LEG_DIR < 0:
        foot = b.Pos(0, -s * (FRONT_HORN + BACK_HORN), 0) * foot
    return foot


parts = {"torso": make_torso(), "lid": make_lid()}   # deck printed in again (split_torso kept for reference)
for side in "lr":
    parts[f"yawbr_{side}"] = make_yaw_bracket(side)
    parts[f"hip_{side}"] = make_hip(side); parts[f"thigh_{side}"] = make_thigh(side)
    parts[f"shank_{side}"] = make_shank(side); parts[f"foot_{side}"] = make_foot(side)
for k, v in parts.items():
    assert v.is_valid, k
    print(f"{k:8s} solids {len(v.solids())}  volume {v.volume:7.0f} mm3  bbox {np.round([v.bounding_box().size.X, v.bounding_box().size.Y, v.bounding_box().size.Z], 1)}")

# ---------------------------------------------------------------- fit checks against the official servo model
step = b.import_step(str(HERE / "vendor" / "STS3215_03a.step"))
# the STEP has a simplified front horn (2.5 mm) and no back horn; the real horns are thicker, so remove the STEP horn for the check
horn_cut = b.Pos(SHAFT_X, 0, 16.2) * b.Cylinder(10.5, 5, align=(b.Align.CENTER, b.Align.CENTER, b.Align.MIN))
step_case = step - horn_cut
placed = {k: sv.location() * step_case for k, sv in servos.items()}
report = {}
for pk, part in parts.items():
    for sk, sv in placed.items():
        inter = part & sv
        v = sum(s.volume for s in inter.solids()) if inter else 0.0
        if v > 0.05:
            report[f"{pk} x {sk}"] = round(v, 2)
print("overlaps > 0.05 mm3:", report if report else "none")
# turning the yaw +-45 deg: bracket, roll servo and hip bracket must stay clear of the torso
yaw_clear = {}
for side in "lr":
    s_ = 1 if side == "l" else -1
    moving = parts[f"yawbr_{side}"] + placed[f"roll_{side}"] + parts[f"hip_{side}"]
    for deg in (-45, -20, 20, 45):
        rot = b.Pos(0, s_ * HY, 0) * b.Rot(0, 0, deg) * b.Pos(0, -s_ * HY, 0)
        inter = parts["torso"] & (rot * moving)
        v = sum(x.volume for x in inter.solids()) if inter else 0.0
        if v > 0.05: yaw_clear[f"{side} {deg}"] = round(v, 2)
print("yaw +-45 deg against the torso:", yaw_clear if yaw_clear else "clear")
json.dump(report, open(OUT / "fit_report.json", "w"), indent=1)

# ---------------------------------------------------------------- outputs
def mesh_of(shape, tol=0.05):
    vs, fs = shape.tessellate(tol)
    m = trimesh.Trimesh(np.array([[v.X, v.Y, v.Z] for v in vs]), np.array(fs))
    m.merge_vertices(digits_vertex=4)
    if not m.is_watertight:
        trimesh.repair.fill_holes(m); trimesh.repair.fix_normals(m)
    if not m.is_watertight:                     # last resort: let build123d write the STL from the solid itself
        import tempfile; f = tempfile.mktemp(suffix=".stl"); b.export_stl(shape, f, tolerance=tol); m = trimesh.load(f); m.merge_vertices(digits_vertex=4)
    return m


meshes = {k: mesh_of(v) for k, v in parts.items()}
for k, m in meshes.items():
    m.export(OUT / f"{k}.stl")
servo_meshes = {k: mesh_of(v, 0.15) for k, v in placed.items()}
for k, m in servo_meshes.items():
    m.export(OUT / f"servo_{k}.stl")
# horns for the viewer (the STEP has none on the back): a 20 mm disc, 2.5 mm thick, ending at the horn face. Every servo has a front
# horn; all but the yaw also carry a back horn (idler on the rear bearing), because their brackets grip both sides.
for k, sv in servos.items():
    hs = [("front", FRONT_HORN, 1)] + ([] if k.startswith("yaw") else [("back", BACK_HORN, -1)])
    hm = []
    for nm, face, out in hs:
        c = sv.w(SHAFT_X, 0, face - out * 2.5)
        hm.append(mesh_of(cyl(c, sv.ez * out, 10.0, 0, 2.5), 0.1))
    trimesh.util.concatenate(hm).export(OUT / f"horns_{k}.stl")
bad = [k for k, m in list(meshes.items()) + list(servo_meshes.items()) if not m.is_watertight]
print("meshes not watertight:", bad if bad else "none")
# ---------------------------------------------------------------- electronics (simple shapes, for looks and mass)
def tbox(x0, x1, y0, y1, z0, z1):
    m = trimesh.creation.box(extents=[x1 - x0, y1 - y0, z1 - z0]); m.apply_translation([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2]); return m


elec = {}
for side, s_ in (("l", 1), ("r", -1)):
    yc = s_ * BOARD["yc"]; zb, zt = Z_BOARD, Z_BOARD + BOARD_T
    elec[f"board_{side}"] = tbox(BOARD["x"][0], BOARD["x"][1], yc - 12.5, yc + 12.5, zb, zt)
    elec[f"parts_{side}"] = trimesh.util.concatenate([
        tbox(BOARD["x"][1] - 8, BOARD["x"][1], yc - 5, yc + 5, zt, zt + 10.5),                   # screw terminal (power in)
        trimesh.creation.cylinder(4.0, 10.0, transform=trimesh.transformations.translation_matrix([BOARD["x"][1] - 14, yc + 7, zt + 5])),  # 100 uF
        tbox(BOARD["x"][0] - 1, BOARD["x"][0] + 6.5, yc - 4.5, yc + 4.5, zt, zt + 3.3),         # USB-C
        tbox(-6, 2, yc - 4, yc + 4, zt, zt + 6)])                                                # servo socket
elec["nano"] = tbox(-21.6, 21.6, -9, 9, TORSO_TOP + 2.5, TORSO_TOP + 4.1)
for k, m in elec.items():
    m.export(OUT / f"elec_{k}.stl")
json.dump(dict(TORSO_TOP=TORSO_TOP, TX=TX, TY=TY, Z_FLOOR=Z_FLOOR, Z_DECK=Z_DECK, Z_BOARD=Z_BOARD, Z_LID=Z_LID, Z_YAW=Z_YAW, CABLE_D=CABLE_D,
               clips={f"{k}_{sd}": [[list(p), list(n)] for p, n in v] for sd in "lr" for k, v in clip_spots(sd).items()},
               HY=HY, Z_ANKLE=Z_ANKLE, Z_KNEE=Z_KNEE, Z_PITCH=Z_PITCH, Z_ROLL=Z_ROLL, L_THIGH=L_THIGH, L_SHANK=L_SHANK, H_HIP=H_HIP,
               volumes_mm3={k: float(m.volume) for k, m in meshes.items()},
               servos={k: dict(p=sv.p.tolist(), ez=sv.ez.tolist(), ex=sv.ex.tolist()) for k, sv in servos.items()}),
          open(OUT / "biped_v4_params.json", "w"), indent=1)
trimesh.util.concatenate(list(meshes.values()) + list(servo_meshes.values())).export(OUT / "assembly.stl")
print("wrote", OUT)
