"""Find the print orientation of a part that needs the least support, and write it as <name>_print.stl (flat on z = 0).

Tries the 24 axis-aligned orientations. Overhang = area of faces that point down more than 45 deg and are not on the bed;
ties are broken by a lower height (stronger: fewer layers across the part) and a bigger first-layer area.

    uv run --no-project --python 3.12 --with trimesh --with scipy python cad/print_orient.py cad/biped_v4/hip_r.stl
"""
import sys, itertools
from pathlib import Path
import numpy as np, trimesh


def orientations():
    seen = []
    for ax in itertools.permutations(range(3)):
        for sg in itertools.product((1, -1), repeat=3):
            R = np.zeros((3, 3))
            for i, (a, s) in enumerate(zip(ax, sg)): R[i, a] = s
            if np.linalg.det(R) > 0 and not any(np.allclose(R, q) for q in seen):
                seen.append(R)
    return seen


def score(m):
    z0 = m.bounds[0][2]; n = m.face_normals; c = m.triangles_center
    down = n[:, 2] < -np.cos(np.radians(45))
    on_bed = c[:, 2] < z0 + 0.3
    over = m.area_faces[down & ~on_bed].sum()
    bed = m.area_faces[(n[:, 2] < -0.99) & on_bed].sum()
    return over, m.extents[2], bed


if __name__ == "__main__":
    src = Path(sys.argv[1]); m0 = trimesh.load(src)
    best = None
    for R in orientations():
        m = m0.copy(); T = np.eye(4); T[:3, :3] = R; m.apply_transform(T)
        over, h, bed = score(m)
        key = (round(over, -1), h, -bed)
        if best is None or key < best[0]: best = (key, R, m, over, h, bed)
    key, R, m, over, h, bed = best
    m.apply_translation(-m.bounds[0] + [0, 0, 0]); m.apply_translation([-m.extents[0] / 2, -m.extents[1] / 2, 0])
    as_is = score(m0)
    out = src.with_name(src.stem + "_print.stl"); m.export(out)
    print(f"{src.name}: as designed overhang {as_is[0]:.0f} mm2, height {as_is[1]:.1f} mm; best overhang {over:.0f} mm2, height {h:.1f} mm, "
          f"first layer {bed:.0f} mm2, size {np.round(m.extents, 1)} -> {out}")
    print("rotation (rows = new x, y, z from old axes):", R.astype(int).tolist())
