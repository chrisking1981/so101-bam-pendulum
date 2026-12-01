"""Evaluate and film the idle ("breathing") policy: stands still, torso dips 15 mm every 3 s.

    MUJOCO_GL=cgl uv run --project ~/projects/bam python sim/biped6/idle_eval.py --run sim/biped6/runs/v4_idle
"""
import argparse, os, sys
import numpy as np, onnxruntime as ort, imageio.v2 as imageio
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from env import Biped6Env, BREATH_T, BREATH_A
ap = argparse.ArgumentParser(); ap.add_argument("--run", required=True); ap.add_argument("--variant", default="v4_lock"); a = ap.parse_args()
s = ort.InferenceSession(os.path.join(a.run, "policy.onnx"))
rows = []
for ep in range(20):   # randomized, with pushes and the Nano IMU errors
    e = Biped6Env(a.variant, randomize=True, idle=True, imu2=True); o, _ = e.reset(seed=100 + ep); Z, T = [], []; fell = False
    for k in range(e.max_steps):
        o, r, term, tr, info = e.step(s.run(None, {"obs": o[None]})[0][0]); Z.append(e.d.qpos[2] - e.h0); T.append(e.t)
        if term: fell = True; break
    Z, T = np.array(Z), np.array(T); tgt = -BREATH_A * 0.5 * (1 - np.cos(2 * np.pi * T / BREATH_T))
    rows.append((fell, np.hypot(*(e.d.qpos[:2] - e.xy0)) * 100, (Z.max() - Z.min()) * 1000, np.sqrt(np.mean((Z - tgt) ** 2)) * 1000))
R = np.array(rows, float)
print(f"falls {int(R[:,0].sum())}/20, drift mean {R[:,1].mean():.1f} cm (max {R[:,1].max():.1f}), dip {R[:,2].mean():.1f} mm, height error rms {R[:,3].mean():.1f} mm")
e = Biped6Env(a.variant, randomize=False, render=True, idle=True, episode_s=12.0); o, _ = e.reset(seed=0); frames = []
for k in range(e.max_steps):
    o, r, term, tr, info = e.step(s.run(None, {"obs": o[None]})[0][0]); frames.append(e.render())
    if term: break
out = os.path.join(a.run, "idle_v4_cad.mp4"); imageio.mimsave(out, frames, fps=50, quality=8, macro_block_size=1); print(out, "fell:", term)
