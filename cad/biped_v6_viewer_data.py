"""Pack the v6 (10-servo, Vertex Mini joint order) biped meshes for the 3D viewer: cad/biped_v6/viewer/biped.json."""
import json, base64
from pathlib import Path
import numpy as np, trimesh
D = Path(__file__).resolve().parent / "biped_v6"; P = json.load(open(D / "biped_v6_params.json"))
items = []


def add(name, file, color, link):
    m = trimesh.load(D / f"{file}.stl")
    items.append(dict(name=name, color=color, link=link, pos=base64.b64encode(m.vertices.astype(np.float32).tobytes()).decode(),
                      idx=base64.b64encode(m.faces.astype(np.uint32).tobytes()).decode()))


add("Romp (doos 120 × 112 × 64)", "torso", "#dfe3e8", "torso")
add("Deksel met Nano", "lid", "#cfd5db", "torso")
add("12 V-bordje (links voorin)", "elec_board_l", "#2c6fb5", "torso"); add("", "elec_parts_l", "#3a3d42", "torso")
add("5 V-bordje (rechts voorin)", "elec_board_r", "#2f9a6a", "torso"); add("", "elec_parts_r", "#3a3d42", "torso")
add("Nano 33 IoT", "elec_nano", "#1f7a8c", "torso")
E = json.load(open(D / "electronics.json"))
for k, v in E["parts"].items():
    add(v["label"] or "", f"elec_{k}", v["color"], v["link"])
for s, nl in (("l", "links"), ("r", "rechts")):
    add(f"Servo heup-pitch {nl} (C046, 5 V)", f"servo_pitch_{s}", "#4f8a4b", "torso")
    add(f"Juk {nl}", f"yoke_{s}", "#d9ad6a", f"yoke_{s}"); add(f"Servo heup-zijwaarts {nl}", f"servo_roll_{s}", "#3b3f4a", f"yoke_{s}")
    add(f"Kruisbeugel {nl}", f"hipr_{s}", "#d2a05a", f"hipr_{s}"); add(f"Servo dij-yaw {nl} (C044, 5 V)", f"servo_yaw_{s}", "#3d6f9e", f"hipr_{s}")
    add(f"Bovenbeen {nl}", f"thigh_{s}", "#c99a5b", f"thigh_{s}"); add(f"Servo knie {nl}", f"servo_knee_{s}", "#3b3f4a", f"thigh_{s}")
    add(f"Onderbeen {nl}", f"shank_{s}", "#b98a4d", f"shank_{s}"); add(f"Servo enkel {nl}", f"servo_ankle_{s}", "#3b3f4a", f"shank_{s}")
    add(f"Voet {nl}", f"foot_{s}", "#e07a4f", f"foot_{s}")
json.dump(dict(parts=items, wires=E["wires"], YR=P["YR"], Z_HIP=P["Z_HIP"], Z_YAW=P["Z_YAW"], Z_KNEE=P["Z_KNEE"], Z_ANKLE=P["Z_ANKLE"]),
          open(D / "viewer" / "biped.json", "w"))
print("biped.json", round((D / "viewer" / "biped.json").stat().st_size / 1e6, 1), "MB")
