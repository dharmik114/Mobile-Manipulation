#!/usr/bin/env python3
"""Pick random free positions for the red/green/blue cubes, then write
   1) config/cubes.yaml  (used by the behavior tree)   2) world/fetch_world.sdf (used by Gazebo)
Usage (from workspace root):  python3 src/mobman_bringup/scripts/randomize_cubes.py --seed 7
Then rebuild or re-source (colcon build --symlink-install is enough)."""
import argparse, math, random, re
from pathlib import Path
import numpy as np
from PIL import Image

SRC = Path(__file__).resolve().parents[2]
HOME = (-1.8, 0.0)     # robot sleeping / start position  (keep equal to bt_params.yaml and display.launch.py)
BASE = (0.0, -1.6)     # drop position of the robot        (keep equal to bt_params.yaml)
STANDOFF = 0.55        # robot stops this far from the cube before fine alignment
COLORS = ["red", "green", "blue"]

ap = argparse.ArgumentParser()
ap.add_argument("--seed", type=int, default=7)
ap.add_argument("--map", default=str(SRC / "mobman_navigation/map/my_map.pgm"))
ap.add_argument("--world-in", default=str(SRC / "mobman_description/world/ob_world.sdf"))
ap.add_argument("--world-out", default=str(SRC / "mobman_description/world/fetch_world.sdf"))
ap.add_argument("--yaml-out", default=str(SRC / "mobman_bringup/config/cubes.yaml"))
a = ap.parse_args()

# ---- occupancy from the Nav2 map ----
res = 0.05
map_yaml = Path(a.map).with_suffix(".yaml")
map_meta = map_yaml.read_text() if map_yaml.exists() else ""
origin_match = re.search(r"^origin:\s*\[\s*([^,]+),\s*([^,]+),", map_meta, re.MULTILINE)
resolution_match = re.search(r"^resolution:\s*([^\s]+)", map_meta, re.MULTILINE)
if origin_match and resolution_match:
    ox, oy = float(origin_match.group(1)), float(origin_match.group(2))
    res = float(resolution_match.group(1))
else:
    raise SystemExit(f"map origin/resolution is missing from {map_yaml}")
img = np.array(Image.open(a.map).convert("L"), dtype=float)
H = img.shape[0]
rows, cols = np.nonzero((255 - img) / 255.0 > 0.65)
occ = np.stack([ox + (cols + 0.5) * res, oy + (H - 1 - rows + 0.5) * res], axis=1)
def clearance(p): return float(np.min(np.hypot(occ[:, 0] - p[0], occ[:, 1] - p[1])))

rnd = random.Random(a.seed)
cubes = {}
for color in COLORS:
    for _ in range(20000):
        cx, cy = rnd.uniform(-2.0, 2.0), rnd.uniform(-2.0, 2.0)
        if clearance((cx, cy)) < 0.55: continue
        if math.hypot(cx - HOME[0], cy - HOME[1]) < 1.0 or math.hypot(cx - BASE[0], cy - BASE[1]) < 1.0: continue
        if any(math.hypot(cx - c[0], cy - c[1]) < 1.0 for c in cubes.values()): continue
        yaws = [rnd.uniform(-math.pi, math.pi) for _ in range(40)]
        ok = None
        for yaw in yaws:       # robot faces the cube: approach point + midpoint must be free
            ax, ay = cx - STANDOFF * math.cos(yaw), cy - STANDOFF * math.sin(yaw)
            mx, my = cx - 0.5 * STANDOFF * math.cos(yaw), cy - 0.5 * STANDOFF * math.sin(yaw)
            if abs(ax) < 2.0 and abs(ay) < 2.0 and clearance((ax, ay)) > 0.5 and clearance((mx, my)) > 0.4:
                ok = yaw; break
        if ok is None: continue
        cubes[color] = (round(cx, 3), round(cy, 3), round(ok, 3)); break
    else:
        raise SystemExit(f"could not place {color}; try another --seed")

# ---- yaml ----
lines = ["# Cube locations in the MAP frame: [x, y, approach_yaw]. Written by randomize_cubes.py",
         "# approach_yaw = direction the robot faces when it drives up to the cube.",
         "bt_runner:", "  ros__parameters:", "    cube_colors: [red, green, blue]", "    cubes:"]
for c in COLORS: lines.append(f"      {c}: [{cubes[c][0]}, {cubes[c][1]}, {cubes[c][2]}]")
Path(a.yaml_out).write_text("\n".join(lines) + "\n")

# ---- world ----
rgb = {"red": "0.9 0.1 0.1 1", "green": "0.1 0.8 0.1 1", "blue": "0.1 0.2 0.9 1"}
def model(c):
    x, y, _ = cubes[c]; m, s = 0.005, 0.025; i = m * s * s / 6
    return f"""    <model name='cube_{c}'>
      <pose>{x} {y} 0.0125 0 0 0</pose>
      <static>false</static>
      <link name='link'>
        <inertial><mass>{m}</mass><inertia><ixx>{i:.3e}</ixx><iyy>{i:.3e}</iyy><izz>{i:.3e}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <collision name='collision'><geometry><box><size>{s} {s} {s}</size></box></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction><contact><ode><kp>100000.0</kp><kd>1.0</kd></ode></contact></surface></collision>
        <visual name='visual'><geometry><box><size>{s} {s} {s}</size></box></geometry>
          <material><ambient>{rgb[c]}</ambient><diffuse>{rgb[c]}</diffuse></material></visual>
      </link>
    </model>
"""
w = Path(a.world_in).read_text()
w = re.sub(r"\s*<model name='pickup_box'>.*?</model>", "", w, count=1, flags=re.S)
w = w.replace("</world>", "".join(model(c) for c in COLORS) + "  </world>")
Path(a.world_out).write_text(w)
print("cubes:", cubes)
