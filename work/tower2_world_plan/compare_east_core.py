"""Overlay current R1/R2 SDF collision geometry on the clean plan."""

import os
os.environ.setdefault("MPLCONFIGDIR", "/tmp/mpl-tower2-east-core")
from pathlib import Path
import xml.etree.ElementTree as ET

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

HERE = Path(__file__).resolve().parent
OUT = HERE.parents[1] / "outputs" / "tower2_world_v2"
DENAH = Path("/home/akmal/Documents/SKRIPSI/software/src/WheelChair/references/Denah lt2 bersih.png")
world = ET.parse(OUT / "world.sdf").getroot().find("world")
structure = world.find("model[@name='tower2_walls_and_columns']")
image = plt.imread(DENAH)
px_per_m = 685 / 39.6
x0, y0 = 260, 549
fig, axes = plt.subplots(1, 2, figsize=(13, 10), dpi=180)
for ax, title, ylim in ((axes[0], "R1 · dua WC, Janitor, Panel", (385, 225)),
                        (axes[1], "R2 · dua lift dan jalur samping", (555, 405))):
    ax.imshow(image)
    ax.set_xlim(810, 950)
    ax.set_ylim(*ylim)
    ax.set_title(title, fontsize=12)
    ax.grid(color="#78909c", linewidth=0.4, alpha=0.3)
    ax.set_xlabel("Piksel denah bersih")

for item in structure.findall("./link/collision"):
    name = item.get("name", "").removesuffix("_collision")
    if not name.startswith(("east_wc_", "east_panel_", "east_janitor_",
                            "east_lift_", "east_stair_")):
        continue
    x, y, *_ = map(float, item.findtext("pose").split())
    sx, sy, *_ = map(float, item.findtext("geometry/box/size").split())
    px = x0 + (x - sx / 2) * px_per_m
    py = y0 - (y + sy / 2) * px_per_m
    patch = Rectangle((px, py), sx * px_per_m, sy * px_per_m,
                      facecolor="#d94831", edgecolor="#b32320",
                      linewidth=1.0, alpha=0.68, zorder=6)
    (axes[0] if y > 8 else axes[1]).add_patch(patch)
fig.suptitle("Collision world R1/R2 di atas denah bersih · merah = model", fontsize=15)
fig.tight_layout()
path = OUT / "denah_bersih_overlay_r1_r2.png"
fig.savefig(path)
plt.close(fig)
print(path)
