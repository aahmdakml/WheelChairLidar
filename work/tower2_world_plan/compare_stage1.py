"""Overlay stage-1 SDF collision geometry on the grid-calibrated clean plan."""

import os
os.environ.setdefault("MPLCONFIGDIR", "/tmp/mpl-tower2-stage1-compare")
from pathlib import Path
import xml.etree.ElementTree as ET

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Patch

HERE = Path(__file__).resolve().parent
OUT = HERE.parents[1] / "outputs" / "tower2_world_v2"
DENAH = Path("/home/akmal/Documents/SKRIPSI/software/src/WheelChair/references/Denah lt2 bersih.png")
world = ET.parse(OUT / "world.sdf").getroot().find("world")
structure = world.find("model[@name='tower2_walls_and_columns']")
image = plt.imread(DENAH)

# Grid A/3 = (260, 549) px; 39.60 m spans approximately 685 px.
px_per_m = 685 / 39.6
x0, y0 = 260, 549
fig, axes = plt.subplots(1, 2, figsize=(15, 9), dpi=180)
for ax, title, xlim in ((axes[0], "Barat: tangga, 2 lift, Kadep/Sekdep", (248, 500)),
                        (axes[1], "Timur: Kadep/Sekdep", (688, 830))):
    ax.imshow(image)
    ax.set_xlim(*xlim)
    ax.set_ylim(557, 225)
    ax.set_title(title, fontsize=12)
    ax.grid(color="#78909c", linewidth=0.4, alpha=0.3)
    ax.set_xlabel("Piksel denah bersih")

for item in structure.findall("./link/collision"):
    name = item.get("name", "").removesuffix("_collision")
    if not name.startswith(("west_core_mid", "west_lift_split",
                            "office_west_north_split", "office_west_south_split",
                            "office_east_north_split", "office_east_south_split",
                            "office_west_north_side", "office_east_north_side")):
        continue
    x, y, *_ = map(float, item.findtext("pose").split())
    sx, sy, *_ = map(float, item.findtext("geometry/box/size").split())
    px = x0 + (x - sx / 2) * px_per_m
    py = y0 - (y + sy / 2) * px_per_m
    patch = Rectangle((px, py), sx * px_per_m, sy * px_per_m,
                      facecolor="#d94831", edgecolor="#b32320",
                      linewidth=1.0, alpha=0.7, zorder=6)
    (axes[0] if x < 20 else axes[1]).add_patch(patch)

fig.suptitle("World tahap 1 di atas denah bersih · merah = collision Gazebo",
             fontsize=15)
fig.tight_layout()
path = OUT / "denah_bersih_overlay_tahap1.png"
fig.savefig(path)
plt.close(fig)
print(path)
