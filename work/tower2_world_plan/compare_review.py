"""Annotated analytical comparison; does not change the Gazebo world."""

import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

os.environ.setdefault("MPLCONFIGDIR", "/tmp/mpl-tower2-review")

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Patch


HERE = Path(__file__).resolve().parent
OUT = HERE.parents[1] / "outputs" / "tower2_world_v2"
DENAH = Path("/home/akmal/Documents/SKRIPSI/software/src/WheelChair/references/Denah lt2 bersih.png")
world = ET.parse(OUT / "world.sdf").getroot().find("world")
structure = world.find("model[@name='tower2_walls_and_columns']")
manifest = json.loads((OUT / "layout.json").read_text())

fig, axes = plt.subplots(2, 1, figsize=(19, 10), dpi=170,
                         sharex=True, sharey=True)
fig.patch.set_facecolor("white")
image = plt.imread(DENAH)
height, width = image.shape[:2]
# Grid A/3 is approximately pixel (260, 549); grid spacing ≈17.30 px/m.
axes[0].imshow(image, extent=((0 - 260) / 17.30,
                              (width - 260) / 17.30,
                              (549 - height) / 17.30,
                              549 / 17.30), zorder=0)
axes[0].set_title("A · Denah asli (garis grid dijadikan acuan)", loc="left")

axes[1].set_facecolor("#fafafa")
for item in structure.findall("./link/collision"):
    x, y, *_ = [float(v) for v in item.findtext("pose").split()]
    sx, sy, *_ = [float(v) for v in item.findtext("geometry/box/size").split()]
    color = "#35434a" if item.get("name", "").startswith("column_") else "#71818a"
    axes[1].add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy,
                                facecolor=color, linewidth=0, zorder=1))
axes[1].set_title("B · World v2 (footprint collision SDF)", loc="left")

same = "#12845c"
regions = [
    ("S1", same, 12.6, 10.8, 14.6, 7.0),
    ("S2", same, 12.6, 0.0, 14.6, 7.3),
    ("S3", same, 7.2, 7.3, 25.2, 3.5),
    ("S4", same, 0.0, 10.8, 7.2, 7.0),
    ("S5", same, 7.2, 10.8, 5.4, 7.0),
    ("S5", same, 27.2, 10.8, 5.2, 7.0),
    ("S5", same, 7.2, 0.0, 5.4, 7.3),
    ("S5", same, 27.2, 0.0, 5.2, 7.3),
    ("R1", same, 32.4, 10.8, 7.2, 7.0),
    ("R2", same, 32.4, 0.0, 7.2, 7.3),
]
for ax in axes:
    for label, color, x, y, w, h in regions:
        ax.add_patch(Rectangle((x, y), w, h, fill=False, edgecolor=color,
                               linewidth=1.55, zorder=4))
        if label not in ("S5",):
            ax.text(x + 0.18, y + h - 0.18, label, color="white",
                    fontsize=8, fontweight="bold", va="top", ha="left",
                    bbox=dict(facecolor=color, edgecolor="none", pad=2),
                    zorder=5)
    ax.set_xlim(-0.9, 40.5)
    ax.set_ylim(-0.9, 18.7)
    ax.set_aspect("equal")
    ax.set_xticks([0, 7.2, 10.8, 18, 25.2, 32.4, 39.6])
    ax.set_yticks([0, 10.8, 17.8])
    ax.grid(color="#c8ced1", alpha=0.35, linewidth=0.45, zorder=2)
    ax.set_ylabel("Y [m]")
axes[1].set_xlabel("X [m] dari grid A/3")
fig.legend(handles=[Patch(facecolor="none", edgecolor=same,
                          label="Bentuk utama mendekati denah; R3 sengaja tidak dimodelkan")],
           loc="lower center", ncol=1, frameon=False, fontsize=9)
fig.subplots_adjust(top=0.95, bottom=0.10, hspace=0.2)
fig.savefig(OUT / "denah_bersih_comparison_review.png", dpi=170)
print(OUT / "denah_bersih_comparison_review.png")
