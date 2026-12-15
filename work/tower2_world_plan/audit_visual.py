"""Side-by-side visual audit of the current world against the clean plan."""

import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

os.environ.setdefault("MPLCONFIGDIR", "/tmp/mpl-tower2-audit")

import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Patch, Rectangle


HERE = Path(__file__).resolve().parent
OUT = HERE.parents[1] / "outputs" / "tower2_world_v2"
PLAN = Path("/home/akmal/Documents/SKRIPSI/software/src/WheelChair/references/Denah lt2 bersih.png")
manifest = json.loads((OUT / "layout.json").read_text())
root = ET.parse(OUT / "world.sdf").getroot()
structure = root.find(".//model[@name='tower2_walls_and_columns']")

green = "#16804e"
amber = "#d28c19"
blue = "#2876aa"

fig, axes = plt.subplots(2, 1, figsize=(19, 12.8), dpi=180)
fig.patch.set_facecolor("white")

plan = plt.imread(PLAN)
height, width = plan.shape[:2]
axes[0].imshow(plan, extent=((0 - 260) / 17.30,
                             (width - 260) / 17.30,
                             (549 - height) / 17.30,
                             549 / 17.30), zorder=0)
axes[0].set_title("A  ·  Denah bersih", loc="left", fontsize=17, pad=11)

axes[1].set_facecolor("#f8fafb")
for item in structure.findall("./link/collision"):
    x, y, *_ = map(float, item.findtext("pose").split())
    sx, sy, *_ = map(float, item.findtext("geometry/box/size").split())
    color = "#35434a" if item.get("name", "").startswith("column_") else "#667780"
    axes[1].add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy,
                                facecolor=color, edgecolor="none", zorder=1))
for opening in manifest["openings"]:
    axes[1].plot([(opening["x1"] + opening["x2"]) / 2],
                 [(opening["y1"] + opening["y2"]) / 2],
                 "o", color="#222222", markersize=2.2, zorder=2)
axes[1].set_title("B  ·  World Gazebo terbaru (footprint collision)",
                  loc="left", fontsize=17, pad=11)

# The same outlines are used on both plots, so the reader can compare by eye.
regions = [
    ("1", green, (0.0, 10.8, 7.2, 7.0)),  # west stair/lifts
    ("2", green, (7.2, 10.15, 5.4, 7.65)), # west offices
    ("3", green, (27.2, 0.0, 5.2, 7.3)), # east offices
    ("4", blue, (12.6, 10.15, 14.6, 7.65)), # service bay wall adaptation
    ("5", blue, (12.6, 0.0, 14.6, 7.3)),
    ("6", amber, (32.4, 10.8, 7.2, 7.0)), # R1 detailed partitions
    ("7", amber, (37.4, 2.5, 2.2, 1.1)), # R2 stair opening
]
for ax in axes:
    for number, color, (x, y, w, h) in regions:
        ax.add_patch(Rectangle((x, y), w, h, fill=False,
                               edgecolor=color, linewidth=2.2, zorder=5))
        # Labels are placed inside the same region in both views.
        px, py = x + min(0.55, w / 2), y + h - min(0.55, h / 2)
        ax.add_patch(Circle((px, py), 0.31, facecolor=color,
                            edgecolor="white", linewidth=1.2, zorder=6))
        ax.text(px, py, number, color="white", fontsize=9.5,
                weight="bold", ha="center", va="center", zorder=7)
    ax.set_xlim(-0.4, 40.0)
    ax.set_ylim(-0.4, 18.25)
    ax.set_aspect("equal")
    ax.set_xticks([0, 7.2, 12.6, 18.0, 25.2, 27.2, 32.4, 39.6])
    ax.set_yticks([0, 3.75, 7.3, 10.8, 13.8, 17.8])
    ax.grid(color="#dce1e4", linewidth=0.45, alpha=0.6, zorder=0)
    ax.set_ylabel("Y dari grid 3 [m]", fontsize=10)
axes[1].set_xlabel("X dari grid A [m]", fontsize=10)

legend = [Patch(facecolor="none", edgecolor=green, linewidth=2,
                label="1–3  Bentuk utama sesuai"),
          Patch(facecolor="none", edgecolor=blue, linewidth=2,
                label="4–5  Penyederhanaan yang disepakati: pelayanan berdinding"),
          Patch(facecolor="none", edgecolor=amber, linewidth=2,
                label="6–7  Detail perlu dicek pada denah / lokasi")]
fig.legend(handles=legend, loc="lower center", ncol=3,
           frameon=False, fontsize=10.5, bbox_to_anchor=(0.5, 0.004))
fig.suptitle("Audit denah bersih vs world Tower 2", x=0.11, y=0.985,
             ha="left", fontsize=22, weight="bold")
fig.text(0.11, 0.945,
         "6: sekat dan posisi pintu WC–Janitor–Panel  ·  "
         "7: bukaan menuju tangga kanan ada, tetapi ukuran dan titiknya masih perkiraan",
         fontsize=11, color="#43535a")
fig.subplots_adjust(left=0.08, right=0.96, top=0.895, bottom=0.075,
                    hspace=0.16)
result = OUT / "audit_denah_world_terbaru.png"
fig.savefig(result, dpi=180)
print(result)
