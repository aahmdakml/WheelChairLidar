"""Focused comparison of the middle column row and its adjacent walls."""

import os
from pathlib import Path
import xml.etree.ElementTree as ET

os.environ.setdefault("MPLCONFIGDIR", "/tmp/mpl-tower2-middle-row")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

HERE = Path(__file__).resolve().parent
OUT = HERE.parents[1] / "outputs" / "tower2_world_v2"
plan = plt.imread("/home/akmal/Documents/SKRIPSI/software/src/WheelChair/references/Denah lt2 bersih.png")
height, width = plan.shape[:2]
extent = ((0 - 260) / 17.30, (width - 260) / 17.30,
          (549 - height) / 17.30, 549 / 17.30)
root = ET.parse(OUT / "world.sdf").getroot()
structure = root.find(".//model[@name='tower2_walls_and_columns']")

fig, axes = plt.subplots(2, 1, figsize=(18, 6.8), dpi=180,
                         sharex=True, sharey=True)
for ax in axes:
    ax.imshow(plan, extent=extent, zorder=0)
    ax.set_xlim(6.1, 33.2)
    ax.set_ylim(9.5, 11.8)
    ax.set_aspect("equal")
    ax.set_yticks([10.15, 10.8, 11.45])
    ax.grid(color="#88a0ad", linewidth=0.5, alpha=0.5)
    ax.set_ylabel("Y [m]")
axes[0].set_title("A · Denah bersih — garis grid tengah dan dinding sebenarnya",
                  loc="left", fontsize=13)
axes[1].set_title("B · Collision world di atas denah — biru: kolom; merah: dinding",
                  loc="left", fontsize=13)

for item in structure.findall("./link/collision"):
    x, y, *_ = map(float, item.findtext("pose").split())
    sx, sy, *_ = map(float, item.findtext("geometry/box/size").split())
    if y + sy / 2 < 9.5 or y - sy / 2 > 11.8:
        continue
    column = item.get("name", "").startswith("column_")
    axes[1].add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy,
                                facecolor="#1c78a5" if column else "#dd4c39",
                                edgecolor="none", alpha=0.46 if column else 0.70,
                                zorder=2))
axes[1].set_xlabel("X dari grid A [m]")
fig.suptitle("Detail baris kolom tengah: acuan vs world terbaru",
             fontsize=17, weight="bold", y=0.99)
fig.subplots_adjust(left=0.055, right=0.98, top=0.88, bottom=0.12,
                    hspace=0.43)
path = OUT / "audit_bariskolom_tengah.png"
fig.savefig(path, dpi=180)
print(path)
