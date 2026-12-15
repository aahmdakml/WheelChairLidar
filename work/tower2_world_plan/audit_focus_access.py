"""Compare the current SDF openings with the cleaned plan in three regions."""

import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

os.environ.setdefault("MPLCONFIGDIR", "/tmp/mpl-tower2-door-audit")

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle


out = Path(__file__).resolve().parents[2] / "outputs/tower2_world_v2"
plan = plt.imread("/home/akmal/Documents/SKRIPSI/software/src/WheelChair/references/Denah lt2 bersih.png")
height, width = plan.shape[:2]
manifest = json.loads((out / "layout.json").read_text())
root = ET.parse(out / "world.sdf").getroot()
structure = root.find(".//model[@name='tower2_walls_and_columns']")
boxes = []
for collision in structure.findall("./link/collision"):
    x, y, *_ = map(float, collision.findtext("pose").split())
    sx, sy, *_ = map(float, collision.findtext("geometry/box/size").split())
    boxes.append((x - sx / 2, y - sy / 2, sx, sy,
                  collision.get("name", "").startswith("column_")))

regions = [
    ("Akses lobi kiri", (6.0, 9.2, 6.8, 10.5), ("west_core_face",)),
    ("Akses lobi kanan", (30.4, 33.6, 6.8, 10.5), ("east_core_face",)),
    ("WC, Janitor, Panel", (31.0, 40.0, 9.7, 18.3),
     ("east_wc", "east_panel", "east_janitor")),
]

fig, axes = plt.subplots(2, 3, figsize=(17, 12), dpi=160,
                         gridspec_kw={"width_ratios": [1, 1, 2.1]})
for col, (title, (xmin, xmax, ymin, ymax), prefixes) in enumerate(regions):
    source_ax, world_ax = axes[:, col]
    source_ax.imshow(plan,
                     extent=((0 - 260) / 17.3, (width - 260) / 17.3,
                             (549 - height) / 17.3, 549 / 17.3),
                     origin="upper", interpolation="nearest")
    world_ax.set_facecolor("#f7f9fa")
    for x, y, sx, sy, is_column in boxes:
        if x + sx < xmin or x > xmax or y + sy < ymin or y > ymax:
            continue
        world_ax.add_patch(Rectangle((x, y), sx, sy,
                                     facecolor=("#33434a" if is_column else
                                                "#788993"), linewidth=0))
    for opening in manifest["openings"]:
        if not opening["name"].startswith(prefixes):
            continue
        x1, y1, x2, y2 = (opening[key]
                          for key in ("x1", "y1", "x2", "y2"))
        world_ax.plot([x1, x2], [y1, y2], color="#e05a42", lw=4,
                      solid_capstyle="round")
        world_ax.plot([(x1 + x2) / 2], [(y1 + y2) / 2], "o",
                      color="#e05a42", ms=4)
    for ax in (source_ax, world_ax):
        ax.set_xlim(xmin, xmax)
        ax.set_ylim(ymin, ymax)
        ax.set_aspect("equal")
        ax.grid(color="#a7b6bb", alpha=0.3, lw=0.5)
        ax.tick_params(labelsize=7)
    source_ax.set_title(title + " · denah", fontsize=12)
    world_ax.set_title(title + " · world (merah = bukaan)", fontsize=12)

fig.suptitle("Audit terfokus: akses lobi dan WC–Janitor–Panel",
             fontsize=16, weight="bold")
fig.tight_layout(rect=(0, 0, 1, 0.96))
result = out / "audit_akses_wc_janitor_panel.png"
fig.savefig(result, dpi=160)
print(result)
