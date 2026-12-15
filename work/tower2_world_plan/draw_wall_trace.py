#!/usr/bin/env python3
"""Preliminary, dimensioned wall trace from the Tower 2 floor-plan raster.

This is a review drawing, not a construction drawing or a Gazebo world.
Coordinates are metres, with the southwest grid intersection A/3 at (0, 0).
"""

from pathlib import Path
import os

os.environ.setdefault("MPLCONFIGDIR", "/tmp/mpl-tower2-wall-trace")

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle


OUT = Path(__file__).resolve().parents[2] / "outputs"
OUT.mkdir(parents=True, exist_ok=True)

FIG, AX = plt.subplots(figsize=(18, 10), dpi=160)
FIG.patch.set_facecolor("white")
AX.set_facecolor("white")
WALL = "#202327"
INFER = "#bb6429"
GRID = "#d8dadd"
TEXT = "#202327"


def segment(x1, y1, x2, y2, *, uncertain=False, exterior=False):
    AX.plot((x1, x2), (y1, y2), color=INFER if uncertain else WALL,
            linewidth=3.0 if exterior else 2.0,
            linestyle=(0, (5, 3)) if uncertain else "solid",
            solid_capstyle="projecting", zorder=3)


def vertical_with_gap(x, lo, hi, gap_lo, gap_hi, *, uncertain=False):
    segment(x, lo, x, gap_lo, uncertain=uncertain)
    segment(x, gap_hi, x, hi, uncertain=uncertain)
    AX.plot((x, x), (gap_lo, gap_hi), color="#8b8f93", linewidth=.9,
            linestyle=(0, (2, 2)), zorder=2)


def label(text, x, y, *, size=9, color=TEXT, ha="center"):
    AX.text(x, y, text, ha=ha, va="center", fontsize=size, color=color,
            zorder=4)


def dimension(x1, y1, x2, y2, text, offset=0):
    AX.annotate("", xy=(x1, y1), xytext=(x2, y2),
                arrowprops={"arrowstyle": "|-|", "lw": 1.1, "color": WALL})
    if y1 == y2:
        label(text, (x1 + x2) / 2, y1 + offset, size=9)
    else:
        AX.text(x1 + offset, (y1 + y2) / 2, text,
                rotation=90, ha="center", va="center", fontsize=9, color=TEXT)


# Draw the architectural grid.  The printed dimensions are for grid lines;
# actual wall faces differ by their thickness.
grid_x = [(0.0, "A"), (3.6, "B′"), (7.2, "B"), (10.8, "C"),
          (18.0, "D"), (25.2, "E"), (32.4, "F"), (39.6, "G")]
for gx, name in grid_x:
    AX.plot((gx, gx), (-.55, 18.35), color=GRID, linewidth=.75,
            linestyle=(0, (3, 4)), zorder=0)
    label(name, gx, 19.08, size=8, color="#62676c")
for gy, name in [(0.0, "3"), (10.8, "2"), (17.8, "1")]:
    AX.plot((-.55, 40.15), (gy, gy), color=GRID, linewidth=.75,
            linestyle=(0, (3, 4)), zorder=0)
    label(name, -.95, gy, size=8, color="#62676c")

# Outer boundary.  Openings toward the excluded deck, west terrace and bridge
# are deliberately closed in this indoor-only first pass.
for coords in [(0, 0, 39.6, 0), (0, 17.8, 39.6, 17.8),
               (0, 0, 0, 17.8), (39.6, 0, 39.6, 17.8)]:
    segment(*coords, exterior=True)

# Core / circulation walls that can be followed consistently on the raster.
vertical_with_gap(7.2, 0, 17.8, 7.55, 9.15)
vertical_with_gap(32.4, 0, 17.8, 7.55, 9.15)
segment(0, 10.8, 7.2, 10.8)
segment(0, 14.6, 7.2, 14.6)
segment(2.2, 10.8, 2.2, 14.6)
segment(4.7, 10.8, 4.7, 14.6)
segment(32.4, 10.8, 39.6, 10.8)
segment(32.4, 14.25, 39.6, 14.25)
segment(35.0, 14.25, 35.0, 17.8)
segment(37.25, 14.25, 37.25, 17.8)
segment(32.4, 7.3, 39.6, 7.3)
segment(32.4, 3.0, 39.6, 3.0)
segment(35.1, 3.0, 35.1, 7.3)
segment(37.25, 3.0, 37.25, 7.3)

# Office partitions: the room blocks are visible, but exact internal door
# positions and thin-line interpretation need user review.
for x in (12.6, 27.2):
    vertical_with_gap(x, 10.8, 17.8, 13.45, 14.35, uncertain=True)
    vertical_with_gap(x, 0.0, 7.3, 3.2, 4.1, uncertain=True)
for x1, x2 in ((7.2, 12.6), (27.2, 32.4)):
    for y in (10.8, 14.25, 7.3, 3.0):
        segment(x1, y, x2, y, uncertain=True)
for x in (10.8, 29.0):
    segment(x, 14.25, x, 17.8, uncertain=True)
    segment(x, 0, x, 3.0, uncertain=True)

# Black structural blocks in the source are treated as solid wall masses.
# The nominal 0.70 m footprint is provisional; only their grid alignment is
# being asserted at this review stage.
for y, xs in ((17.8, [0, 7.2, 10.8, 18.0, 25.2, 32.4, 39.6]),
              (10.8, [0, 7.2, 10.8, 18.0, 25.2, 32.4, 39.6]),
              (0.0, [0, 7.2, 10.8, 18.0, 25.2, 32.4, 39.6])):
    for x in xs:
        AX.add_patch(Rectangle((x - .35, y - .35), .7, .7,
                               facecolor=WALL, edgecolor=WALL, zorder=5))

# Zone names are schematic; no desks, chairs, doors or lift mechanisms are
# included in the trace.
label("Tangga / lift kiri", 3.7, 16.2, size=8)
label("Lobi kiri", 3.7, 5.2, size=9)
label("Ruang kerja & pelayanan", 19.8, 15.5, size=9)
label("Koridor utama", 19.8, 9.0, size=9)
label("Ruang kerja & pelayanan", 19.8, 5.3, size=9)
label("Ruang pendukung", 36.0, 12.5, size=8)
label("Tangga / lift kanan", 36.0, 1.65, size=8)

# Grid dimensions and scope notes.
dimension(0, -1.30, 39.6, -1.30, "39,60 m — grid A–G", offset=-.43)
dimension(-1.9, 0, -1.9, 17.8, "17,80 m — grid 1–3", offset=-.45)
label("DECK TIDAK DIMASUKKAN", 19.8, 20.15, size=8, color="#62676c")
label("AREA LUAR KIRI DIABAIKAN", -2.5, 8.6, size=7,
      color="#62676c", ha="right")
label("JEMBATAN DIABAIKAN", 42.0, 8.6, size=7,
      color="#62676c", ha="left")

AX.set_title("TOWER 2 · JEJAK DINDING AWAL", loc="left",
             fontsize=14, fontweight="medium", color=TEXT, pad=17)
AX.text(0, 21.42, "Sketsa tinjauan v1 | satuan meter | seluruh lantai z = 0",
        fontsize=9, color="#62676c", va="center")
legend = [
    Line2D([0], [0], color=WALL, lw=3, label="Batas / dinding utama"),
    Line2D([0], [0], color=INFER, lw=2, ls=(0, (5, 3)),
           label="Partisi atau posisi bukaan masih perkiraan"),
    Line2D([0], [0], color=WALL, marker="s", markersize=8, lw=0,
           label="Kolom hitam → massa dinding solid"),
]
AX.legend(handles=legend, loc="lower left", bbox_to_anchor=(0.02, -.09),
          frameon=False, fontsize=8, ncol=3, handlelength=2.5)
AX.set_xlim(-4.4, 44.0)
AX.set_ylim(-3.0, 22.25)
AX.set_aspect("equal")
AX.axis("off")
FIG.savefig(OUT / "tower2_wall_trace_v1.svg", bbox_inches="tight", pad_inches=.15)
FIG.savefig(OUT / "tower2_wall_trace_v1.png", bbox_inches="tight", pad_inches=.15, dpi=180)
print(OUT / "tower2_wall_trace_v1.png")
