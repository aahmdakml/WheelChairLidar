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
SERVICE = "#1f6179"
GRID = "#d8dadd"
TEXT = "#202327"


def segment(x1, y1, x2, y2, *, uncertain=False, exterior=False, service=False):
    AX.plot((x1, x2), (y1, y2), color=SERVICE if service else (INFER if uncertain else WALL),
            linewidth=3.0 if exterior else 2.0,
            linestyle=(0, (5, 3)) if uncertain else "solid",
            solid_capstyle="projecting", zorder=3)


def vertical_with_gap(x, lo, hi, gap_lo, gap_hi, *, uncertain=False, service=False):
    segment(x, lo, x, gap_lo, uncertain=uncertain, service=service)
    segment(x, gap_hi, x, hi, uncertain=uncertain, service=service)
    AX.plot((x, x), (gap_lo, gap_hi), color="#8b8f93", linewidth=.9,
            linestyle=(0, (2, 2)), zorder=2)


def horizontal_with_gaps(y, lo, hi, gaps, *, service=False):
    cursor = lo
    for gap_lo, gap_hi in gaps:
        segment(cursor, y, gap_lo, y, service=service)
        AX.plot((gap_lo, gap_hi), (y, y), color="#8b8f93", linewidth=.9,
                linestyle=(0, (2, 2)), zorder=2)
        cursor = gap_hi
    segment(cursor, y, hi, y, service=service)


def vertical_with_two_gaps(x, lo, hi, gaps):
    cursor = lo
    for gap_lo, gap_hi in gaps:
        segment(x, cursor, x, gap_lo, uncertain=True)
        AX.plot((x, x), (gap_lo, gap_hi), color="#8b8f93", linewidth=.9,
                linestyle=(0, (2, 2)), zorder=2)
        cursor = gap_hi
    segment(x, cursor, x, hi, uncertain=True)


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

# Four Student Service / Pelayanan areas are enclosed by walls as requested.
# The denah is not clear enough to measure the new entrance positions, so
# each corridor-facing wall has a provisional 1.60 m opening.
for x in (12.6, 27.2):
    segment(x, 10.8, x, 17.8, service=True)
    segment(x, 0.0, x, 7.3, service=True)
for y in (10.8, 7.3):
    horizontal_with_gaps(y, 12.6, 27.2,
                         [(15.35, 16.95), (22.25, 23.85)], service=True)
for lo, hi in ((10.8, 17.8), (0.0, 7.3)):
    segment(19.9, lo, 19.9, hi, service=True)

# Kadep / Sekdep rooms flank a short, narrow entry strip on each side.
# This strip connects to the main corridor; doors into each room are shown
# as provisional gaps on its side wall, rather than direct entries from the
# service rooms. Exact door placements still need review.
for x in (10.8, 29.0):
    vertical_with_two_gaps(x, 10.8, 17.8,
                           [(11.75, 12.65), (14.55, 15.45)])
    vertical_with_two_gaps(x, 0.0, 7.3,
                           [(1.35, 2.25), (4.75, 5.65)])
for x1, x2 in ((7.2, 10.8), (29.0, 32.4)):
    for y in (10.8, 14.25, 7.3, 3.0):
        segment(x1, y, x2, y, uncertain=True)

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
label("Pelayanan 1", 16.2, 15.2, size=9)
label("Pelayanan 2", 23.5, 15.2, size=9)
label("Koridor utama", 19.8, 9.0, size=9)
label("Pelayanan 3", 16.2, 4.9, size=9)
label("Pelayanan 4", 23.5, 4.9, size=9)
for x in (11.7, 28.1):
    AX.text(x, 13.0, "jalur masuk", ha="center", va="center",
            rotation=90, fontsize=7, color=INFER, zorder=4)
    AX.text(x, 4.5, "jalur masuk", ha="center", va="center",
            rotation=90, fontsize=7, color=INFER, zorder=4)
for x in (8.95, 30.65):
    label("Kadep", x, 16.3, size=7)
    label("Sekdep", x, 12.7, size=7)
    label("Sekdep", x, 5.2, size=7)
    label("Kadep", x, 1.7, size=7)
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

AX.set_title("TOWER 2 · REVISI JEJAK DINDING", loc="left",
             fontsize=14, fontweight="medium", color=TEXT, pad=17)
AX.text(0, 21.42, "Sketsa tinjauan v2 | satuan meter | seluruh lantai z = 0",
        fontsize=9, color="#62676c", va="center")
legend = [
    Line2D([0], [0], color=WALL, lw=3, label="Batas / dinding utama"),
    Line2D([0], [0], color=SERVICE, lw=2, label="Dinding area pelayanan"),
    Line2D([0], [0], color=INFER, lw=2, ls=(0, (5, 3)),
           label="Akses Kadep / Sekdep (posisi perkiraan)"),
    Line2D([0], [0], color="#8b8f93", lw=1, ls=(0, (2, 2)),
           label="Bukaan tanpa daun pintu"),
    Line2D([0], [0], color=WALL, marker="s", markersize=8, lw=0,
           label="Kolom hitam → massa dinding solid"),
]
AX.legend(handles=legend, loc="lower left", bbox_to_anchor=(0.02, -.09),
          frameon=False, fontsize=8, ncol=3, handlelength=2.5)
AX.set_xlim(-4.4, 44.0)
AX.set_ylim(-3.0, 22.25)
AX.set_aspect("equal")
AX.axis("off")
FIG.savefig(OUT / "tower2_wall_trace_v2.svg", bbox_inches="tight", pad_inches=.15)
FIG.savefig(OUT / "tower2_wall_trace_v2.png", bbox_inches="tight", pad_inches=.15, dpi=180)
print(OUT / "tower2_wall_trace_v2.png")
