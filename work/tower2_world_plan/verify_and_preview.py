"""Check generated SDF geometry and draw its actual collision footprint."""

from __future__ import annotations

from collections import deque
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

os.environ.setdefault("MPLCONFIGDIR", "/tmp/mpl-tower2-world")

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np


VERSION = os.environ.get("TOWER2_WORLD_VERSION", "v2")
OUT = Path(__file__).resolve().parents[2] / "outputs" / f"tower2_world_{VERSION}"
data = json.loads((OUT / "layout.json").read_text())
tree = ET.parse(OUT / "world.sdf")
root = tree.getroot()


def parse_boxes(model_name, tag):
    model = root.find(f".//model[@name='{model_name}']")
    assert model is not None, model_name
    parsed = {}
    for item in model.findall(f"./link/{tag}"):
        name = item.attrib["name"].removesuffix(f"_{tag}")
        pose = tuple(float(n) for n in item.findtext("pose").split())
        size = tuple(float(n) for n in item.findtext("geometry/box/size").split())
        parsed[name] = (pose, size)
    return parsed


collisions = parse_boxes("tower2_walls_and_columns", "collision")
visuals = parse_boxes("tower2_walls_and_columns", "visual")
assert collisions == visuals, "Visual and collision geometry differ"
assert len(collisions) == len(data["walls"]) + len(data["columns"])
assert len(data["columns"]) == 21


def bounds(box):
    pose, size = box
    x, y = pose[:2]
    width, depth = size[:2]
    return x - width / 2, y - depth / 2, x + width / 2, y + depth / 2


rects = [bounds(box) for box in collisions.values()]
wall_by_name = {wall["name"]: wall for wall in data["walls"]}
if VERSION == "v2":
    middle_column = next(column for column in data["columns"]
                         if column["name"] == "column_D_middle")
    south_face = middle_column["y"] - middle_column["depth"] / 2
    for wall in data["walls"]:
        if wall["name"].startswith("service_north_entrances_") or wall["name"] in (
                "office_west_north_front", "office_east_north_front"):
            assert abs(wall["y1"] - wall["thickness"] / 2 - south_face) < 1e-6
            assert abs(wall["y2"] - wall["thickness"] / 2 - south_face) < 1e-6
    column_by_name = {column["name"]: column for column in data["columns"]}
    assert all(abs(column["width"] - 1.0) < 1e-6 and
               abs(column["depth"] - 1.3) < 1e-6
               for column in data["columns"])
    for side, grid, face_sign in (("west", "B", 1), ("east", "F", -1)):
        column = column_by_name[f"column_{grid}_middle"]
        face = column["x"] + face_sign * column["width"] / 2
        core_walls = [wall for wall in data["walls"]
                      if wall["name"].startswith(f"{side}_core_face_")]
        assert len(core_walls) == 2
        for wall in core_walls:
            wall_face = wall["x1"] - wall["thickness"] / 2
            assert abs(wall_face - face) < 1e-6
            assert wall["x1"] == wall["x2"]
    assert not any(name.startswith("column_B_middle_")
                   for name in wall_by_name)
    column_c = column_by_name["column_C_middle"]
    north_cap = wall_by_name["column_C_middle_north_cap"]
    west_return = wall_by_name["column_C_middle_west_return"]
    assert abs(north_cap["y1"] - north_cap["thickness"] / 2 -
               (column_c["y"] + column_c["depth"] / 2)) < 1e-6
    assert abs(west_return["x1"] + west_return["thickness"] / 2 -
               (column_c["x"] - column_c["width"] / 2)) < 1e-6
    c_side_walls = [wall for wall in data["walls"]
                    if wall["name"].startswith("office_west_north_side_")]
    assert len(c_side_walls) == 2
    assert all(abs(wall["x1"] - wall["thickness"] / 2 -
                   (column_c["x"] + column_c["width"] / 2)) < 1e-6
               for wall in c_side_walls)
    openings_by_name = {opening["name"]: opening
                        for opening in data["openings"]}
    for side in ("west", "east"):
        door = openings_by_name[f"{side}_core_face_opening_1"]
        assert abs((door["y1"] + door["y2"]) / 2 - 8.75) < 1e-6
        assert abs(door["width"] - 1.35) < 1e-6
    assert "east_wc_south_1" not in wall_by_name
    for name, x in (("east_wc_male_east", 34.2),
                    ("east_wc_central_divider", 36.0),
                    ("east_wc_female_west", 37.9)):
        wall = wall_by_name[name]
        assert wall["x1"] == wall["x2"] == x
        assert wall["y1"] == 14.75 and wall["y2"] == 17.8
    for name, x in (("east_wc_male_south_opening_1", 32.85),
                    ("east_wc_left_vestibule_front_opening_1", 32.85),
                    ("east_wc_female_south_opening_1", 39.10),
                    ("east_wc_right_vestibule_front_opening_1", 39.10)):
        door = openings_by_name[name]
        assert abs((door["x1"] + door["x2"]) / 2 - x) < 1e-6
        assert abs(door["width"] - 0.70) < 1e-6
for opening in data["openings"]:
    width = opening["width"]
    if VERSION == "v2":
        assert any(abs(width - nominal) < 1e-6 for nominal in (0.70, 1.35))
    else:
        assert width >= 0.9 - 1e-6
    if opening["y1"] == opening["y2"]:
        cx = (opening["x1"] + opening["x2"]) / 2
        cy = opening["y1"]
        probe = (cx - width / 2 + 0.01, cy - 0.05,
                 cx + width / 2 - 0.01, cy + 0.05)
    else:
        cx = opening["x1"]
        cy = (opening["y1"] + opening["y2"]) / 2
        probe = (cx - 0.05, cy - width / 2 + 0.01,
                 cx + 0.05, cy + width / 2 - 0.01)
    for name, box in collisions.items():
        left, bottom, right, top = bounds(box)
        overlap = (probe[0] < right - 1e-6 and probe[2] > left + 1e-6 and
                   probe[1] < top - 1e-6 and probe[3] > bottom + 1e-6)
        assert not overlap, f"Opening {opening['name']} blocked by {name}"
        if VERSION == "v2":
            clearance = (max(left - cx, 0, cx - right)**2 +
                         max(bottom - cy, 0, cy - top)**2)**0.5
            assert clearance >= 0.325 - 1e-6, (
                f"Opening {opening['name']} too narrow at centre near {name}"
            )

# Check whether a wheelchair-width planar disk can move from the main corridor
# through each modeled service entrance and office access route.
step = 0.025 if VERSION == "v2" else 0.05
radius = 0.325 if VERSION == "v2" else 0.30
xs = np.arange(0, 39.6 + step / 2, step)
ys = np.arange(0, 17.8 + step / 2, step)
blocked = np.zeros((len(ys), len(xs)), dtype=bool)
for left, bottom, right, top in rects:
    blocked |= ((xs[None, :] >= left - radius) &
                (xs[None, :] <= right + radius) &
                (ys[:, None] >= bottom - radius) &
                (ys[:, None] <= top + radius))


def cell(x, y):
    return int(round(y / step)), int(round(x / step))


start = cell(19.8, 9.0)
assert not blocked[start]
reached = np.zeros_like(blocked)
reached[start] = True
queue = deque([start])
while queue:
    row, col = queue.popleft()
    for rr, cc in ((row - 1, col), (row + 1, col),
                   (row, col - 1), (row, col + 1)):
        if (0 <= rr < len(ys) and 0 <= cc < len(xs) and
                not blocked[rr, cc] and not reached[rr, cc]):
            reached[rr, cc] = True
            queue.append((rr, cc))

destinations = {
    "Pelayanan 1": (16.2, 15.2), "Pelayanan 2": (23.5, 15.2),
    "Pelayanan 3": (16.2, 4.9), "Pelayanan 4": (23.5, 4.9),
    "Kadep kiri utara": (8.9, 16.3), "Sekdep kiri utara": (8.9, 12.7),
    "Sekdep kiri selatan": (8.9, 5.2), "Kadep kiri selatan": (8.9, 1.7),
    "Kadep kanan utara": (30.65, 16.3), "Sekdep kanan utara": (30.65, 12.7),
    "Sekdep kanan selatan": (30.65, 5.2), "Kadep kanan selatan": (30.65, 1.7),
}
if VERSION == "v2":
    destinations.update({
        "Inti kanan lobi": (36.0, 8.5),
        "Inti kanan sisi kanan": (38.4, 4.5),
        "Ruang panel": (36.5, 10.9),
        "Janitor": (36.5, 13.3),
        "Ruang sisi Janitor": (35.1, 13.3),
        "WC kiri": (33.6, 16.0),
        "WC kanan": (38.4, 16.0),
    })
for name, location in destinations.items():
    assert reached[cell(*location)], f"No {2*radius:.2f} m wide path to {name}"

fig, ax = plt.subplots(figsize=(17, 8), dpi=180)
fig.patch.set_facecolor("white")
ax.set_facecolor("#f7f8f8")
for name, box in collisions.items():
    left, bottom, right, top = bounds(box)
    if name.startswith("column_"):
        color = "#35434a"
    else:
        kind = wall_by_name[name]["kind"]
        color = {"exterior": "#4b5c65", "core": "#75848c",
                 "service": "#447b91", "office": "#a27651",
                 "partition": "#7b888f"}[kind]
    ax.add_patch(Rectangle((left, bottom), right-left, top-bottom,
                           facecolor=color, linewidth=0))
for opening in data["openings"]:
    x = (opening["x1"] + opening["x2"]) / 2
    y = (opening["y1"] + opening["y2"]) / 2
    ax.scatter([x], [y], s=11, c="#36a789", zorder=5)
for name, (x, y) in destinations.items():
    if "Pelayanan" in name:
        ax.text(x, y, name, ha="center", va="center", fontsize=8,
                color="#203039")
ax.text(19.8, 9.0, "Koridor utama", ha="center", va="center",
        fontsize=9, color="#203039")
ax.text(3.6, 6.0, "Lobi kiri", ha="center", fontsize=8, color="#203039")
ax.text(36.0, 9.0, "Area inti kanan", ha="center", fontsize=8,
        color="#203039")
if VERSION == "v2":
    for label, x, y in (
        ("Tangga kiri", 3.6, 16.2),
        ("Lift kiri", 4.6, 12.7),
        ("WC pria", 33.3, 16.2),
        ("WC wanita", 38.7, 16.2),
        ("Janitor", 36.6, 13.3),
        ("Panel", 36.6, 10.9),
        ("Lift kanan", 35.8, 4.5),
        ("Tangga kanan", 36.0, 1.5),
    ):
        ax.text(x, y, label, ha="center", va="center", fontsize=7,
                color="#203039")
ax.set_xlim(-0.6, 40.2)
ax.set_ylim(-0.6, 18.4)
ax.set_aspect("equal")
ax.set_title(f"Tower 2 · World Gazebo {VERSION} · footprint collision", loc="left",
             fontsize=13, pad=10)
ax.set_xlabel("X dari grid A [m]")
ax.set_ylabel("Y dari grid 3 [m]")
ax.grid(color="#d8dcde", linewidth=0.5)
ax.set_axisbelow(True)
fig.tight_layout()
fig.savefig(OUT / "preview_top.png", dpi=180)
plt.close(fig)

print(f"Verified {len(collisions)} collision/visual pairs, "
      f"{len(data['openings'])} clear openings, "
      f"{len(destinations)} reachable destinations at {2*radius:.2f} m width")
print(OUT / "preview_top.png")
