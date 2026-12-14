"""Verify the embedded KY123 matches its source and starts clear of walls."""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET

from build_combined import COMBINED, OUT, SOURCE_MODEL, SPAWN, rotate, pose


def normalized(node):
    return (node.tag, tuple(sorted(node.attrib.items())),
            (node.text or "").strip(),
            tuple(normalized(child) for child in node))


source = ET.parse(SOURCE_MODEL).getroot().find("model")
world = ET.parse(COMBINED).getroot().find("world")
chair = world.find("model[@name='mysella_ky123']")
assert source is not None and chair is not None
chair.remove(chair.find("pose"))
base = chair.find("link[@name='base_link']")
for visual in list(base.findall("visual")):
    if visual.get("name", "").startswith("inspection_cog") or visual.get("name") == "inspection_total_cog":
        base.remove(visual)
assert normalized(source) == normalized(chair), "Embedded model differs from source KY123"

report = json.loads((OUT / "ky123_in_tower2.json").read_text())
assert report["link_count"] == len(source.findall("link"))
assert report["joint_count"] == len(source.findall("joint"))
assert report["control_topic"] == "/wheelchair/cmd_vel"
assert report["lidar_topic"] == "/wheelchair/scan"

walls = world.find("model[@name='tower2_walls_and_columns']")
wall_bounds = []
for collision in walls.findall("./link/collision"):
    x, y, _, _, _, _ = pose(collision.findtext("pose"))
    sx, sy, _ = (float(v) for v in collision.findtext("geometry/box/size").split())
    wall_bounds.append((x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2))

# Each wheelchair collision is enclosed in a circle. This deliberately
# overestimates its footprint when checking that the spawn is clear.
min_clearance = math.inf
for link in source.findall("link"):
    lp = pose(link.findtext("pose"))
    for collision in link.findall("collision"):
        cp = pose(collision.findtext("pose"))
        offset = rotate(cp[:3], lp[3:])
        cx = SPAWN[0] + lp[0] + offset[0]
        cy = SPAWN[1] + lp[1] + offset[1]
        geometry = collision.find("geometry")
        if geometry.find("box") is not None:
            size = [float(v) for v in geometry.findtext("box/size").split()]
            radius = math.hypot(size[0], size[1]) / 2
        elif geometry.find("cylinder") is not None:
            radius = math.hypot(
                float(geometry.findtext("cylinder/radius")),
                float(geometry.findtext("cylinder/length")) / 2,
            )
        elif geometry.find("sphere") is not None:
            radius = float(geometry.findtext("sphere/radius"))
        else:
            raise ValueError(f"Unexpected collision shape: {collision.get('name')}")
        for left, bottom, right, top in wall_bounds:
            dx = max(left - cx, 0.0, cx - right)
            dy = max(bottom - cy, 0.0, cy - top)
            clearance = math.hypot(dx, dy) - radius
            min_clearance = min(min_clearance, clearance)
assert min_clearance > 0.0, f"Spawn intersects a wall: {min_clearance:.3f} m"

print("Embedded KY123 links, joints, masses, collisions and plugin match source")
print(f"Conservative spawn clearance to walls: {min_clearance:.3f} m")
