"""Build the approved Tower 2 wall-only Gazebo world and review artifacts."""

from __future__ import annotations

import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

VERSION = os.environ.get("TOWER2_WORLD_VERSION", "v2")
if VERSION == "v1":
    from layout import build_layout
elif VERSION == "v2":
    from layout_v2 import build_layout
else:
    raise ValueError(f"Unknown Tower 2 world version: {VERSION}")


HERE = Path(__file__).resolve().parent
OUT = HERE.parents[1] / "outputs" / f"tower2_world_{VERSION}"
WALL_HEIGHT = 3.0
INTERIOR_THICKNESS = 0.10 if VERSION == "v2" else 0.15
THICKNESS = {"exterior": 0.20, "partition": INTERIOR_THICKNESS,
             "core": INTERIOR_THICKNESS, "service": INTERIOR_THICKNESS,
             "office": INTERIOR_THICKNESS}


def sub(parent, tag, value=None, **attributes):
    node = ET.SubElement(parent, tag, attributes)
    if value is not None:
        node.text = str(value)
    return node


def numbers(*values):
    return " ".join(f"{value:.5f}" for value in values)


def box(link, name, center, size, color):
    """Make coincident render and collision boxes in model coordinates."""
    for tag in ("collision", "visual"):
        item = sub(link, tag, name=f"{name}_{tag}")
        sub(item, "pose", numbers(*center, 0, 0, 0))
        geometry = sub(item, "geometry")
        sub(sub(geometry, "box"), "size", numbers(*size))
        if tag == "visual":
            material = sub(item, "material")
            sub(material, "ambient", numbers(*color, 1))
            sub(material, "diffuse", numbers(*color, 1))


def build():
    walls, openings, columns = build_layout()
    OUT.mkdir(parents=True, exist_ok=True)

    manifest = {
        "name": f"tower2_floor2_{VERSION}",
        "units": "m",
        "origin": "grid A/3; +X east to G, +Y north to 1, +Z up",
        "grid_extent": {"x": 39.6, "y": 17.8},
        "floor_top_z": 0.0,
        "wall_height": WALL_HEIGHT,
        "wall_thickness_by_kind": THICKNESS,
        "excluded": ["north deck", "west exterior terrace", "east bridge"],
        "walls": [{**wall.to_dict(), "thickness": THICKNESS[wall.kind],
                   "height": WALL_HEIGHT} for wall in walls],
        "openings": [opening.to_dict() for opening in openings],
        "columns": columns,
    }
    (OUT / "layout.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n")

    sdf = ET.Element("sdf", version="1.11")
    world = sub(sdf, "world", name=f"tower2_floor2_{VERSION}")
    sub(world, "gravity", "0 0 -9.8")
    physics = sub(world, "physics", name="default_physics", type="ignored")
    sub(physics, "max_step_size", "0.001")
    sub(physics, "real_time_factor", "1.0")
    for filename, name in (
        ("gz-sim-physics-system", "gz::sim::systems::Physics"),
        ("gz-sim-user-commands-system", "gz::sim::systems::UserCommands"),
        ("gz-sim-scene-broadcaster-system", "gz::sim::systems::SceneBroadcaster"),
        ("gz-sim-sensors-system", "gz::sim::systems::Sensors"),
        ("gz-sim-imu-system", "gz::sim::systems::Imu"),
    ):
        plugin = sub(world, "plugin", filename=filename, name=name)
        if "Sensors" in name:
            sub(plugin, "render_engine", "ogre2")

    # Start in a plan view so the full 39.6 m layout is visible on opening.
    gui = sub(world, "gui", fullscreen="false")
    view = sub(gui, "plugin", name="3D View", filename="GzScene3D")
    view_gui = sub(view, "gz-gui")
    sub(view_gui, "title", "3D View")
    sub(view_gui, "property", "0", type="bool", key="showTitleBar")
    sub(view_gui, "property", "docked", type="string", key="state")
    sub(view, "engine", "ogre2")
    sub(view, "scene", "scene")
    sub(view, "ambient_light", "0.7 0.7 0.7")
    sub(view, "background_color", "0.9 0.9 0.9")
    sub(view, "camera_pose", "19.8 8.9 29 0 1.5708 0")
    control = sub(gui, "plugin", name="World control", filename="WorldControl")
    sub(control, "play_pause", "true")
    sub(control, "step", "true")
    sub(control, "start_paused", "true")
    sub(control, "service", f"/world/tower2_floor2_{VERSION}/control")
    sub(control, "stats_topic", f"/world/tower2_floor2_{VERSION}/stats")
    sub(gui, "plugin", name="World stats", filename="WorldStats")
    sub(gui, "plugin", name="Entity tree", filename="EntityTree")

    scene = sub(world, "scene")
    sub(scene, "ambient", "0.7 0.7 0.7 1")
    sub(scene, "background", "0.9 0.9 0.9 1")
    sub(scene, "shadows", "false")

    light = sub(world, "light", name="sun", type="directional")
    sub(light, "pose", "0 0 12 0 0 0")
    sub(light, "diffuse", "0.8 0.8 0.8 1")
    sub(light, "specular", "0.2 0.2 0.2 1")
    sub(light, "direction", "-0.3 -0.4 -0.8")

    floor = sub(world, "model", name="tower2_floor")
    sub(floor, "static", "true")
    floor_link = sub(floor, "link", name="floor_link")
    box(floor_link, "slab", (19.8, 8.9, -0.05),
        (40.4, 18.6, 0.10), (0.76, 0.78, 0.78))

    structure = sub(world, "model", name="tower2_walls_and_columns")
    sub(structure, "static", "true")
    structure_link = sub(structure, "link", name="structure_link")
    for wall in walls:
        horizontal = wall.y1 == wall.y2
        length = abs(wall.x2 - wall.x1) if horizontal else abs(wall.y2 - wall.y1)
        thickness = THICKNESS[wall.kind]
        center = ((wall.x1 + wall.x2) / 2, (wall.y1 + wall.y2) / 2,
                  WALL_HEIGHT / 2)
        size = ((length, thickness, WALL_HEIGHT) if horizontal else
                (thickness, length, WALL_HEIGHT))
        color = (0.66, 0.70, 0.73) if wall.kind == "exterior" else (0.82, 0.85, 0.87)
        box(structure_link, wall.name, center, size, color)
    for column in columns:
        box(structure_link, column["name"],
            (column["x"], column["y"], WALL_HEIGHT / 2),
            (column["width"], column["depth"], WALL_HEIGHT),
            (0.39, 0.44, 0.47))

    ET.indent(sdf, space="  ")
    ET.ElementTree(sdf).write(OUT / "world.sdf", encoding="utf-8",
                              xml_declaration=True)
    return manifest


if __name__ == "__main__":
    data = build()
    print(f"Wrote {OUT / 'world.sdf'}")
    print(f"{len(data['walls'])} walls, {len(data['openings'])} openings, "
          f"{len(data['columns'])} columns")
