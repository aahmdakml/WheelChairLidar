#!/usr/bin/env python3
"""Build a visual-only Gazebo inspection variant of the current KY123 SDF.

The source model and the normal simulation world are never modified.
"""

from pathlib import Path
import math
import os
import xml.etree.ElementTree as ET


HERE = Path(__file__).resolve().parent
WORKSPACE = HERE.parents[1]
PROJECT = Path(os.environ.get("WHEELCHAIR_SIM_PROJECT", str(WORKSPACE / "WheelChairSimul")))
SOURCE_MODEL = PROJECT / "wheelchair_simul/models/mysella_ky123/model.sdf"
SOURCE_WORLD = PROJECT / "wheelchair_simul/worlds/WheeChair_map.world.sdf"
OUTPUT = WORKSPACE / "outputs/gazebo_inspect"
DEBUG_NAME = "mysella_ky123_inspect"


def xyz(text):
    return tuple(float(value) for value in (text or "0 0 0").split()[:3])


def rpy(text):
    values = [float(value) for value in (text or "0 0 0 0 0 0").split()]
    return tuple((values + [0.0] * 6)[3:6])


def rotated(vector, angles):
    """Apply SDF roll, pitch, yaw to a link-local inertial offset."""
    x, y, z = vector
    roll, pitch, yaw = angles
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    y, z = cr * y - sr * z, sr * y + cr * z
    x, z = cp * x + sp * z, -sp * x + cp * z
    return cy * x - sy * y, sy * x + cy * y, z


def model_cog(model):
    mass_sum = 0.0
    weighted = [0.0, 0.0, 0.0]
    for link in model.findall("link"):
        mass = float(link.findtext("inertial/mass"))
        link_pose = link.findtext("pose")
        offset = rotated(xyz(link.findtext("inertial/pose")), rpy(link_pose))
        position = tuple(a + b for a, b in zip(xyz(link_pose), offset))
        mass_sum += mass
        for index in range(3):
            weighted[index] += mass * position[index]
    return mass_sum, tuple(moment / mass_sum for moment in weighted)


def add_visual(base, name, center, shape, color, rotation=(0.0, 0.0, 0.0)):
    visual = ET.SubElement(base, "visual", name=name)
    ET.SubElement(visual, "pose").text = " ".join(
        f"{value:.8f}" for value in (*center, *rotation)
    )
    ET.SubElement(visual, "cast_shadows").text = "false"
    geometry = ET.SubElement(visual, "geometry")
    if shape == "sphere":
        ET.SubElement(ET.SubElement(geometry, "sphere"), "radius").text = "0.025"
    else:
        cylinder = ET.SubElement(geometry, "cylinder")
        ET.SubElement(cylinder, "radius").text = "0.003"
        ET.SubElement(cylinder, "length").text = "0.105"
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = color
    ET.SubElement(material, "diffuse").text = color


def main():
    model_tree = ET.parse(SOURCE_MODEL)
    model = model_tree.getroot().find("model")
    if model is None or model.get("name") != "mysella_ky123":
        raise ValueError("SDF sumber bukan model mysella_ky123")

    mass, cog = model_cog(model)
    model.set("name", DEBUG_NAME)
    base = model.find("link[@name='base_link']")
    if base is None:
        raise ValueError("base_link tidak ditemukan")

    # These are visuals only: no inertial, collision, link, or joint is added.
    amber = "1 0.58 0.04 1"
    add_visual(base, "inspection_total_cog", cog, "sphere", amber)
    add_visual(base, "inspection_cog_x", cog, "cylinder", amber,
               rotation=(0.0, math.pi / 2, 0.0))
    add_visual(base, "inspection_cog_y", cog, "cylinder", amber,
               rotation=(math.pi / 2, 0.0, 0.0))
    add_visual(base, "inspection_cog_z", cog, "cylinder", amber)

    model_dir = OUTPUT / "models" / DEBUG_NAME
    model_dir.mkdir(parents=True, exist_ok=True)
    ET.indent(model_tree, space="  ")
    model_tree.write(model_dir / "model.sdf", encoding="utf-8", xml_declaration=True)
    (model_dir / "model.config").write_text(
        '<?xml version="1.0"?>\n'
        '<model><name>Mysella KY123 inspection</name><version>1.0.0</version>'
        '<sdf version="1.10">model.sdf</sdf>'
        '<description>KY123 with visual-only total CoG marker.</description></model>\n',
        encoding="utf-8",
    )

    world_tree = ET.parse(SOURCE_WORLD)
    world = world_tree.getroot().find("world")
    if world is None:
        raise ValueError("World sumber tidak ditemukan")
    world.set("name", "koder_map_inspect")
    includes = [include for include in world.findall("include")
                if include.findtext("uri") == "model://mysella_ky123"]
    if len(includes) != 1:
        raise ValueError(f"Perlu tepat satu include KY123, ditemukan {len(includes)}")
    # This generated world is local to this workspace. An absolute path also
    # lets the standalone SDFormat validator resolve the inspection model.
    includes[0].find("uri").text = str(model_dir)
    ET.indent(world_tree, space="  ")
    OUTPUT.mkdir(parents=True, exist_ok=True)
    world_tree.write(OUTPUT / "world.sdf", encoding="utf-8", xml_declaration=True)

    print(f"Massa: {mass:.3f} kg")
    print(f"CoG total: x={cog[0]:.6f}, y={cog[1]:.6f}, z={cog[2]:.6f} m")
    print(f"World inspeksi: {OUTPUT / 'world.sdf'}")


if __name__ == "__main__":
    main()
