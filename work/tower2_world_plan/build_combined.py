"""Embed the current dynamic KY123 and a visual CoG marker in Tower 2."""

from __future__ import annotations

import copy
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from build_world import OUT, VERSION, build


SOURCE_MODEL = (
    Path(__file__).resolve().parents[2]
    / "WheelChairSimul/wheelchair_simul/models/mysella_ky123/model.sdf"
)
SPAWN = (19.8, 9.0, 0.01, 0.0, 0.0, 0.0)
COMBINED = OUT / "world_with_ky123.sdf"


def pose(element):
    values = [float(value) for value in (element or "0 0 0 0 0 0").split()]
    return tuple((values + [0.0] * 6)[:6])


def rotate(vector, angles):
    x, y, z = vector
    roll, pitch, yaw = angles
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    y, z = cr * y - sr * z, sr * y + cr * z
    x, z = cp * x + sp * z, -sp * x + cp * z
    return cy * x - sy * y, sy * x + cy * y, z


def total_cog(model):
    total_mass = 0.0
    moments = [0.0, 0.0, 0.0]
    for link in model.findall("link"):
        mass = float(link.findtext("inertial/mass"))
        link_pose = pose(link.findtext("pose"))
        inertia_pose = pose(link.findtext("inertial/pose"))
        offset = rotate(inertia_pose[:3], link_pose[3:])
        center = [link_pose[i] + offset[i] for i in range(3)]
        total_mass += mass
        for i in range(3):
            moments[i] += mass * center[i]
    return total_mass, tuple(moment / total_mass for moment in moments)


def marker(base_link, name, center, geometry, rotation=(0.0, 0.0, 0.0)):
    visual = ET.SubElement(base_link, "visual", name=name)
    ET.SubElement(visual, "pose").text = " ".join(
        f"{number:.8f}" for number in (*center, *rotation)
    )
    ET.SubElement(visual, "cast_shadows").text = "false"
    shape = ET.SubElement(visual, "geometry")
    if geometry == "sphere":
        ET.SubElement(ET.SubElement(shape, "sphere"), "radius").text = "0.025"
    else:
        cylinder = ET.SubElement(shape, "cylinder")
        ET.SubElement(cylinder, "radius").text = "0.003"
        ET.SubElement(cylinder, "length").text = "0.105"
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = "1 0.58 0.04 1"
    ET.SubElement(material, "diffuse").text = "1 0.58 0.04 1"


def main():
    build()
    world_tree = ET.parse(OUT / "world.sdf")
    world = world_tree.getroot().find("world")
    if world is None:
        raise ValueError("Tower 2 world not found")
    world.set("name", f"tower2_floor2_{VERSION}_with_ky123")
    control = world.find("gui/plugin[@name='World control']")
    if control is not None:
        control.find("service").text = f"/world/tower2_floor2_{VERSION}_with_ky123/control"
        control.find("stats_topic").text = f"/world/tower2_floor2_{VERSION}_with_ky123/stats"

    source_tree = ET.parse(SOURCE_MODEL)
    source_model = source_tree.getroot().find("model")
    if source_model is None or source_model.get("name") != "mysella_ky123":
        raise ValueError("Current KY123 source model not found")
    model = copy.deepcopy(source_model)
    if model.find("pose") is not None:
        raise ValueError("Source model unexpectedly has a model-level pose")
    model_pose = ET.Element("pose")
    model_pose.text = " ".join(str(value) for value in SPAWN)
    model.insert(0, model_pose)

    mass, cog = total_cog(model)
    base = model.find("link[@name='base_link']")
    if base is None:
        raise ValueError("KY123 base_link not found")
    marker(base, "inspection_total_cog", cog, "sphere")
    marker(base, "inspection_cog_x", cog, "cylinder", (0, math.pi / 2, 0))
    marker(base, "inspection_cog_y", cog, "cylinder", (math.pi / 2, 0, 0))
    marker(base, "inspection_cog_z", cog, "cylinder")
    world.append(model)

    view = world.find("gui/plugin[@name='3D View']")
    if view is not None:
        view.find("camera_pose").text = "16.5 9 4 0 0.8 0"
    ET.indent(world_tree, space="  ")
    world_tree.write(COMBINED, encoding="utf-8", xml_declaration=True)

    report = {
        "world": world.get("name"),
        "source_model": str(SOURCE_MODEL.relative_to(Path(__file__).resolve().parents[2])),
        "model_name": model.get("name"),
        "spawn_pose_xyz_rpy_m_rad": SPAWN,
        "model_mass_kg": mass,
        "cog_model_xyz_m": cog,
        "cog_world_xyz_m": tuple(SPAWN[i] + cog[i] for i in range(3)),
        "link_count": len(model.findall("link")),
        "joint_count": len(model.findall("joint")),
        "joint_names": [joint.get("name") for joint in model.findall("joint")],
        "control_topic": model.findtext("plugin/topic"),
        "lidar_topic": model.findtext(".//sensor[@name='front_lidar']/topic"),
        "cog_marker": "visual only; no added collision, mass, link, or joint",
    }
    (OUT / "ky123_in_tower2.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False) + "\n"
    )
    print(f"Wrote {COMBINED}")
    print(f"KY123: {mass:.3f} kg; {report['link_count']} links; "
          f"{report['joint_count']} joints")
    print("CoG model frame: " + ", ".join(f"{value:.4f}" for value in cog) + " m")


if __name__ == "__main__":
    main()
