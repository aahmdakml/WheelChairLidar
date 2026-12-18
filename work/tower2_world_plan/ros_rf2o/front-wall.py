#!/usr/bin/env python3
"""Add a near front wall to a copy of the standard KY123 trial world."""
import argparse
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from tempfile import NamedTemporaryFile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("world", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    tree = ET.parse(args.world)
    world = tree.getroot().find("world")
    x, y, _, _, _, heading = map(
        float, world.findtext("model[@name='mysella_ky123']/pose").split()
    )
    # At maximum travel the LiDAR still has about 1.1 m of forward clearance.
    distance = 3.5
    wall = ET.SubElement(world, "model", name="rf2o_front_wall")
    ET.SubElement(wall, "static").text = "true"
    ET.SubElement(wall, "pose").text = (
        f"{x + distance * math.cos(heading)} {y + distance * math.sin(heading)} "
        f"1 0 0 {heading}"
    )
    link = ET.SubElement(wall, "link", name="wall")
    for kind in ("collision", "visual"):
        shape = ET.SubElement(link, kind, name=f"wall_{kind}")
        box = ET.SubElement(ET.SubElement(shape, "geometry"), "box")
        ET.SubElement(box, "size").text = "0.10 3.20 2.00"
    ET.indent(tree, space="  ")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=args.output.parent, delete_on_close=False) as temp:
        tree.write(temp, encoding="utf-8", xml_declaration=True)
        temp.flush()
        Path(temp.name).replace(args.output)


if __name__ == "__main__":
    main()
