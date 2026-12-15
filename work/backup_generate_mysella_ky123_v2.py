#!/usr/bin/env python3
"""Build a mass-partitioned, photo-based KY123 Gazebo model.

Axes: X forward, Y left, Z up.  Dimensions are in metres.  Component masses
are provisional; the empty wheelchair (without the removable lidar) is 33.7 kg.
"""

from pathlib import Path
import math
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent / "wheelchair_simul" / "models"
SOURCE = ROOT / "onemed_an45" / "model.sdf"
TARGET = ROOT / "mysella_ky123" / "model.sdf"

tree = ET.parse(SOURCE)
model = tree.getroot().find("model")
model.set("name", "mysella_ky123")
base = model.find("link[@name='base_link']")
lidar = model.find("link[@name='lidar_link']")

# Keep the source model's joints and DiffDrive interface, but replace its
# surrogate inertia with separate chassis, battery and motor masses.
base_inertial = base.find("inertial")
base_inertial.find("pose").text = "-0.01 0 0.45 0 0 0"
base_inertial.find("mass").text = "15.5"
for key, value in {"ixx": .8686, "iyy": 1.3725, "izz": 1.1496,
                   "ixy": 0, "ixz": 0, "iyz": 0}.items():
    base_inertial.find(f"inertia/{key}").text = str(value)

for child in list(base):
    if child.tag == "visual":
        base.remove(child)

COLORS = {
    "bronze": "0.43 0.34 0.20 1",
    "bronze_light": "0.55 0.43 0.27 1",
    "black": "0.045 0.050 0.055 1",
    "rubber": "0.025 0.028 0.030 1",
    "blue": "0.025 0.22 0.63 1",
    "blue_dark": "0.012 0.12 0.38 1",
    "silver": "0.55 0.57 0.58 1",
    "battery": "0.075 0.085 0.10 1",
    "button": "0.18 0.58 0.88 1",
}


def visual(parent, name, pose, geometry, color):
    item = ET.SubElement(parent, "visual", name=name)
    ET.SubElement(item, "pose").text = " ".join(f"{n:.5f}" for n in pose)
    geom = ET.SubElement(item, "geometry")
    shape = ET.SubElement(geom, geometry[0])
    if geometry[0] == "box":
        ET.SubElement(shape, "size").text = " ".join(str(n) for n in geometry[1])
    elif geometry[0] == "cylinder":
        ET.SubElement(shape, "radius").text = str(geometry[1])
        ET.SubElement(shape, "length").text = str(geometry[2])
    elif geometry[0] == "sphere":
        ET.SubElement(shape, "radius").text = str(geometry[1])
    material = ET.SubElement(item, "material")
    ET.SubElement(material, "diffuse").text = COLORS[color]
    ET.SubElement(material, "ambient").text = COLORS[color]


def box(name, x, y, z, sx, sy, sz, color):
    visual(base, name, (x, y, z, 0, 0, 0), ("box", (sx, sy, sz)), color)


def beam(name, a, b, width, color):
    dx, dy, dz = (b[i] - a[i] for i in range(3))
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    # Cylinders follow the beam direction, softening the square prototype frame.
    roll = math.atan2(-dy, dz)
    pitch = math.asin(dx / length)
    center = tuple((a[i] + b[i]) / 2 for i in range(3))
    visual(base, name, (*center, roll, pitch, 0), ("cylinder", width / 2, length), color)


def set_inertial(link, mass, size):
    inertial = link.find("inertial")
    if inertial is None:
        inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "mass").text = str(mass)
    sx, sy, sz = size
    inertia = ET.SubElement(inertial, "inertia")
    for key, val in {"ixx": mass * (sy**2 + sz**2) / 12,
                     "iyy": mass * (sx**2 + sz**2) / 12,
                     "izz": mass * (sx**2 + sy**2) / 12,
                     "ixy": 0, "ixz": 0, "iyz": 0}.items():
        ET.SubElement(inertia, key).text = f"{val:.8g}"


def rigid_component(name, pose, mass, size, color):
    link = ET.SubElement(model, "link", name=name)
    ET.SubElement(link, "pose").text = " ".join(str(v) for v in (*pose, 0, 0, 0))
    set_inertial(link, mass, size)
    collision = ET.SubElement(link, "collision", name=f"{name}_collision")
    geom = ET.SubElement(collision, "geometry")
    ET.SubElement(ET.SubElement(geom, "box"), "size").text = " ".join(str(v) for v in size)
    visual(link, f"{name}_body", (0, 0, 0, 0, 0, 0), ("box", size), color)
    joint = ET.SubElement(model, "joint", name=f"{name}_fixed_joint", type="fixed")
    ET.SubElement(joint, "parent").text = "base_link"
    ET.SubElement(joint, "child").text = name
    return link


# Open tubular frame; X is forward, Y is the seated person's left.
for side, y in (("left", .225), ("right", -.225)):
    beam(f"{side}_lower_rail", (-.39, y, .24), (.38, y, .24), .025, "bronze")
    beam(f"{side}_front_upright", (.30, y, .22), (.30, y, .68), .027, "bronze_light")
    beam(f"{side}_rear_upright", (-.34, y, .26), (-.34, y, .91), .026, "bronze_light")
    beam(f"{side}_seat_rail", (-.33, y, .47), (.29, y, .47), .024, "bronze")
    beam(f"{side}_arm_support", (.13, y, .50), (.17, y, .73), .022, "bronze")
    beam(f"{side}_arm_rail", (-.31, y, .73), (.20, y, .73), .024, "bronze_light")
    box(f"{side}_arm_pad", -.04, y, .755, .43, .066, .032, "black")
    beam(f"{side}_foot_support", (.29, y, .24), (.44, y, .12), .022, "bronze")
    beam(f"{side}_rear_handle", (-.34, y, .89), (-.42, y, .91), .025, "bronze_light")
    box(f"{side}_handle_grip", -.43, y, .91, .08, .036, .036, "black")
    box(f"{side}_fender", -.29, y * 1.31, .287, .27, .055, .023, "black")

# Folding braces and broad seat/back textile seen in the photos.
beam("front_crossbar", (.27, -.225, .24), (.27, .225, .24), .025, "bronze")
beam("rear_crossbar", (-.35, -.225, .27), (-.35, .225, .27), .025, "bronze")
beam("brace_a", (-.26, -.21, .23), (.25, .21, .43), .018, "black")
beam("brace_b", (-.26, .21, .23), (.25, -.21, .43), .018, "black")
box("seat_black_border", -.03, 0, .485, .48, .48, .014, "black")
box("seat_blue_fabric", -.035, 0, .496, .41, .42, .005, "blue")
box("back_black_fabric", -.337, 0, .71, .018, .46, .41, "black")
box("back_blue_front", -.318, 0, .72, .006, .37, .30, "blue")
box("back_blue_upper_panel", -.314, 0, .835, .007, .30, .055, "blue_dark")
box("rear_storage_pocket", -.359, 0, .69, .015, .30, .18, "black")

# A low rear battery cassette (nominal box 19 x 23 x 10 cm) and two geared
# motors are independent rigid links so their locations contribute to CoG.
battery = rigid_component("battery_pack", (-.37, 0, .25), 7.2,
                          (.10, .23, .19), "battery")
visual(battery, "battery_lid", (0, 0, .098, 0, 0, 0),
       ("box", (.105, .235, .012)), "black")
for side, y in (("left", .19), ("right", -.19)):
    motor = rigid_component(f"{side}_motor", (-.25, y, .20), 4.0,
                            (.15, .09, .11), "silver")
    motor.remove(motor.find(f"visual[@name='{side}_motor_body']"))
    visual(motor, "motor_cylindrical_body", (0, 0, 0, math.pi/2, 0, 0),
           ("cylinder", .052, .105), "silver")
    visual(motor, "motor_gearbox", (-.058, 0, 0, 0, 0, 0),
           ("box", (.055, .105, .105)), "silver")
    visual(motor, "motor_brake_cap", (.058, 0, 0, math.pi/2, 0, 0),
           ("cylinder", .049, .025), "black")

# The photographed chair has two separate removable footplates.
for side, y in (("left", .115), ("right", -.115)):
    box(f"{side}_footplate", .43, y, .09, .17, .17, .018, "black")
    box(f"{side}_footplate_lip", .515, y, .108, .012, .17, .025, "rubber")

# Joystick on the seated person's right, as photographed.
beam("joystick_arm", (.12, -.25, .73), (.275, -.31, .77), .022, "black")
box("joystick_console", .285, -.31, .78, .13, .11, .055, "black")
for index, y in enumerate((-.34, -.31, -.28)):
    visual(base, f"joystick_button_{index}", (.31, y, .811, 0, 0, 0), ("cylinder", .010, .003), "button")
visual(base, "joystick_stem", (.25, -.31, .84, 0, 0, 0), ("cylinder", .011, .075), "black")
visual(base, "joystick_knob", (.25, -.31, .89, 0, 0, 0), ("sphere", .027), "black")

# Removable LiDAR support crosses inward from the user's right armrest.
# The optical frame is centred in front of the user, 675 mm above the floor.
beam("lidar_right_clamp", (.19, -.225, .69), (.26, -.225, .69), .03, "black")
beam("lidar_cross_arm", (.26, -.225, .69), (.39, 0, .69), .022, "black")
visual(base, "lidar_mounting_plate", (.39, 0, .661, 0, 0, 0),
       ("cylinder", .047, .008), "black")
lidar.find("pose").text = "0.39 0 0.675 0 0 0"
lidar.find("inertial/mass").text = "0.2"
lidar.find("inertial/inertia/ixx").text = "0.00018"
lidar.find("inertial/inertia/iyy").text = "0.00018"
lidar.find("inertial/inertia/izz").text = "0.00020"

# Rear centres at X=-0.25, Z=0.16; caster centres at X=+0.25, Z=0.10.
# Thus the wheel-centre separation is 0.50 m and the height difference 0.06 m.
for side, sign in (("left", 1), ("right", -1)):
    wheel = model.find(f"link[@name='{side}_drive_wheel']")
    wheel.find("pose").text = f"-0.25 {sign * .295} 0.16 0 0 0"
    wheel.find("inertial/mass").text = "1.0"
    for key, val in {"ixx": .00665, "iyy": .0128, "izz": .00665}.items():
        wheel.find(f"inertial/inertia/{key}").text = str(val)
    for radius in wheel.findall("collision/geometry/cylinder/radius") + wheel.findall("visual[@name='tire']/geometry/cylinder/radius"):
        radius.text = "0.16"
    wheel.find("visual[@name='tire']/material/diffuse").text = COLORS["rubber"]
    for old in wheel.findall("visual[@name='hub']"):
        wheel.remove(old)
    visual(wheel, "silver_rim", (0, sign * .033, 0, math.pi / 2, 0, 0), ("cylinder", .103, .006), "silver")
    visual(wheel, "black_spoke_face", (0, sign * .038, 0, math.pi / 2, 0, 0), ("cylinder", .082, .007), "black")
    visual(wheel, "center_hub", (0, sign * .043, 0, math.pi / 2, 0, 0), ("cylinder", .035, .01), "silver")
    for spoke in range(3):
        angle = spoke * 2 * math.pi / 3
        visual(wheel, f"silver_spoke_{spoke}",
               (.045 * math.cos(angle), sign * .043, .045 * math.sin(angle),
                0, -angle, 0), ("box", (.085, .008, .018)), "silver")

# Visible caster hubs and fork legs, while the original swivel/roll joints
# and their simple contact cylinders remain the physics geometry.
for side, sign in (("left", 1), ("right", -1)):
    fork = model.find(f"link[@name='{side}_caster_fork']")
    fork.find("pose").text = f"0.28 {sign * .23} 0.18 0 0 0"
    fork.find("inertial/mass").text = "0.15"
    visual(fork, "fork_leg", (-.030, 0, -.055, 0, 0, 0),
           ("box", (.020, .020, .105)), "bronze")
    caster = model.find(f"link[@name='{side}_front_caster_wheel']")
    caster.find("pose").text = f"0.25 {sign * .23} 0.10 0 0 0"
    caster.find("inertial/mass").text = "0.35"
    for key, val in {"ixx": .000922, "iyy": .00175, "izz": .000922}.items():
        caster.find(f"inertial/inertia/{key}").text = str(val)
    for radius in caster.findall("collision/geometry/cylinder/radius") + caster.findall("visual[@name='caster_tire']/geometry/cylinder/radius"):
        radius.text = "0.10"
    visual(caster, "caster_hub", (0, sign * .025, 0, math.pi / 2, 0, 0),
           ("cylinder", .048, .006), "black")

model.find("plugin[@name='gz::sim::systems::DiffDrive']/wheel_radius").text = "0.16"
model.find("plugin[@name='gz::sim::systems::DiffDrive']/wheel_separation").text = "0.59"

TARGET.parent.mkdir(parents=True, exist_ok=True)
ET.indent(tree, space="  ")
tree.write(TARGET, encoding="unicode", xml_declaration=True)
(TARGET.parent / "model.config").write_text(
    '<?xml version="1.0"?>\n<model>\n  <name>Mysella KY123 wheelchair</name>\n'
    '  <version>0.2.0</version>\n  <sdf version="1.10">model.sdf</sdf>\n'
    '  <description>Photo-based KY123 with separated battery, motors and wheel inertias.</description>\n'
    '</model>\n'
)
print(TARGET)
