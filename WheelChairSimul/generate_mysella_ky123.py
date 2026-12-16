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
base_inertial.find("pose").text = "-0.01 0 0.40 0 0 0"
base_inertial.find("mass").text = "17.7"
# The chassis mass includes the new load-bearing rails. Its shape estimate is
# retained while the inertia scales with the revised chassis mass.
for key, value in {"ixx": .8686 * 17.7 / 15.5,
                   "iyy": 1.3725 * 17.7 / 15.5,
                   "izz": 1.1496 * 17.7 / 15.5,
                   "ixy": 0, "ixz": 0, "iyz": 0}.items():
    base_inertial.find(f"inertia/{key}").text = str(value)

# Height datums use the upper surface of each part, with the wheel contact
# plane as Z=0. The seat collision must agree with the visible seat surface.
base.find("collision[@name='seat_collision']/pose").text = "-0.07 0 0.385 0 0 0"
base.find("collision[@name='seat_collision']/geometry/box/size").text = "0.45 0.45 0.03"
base.find("collision[@name='backrest_collision']/pose").text = "-0.31 0 0.605 0 0 0"
base.find("collision[@name='backrest_collision']/geometry/box/size").text = "0.05 0.45 0.41"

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


def collision_box(name, x, y, z, sx, sy, sz):
    item = ET.SubElement(base, "collision", name=name)
    ET.SubElement(item, "pose").text = f"{x} {y} {z} 0 0 0"
    geometry = ET.SubElement(item, "geometry")
    ET.SubElement(ET.SubElement(geometry, "box"), "size").text = f"{sx} {sy} {sz}"


def beam_pose(a, b):
    dx, dy, dz = (b[i] - a[i] for i in range(3))
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    # Cylinders follow the beam direction, softening the square prototype frame.
    # Gazebo cylinder axes are local +Z. With yaw=0, R_y(pitch) R_x(roll)
    # must map that axis onto the full signed endpoint vector. The former
    # atan2(-dy,dz) / asin(dx/L) pair reversed downward-sloping members.
    roll = -math.asin(dy / length)
    pitch = math.atan2(dx, dz)
    center = tuple((a[i] + b[i]) / 2 for i in range(3))
    return (*center, roll, pitch, 0), length


def beam(name, a, b, width, color, load_bearing=False):
    pose, length = beam_pose(a, b)
    visual(base, name, pose, ("cylinder", width / 2, length), color)
    if load_bearing:
        item = ET.SubElement(base, "collision", name=f"{name}_collision")
        ET.SubElement(item, "pose").text = " ".join(f"{n:.5f}" for n in pose)
        geometry = ET.SubElement(item, "geometry")
        cylinder = ET.SubElement(geometry, "cylinder")
        ET.SubElement(cylinder, "radius").text = str(width / 2)
        ET.SubElement(cylinder, "length").text = str(length)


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


# Open tubular frame; X is forward, Y is the seated person's left. The side
# rails are the primary seat-to-caster / seat-to-motor load paths. The caster
# housing belongs to the fixed chassis; only the fork and wheel swivel/roll.
for side, y in (("left", .225), ("right", -.225)):
    motor_y = .19 if side == "left" else -.19
    beam(f"{side}_rear_upright", (-.34, y, .27), (-.34, y, .86), .026, "bronze_light", True)
    beam(f"{side}_seat_rail", (-.33, y, .375), (.16, y, .375), .027, "bronze", True)
    beam(f"{side}_seat_to_caster_upper", (.16, y, .375), (.25, y, .33), .028, "bronze_light", True)
    beam(f"{side}_seat_to_caster_drop", (.25, y, .33), (.28, y, .28), .028, "bronze_light", True)
    beam(f"{side}_lower_rail", (-.34, y, .27), (.14, y, .24), .028, "bronze", True)
    beam(f"{side}_lower_to_caster", (.14, y, .24), (.28, y, .28), .028, "bronze", True)
    beam(f"{side}_rear_motor_mount", (-.34, y, .27), (-.25, motor_y, .20), .028, "bronze", True)
    box(f"{side}_caster_housing", .28, y, .28, .052, .054, .060, "black")
    collision_box(f"{side}_caster_housing_collision", .28, y, .28, .052, .054, .060)
    beam(f"{side}_arm_support", (.13, y, .375), (.17, y, .61), .022, "bronze")
    beam(f"{side}_arm_rail", (-.31, y, .61), (.20, y, .61), .024, "bronze_light")
    box(f"{side}_arm_pad", -.04, y, .634, .43, .066, .032, "black")
    # The same member runs from the caster housing into the centre of the
    # footplate, instead of ending beside and above it.
    beam(f"{side}_foot_support", (.28, y, .28), (.43, .115 if side == "left" else -.115, .09), .022, "bronze")
    beam(f"{side}_rear_handle", (-.34, y, .86), (-.42, y, .882), .025, "bronze_light")
    box(f"{side}_handle_grip", -.43, y, .882, .08, .036, .036, "black")
    box(f"{side}_fender", -.29, y * 1.31, .287, .27, .055, .023, "black")

# Folding braces and broad seat/back textile seen in the photos.
beam("front_crossbar", (.28, -.225, .28), (.28, .225, .28), .025, "bronze")
beam("rear_crossbar", (-.34, -.225, .27), (-.34, .225, .27), .025, "bronze")
beam("brace_a", (-.34, -.225, .27), (.16, .225, .375), .018, "black")
beam("brace_b", (-.34, .225, .27), (.16, -.225, .375), .018, "black")
box("seat_black_border", -.03, 0, .388, .48, .48, .014, "black")
box("seat_blue_fabric", -.035, 0, .3975, .41, .42, .005, "blue")
box("back_black_fabric", -.337, 0, .61, .018, .46, .41, "black")
box("back_blue_front", -.318, 0, .62, .006, .37, .30, "blue")
box("back_blue_upper_panel", -.314, 0, .735, .007, .30, .055, "blue_dark")
box("rear_storage_pocket", -.359, 0, .59, .015, .30, .18, "black")

# A low rear battery cassette (nominal box 19 x 23 x 10 cm) and two geared
# motors are independent rigid links so their locations contribute to CoG.
battery = rigid_component("battery_pack", (-.37, 0, .25), 8.0,
                          (.10, .23, .19), "battery")
visual(battery, "battery_lid", (0, 0, .098, 0, 0, 0),
       ("box", (.105, .235, .012)), "black")
for side, y in (("left", .19), ("right", -.19)):
    motor = rigid_component(f"{side}_motor", (-.25, y, .20), 2.5,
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
beam("joystick_arm", (.12, -.25, .61), (.275, -.31, .65), .022, "black")
box("joystick_console", .285, -.31, .66, .13, .11, .055, "black")
for index, y in enumerate((-.34, -.31, -.28)):
    visual(base, f"joystick_button_{index}", (.31, y, .691, 0, 0, 0), ("cylinder", .010, .003), "button")
visual(base, "joystick_stem", (.25, -.31, .72, 0, 0, 0), ("cylinder", .011, .075), "black")
visual(base, "joystick_knob", (.25, -.31, .77, 0, 0, 0), ("sphere", .027), "black")

# Removable LiDAR support crosses inward from the user's right armrest.
# The bar is level with the top of the armrest; the optical frame is above it
# at 700 mm from the floor, centred in front of the seated user.
beam("lidar_right_clamp", (.15, -.225, .65), (.26, -.225, .65), .03, "black")
beam("lidar_cross_arm", (.26, -.225, .65), (.39, 0, .65), .022, "black")
visual(base, "lidar_mounting_plate", (.39, 0, .665, 0, 0, 0),
       ("cylinder", .047, .008), "black")
lidar.find("pose").text = "0.39 0 0.70 0 0 0"
lidar.find("inertial/mass").text = "0.2"
lidar.find("inertial/inertia/ixx").text = "0.00018"
lidar.find("inertial/inertia/iyy").text = "0.00018"
lidar.find("inertial/inertia/izz").text = "0.00020"

# RPLIDAR A1M8-R5 simulation profile. Set these on the KY123, not its donor model.
scanner = lidar.find("sensor[@name='front_lidar']")
scanner.find("update_rate").text = "5.5"
horizontal = scanner.find("ray/scan/horizontal")
horizontal.find("samples").text = "1440"
horizontal.find("min_angle").text = str(-math.pi)
horizontal.find("max_angle").text = str(math.pi)
scanner.find("ray/range/min").text = "0.15"
scanner.find("ray/range/max").text = "12.0"


# Three MPU-6050 positions are provisional, clustered below the seat.  Each
# Gazebo sensor has independent noise; the ROS fusion node deliberately ignores
# Gazebo's ideal orientation and uses gyro / accelerometer measurements only.
for index, y in enumerate((-.05, 0.0, .05), start=1):
    sensor = ET.SubElement(base, "sensor", name=f"imu_{index}", type="imu")
    ET.SubElement(sensor, "pose").text = f"-0.07 {y} 0.34 0 0 0"
    ET.SubElement(sensor, "topic").text = f"/wheelchair/imu/{index}"
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(sensor, "update_rate").text = "50"
    imu = ET.SubElement(sensor, "imu")
    for quantity, stddev, bias in (("angular_velocity", .01, .003),
                                   ("linear_acceleration", .10, .05)):
        parent = ET.SubElement(imu, quantity)
        for axis in ("x", "y", "z"):
            noise = ET.SubElement(ET.SubElement(parent, axis), "noise", type="gaussian")
            ET.SubElement(noise, "mean").text = "0"
            ET.SubElement(noise, "stddev").text = str(stddev)
            ET.SubElement(noise, "bias_mean").text = str(bias)
            ET.SubElement(noise, "bias_stddev").text = str(bias / 3)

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
    # A rotating output shaft bridges the visible gap from the geared motor
    # to the drive-wheel hub without rigidly fixing the wheel to the chassis.
    visual(wheel, "drive_axle_shaft", (0, -sign * .035, 0, math.pi / 2, 0, 0),
           ("cylinder", .017, .070), "silver")
    visual(wheel, "silver_rim", (0, sign * .033, 0, math.pi / 2, 0, 0), ("cylinder", .103, .006), "silver")
    visual(wheel, "black_spoke_face", (0, sign * .038, 0, math.pi / 2, 0, 0), ("cylinder", .082, .007), "black")
    visual(wheel, "center_hub", (0, sign * .043, 0, math.pi / 2, 0, 0), ("cylinder", .035, .01), "silver")
    for spoke in range(3):
        angle = spoke * 2 * math.pi / 3
        visual(wheel, f"silver_spoke_{spoke}",
               (.045 * math.cos(angle), sign * .043, .045 * math.sin(angle),
                0, -angle, 0), ("box", (.085, .008, .018)), "silver")

# The swivel bearing sits at the chassis tube junction. A 30 mm longitudinal
# trail places each caster axle behind its swivel axis when X is forward.
# Keep the wheel centre at Z=0.10 so its 200 mm tire rests on the floor.
for side, sign in (("left", 1), ("right", -1)):
    fork = model.find(f"link[@name='{side}_caster_fork']")
    fork.find("pose").text = f"0.28 {sign * .23} 0.28 0 0 0"
    fork.find("inertial/mass").text = "0.15"
    model.find(f"joint[@name='{side}_caster_swivel_joint']/axis/dynamics/damping").text = "0.05"
    for old in list(fork.findall("visual")):
        fork.remove(old)
    # One continuous outer fork leg, plus its short axle stub. The whole
    # assembly swivels together while the tire rolls on its separate joint.
    tip = (-.030, sign * .034, -.18)
    leg_pose, leg_length = beam_pose((0, 0, 0), tip)
    visual(fork, "single_fork_leg", leg_pose,
           ("cylinder", .014, leg_length), "bronze")
    axle_pose, axle_length = beam_pose(tip, (-.030, 0, -.18))
    visual(fork, "caster_axle_stub", axle_pose,
           ("cylinder", .012, axle_length), "silver")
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

wheel_states = ET.SubElement(model, "plugin", {
    "filename": "gz-sim-joint-state-publisher-system",
    "name": "gz::sim::systems::JointStatePublisher",
})
ET.SubElement(wheel_states, "topic").text = "/wheelchair/wheel_states"
ET.SubElement(wheel_states, "update_rate").text = "20"
for side in ("left", "right"):
    ET.SubElement(wheel_states, "joint_name").text = f"{side}_drive_joint"


# Simulator pose for evaluating navigation independently of wheel odometry.
pose_publisher = ET.SubElement(model, "plugin", {
    "filename": "gz-sim-pose-publisher-system",
    "name": "gz::sim::systems::PosePublisher",
})
for key, value in {
    "publish_model_pose": "true",
    "publish_link_pose": "false",
    "use_pose_vector_msg": "true",
    "update_frequency": "20",
}.items():
    ET.SubElement(pose_publisher, key).text = value

TARGET.parent.mkdir(parents=True, exist_ok=True)
ET.indent(tree, space="  ")
tree.write(TARGET, encoding="unicode", xml_declaration=True)
(TARGET.parent / "model.config").write_text(
    '<?xml version="1.0"?>\n<model>\n  <name>Mysella KY123 wheelchair</name>\n'
    '  <version>0.5.0</version>\n  <sdf version="1.10">model.sdf</sdf>\n'
    '  <description>KY123 with 400 mm seat, 650 mm armrests, 900 mm push handles and level LiDAR bar.</description>\n'
    '</model>\n'
)
print(TARGET)
