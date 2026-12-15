"""Render orthographic previews from the active Gazebo SDF visuals."""

from pathlib import Path
import math
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
SOURCE = PROJECT_ROOT / "WheelChairSimul/wheelchair_simul/models/mysella_ky123/model.sdf"
OUTPUT = PROJECT_ROOT / "outputs/ky123_gazebo_model_preview.png"


def pose(node):
    return np.array([float(x) for x in (node.text if node is not None else "0 0 0 0 0 0").split()[:6]])


def transform(p):
    x, y, z, roll, pitch, yaw = p
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    out = np.eye(4)
    out[:3, :3] = rz @ ry @ rx
    out[:3, 3] = [x, y, z]
    return out


def faces_for(geom):
    box = geom.find("box")
    if box is not None:
        sx, sy, sz = map(float, box.findtext("size").split())
        v = np.array([[x*sx/2, y*sy/2, z*sz/2] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
        return [v[list(ix)] for ix in ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3))]
    cylinder = geom.find("cylinder")
    if cylinder is not None:
        r, h = float(cylinder.findtext("radius")), float(cylinder.findtext("length"))
        n = 16
        a = np.linspace(0, 2*math.pi, n, endpoint=False)
        lo = np.array([[r*math.cos(t), r*math.sin(t), -h/2] for t in a])
        hi = lo.copy(); hi[:, 2] = h/2
        return [lo, hi] + [np.array([lo[i], lo[(i+1)%n], hi[(i+1)%n], hi[i]]) for i in range(n)]
    sphere = geom.find("sphere")
    if sphere is not None:
        r = float(sphere.findtext("radius"))
        n = 12
        faces = []
        for i in range(6):
            p0, p1 = -math.pi/2 + i*math.pi/6, -math.pi/2 + (i+1)*math.pi/6
            for j in range(n):
                a0, a1 = 2*math.pi*j/n, 2*math.pi*(j+1)/n
                faces.append(np.array([[r*math.cos(p)*math.cos(a), r*math.cos(p)*math.sin(a), r*math.sin(p)] for p,a in ((p0,a0),(p0,a1),(p1,a1),(p1,a0))]))
        return faces
    return []


root = ET.parse(SOURCE).getroot().find("model")
items = []
for link in root.findall("link"):
    t_link = transform(pose(link.find("pose")))
    for visual in link.findall("visual"):
        geometry = visual.find("geometry")
        if geometry is None:
            continue
        t = t_link @ transform(pose(visual.find("pose")))
        diffuse = visual.findtext("material/diffuse", "0.4 0.4 0.4 1")
        color = tuple(float(v) for v in diffuse.split()[:3])
        faces = []
        for f in faces_for(geometry):
            h = np.c_[f, np.ones(len(f))]
            faces.append((t @ h.T).T[:, :3])
        if faces:
            items.append((faces, color))

fig = plt.figure(figsize=(15, 6.5), dpi=160, facecolor="white")
for idx, (title, elev, azim) in enumerate((("Depan kanan", 22, 50), ("Samping kanan", 12, 90), ("Belakang kanan", 22, 130)), 1):
    ax = fig.add_subplot(1, 3, idx, projection="3d", proj_type="ortho")
    ax.computed_zorder = False
    for faces, color in items:
        ax.add_collection3d(Poly3DCollection(faces, facecolors=color, edgecolors=(.07,.07,.07,.28), linewidths=.10))
    ax.set(xlim=(-.58,.58), ylim=(-.38,.38), zlim=(0,1.03))
    ax.set_box_aspect((1.16,.76,1.03))
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()
    ax.set_title(title, y=.94, fontsize=13)
fig.suptitle("Mysella KY123 · pratinjau geometri SDF", fontsize=17, y=.99)
fig.tight_layout(rect=(0,0,1,.96))
fig.savefig(OUTPUT, bbox_inches="tight", facecolor="white")
print(OUTPUT)
