"""Vector dimension sketch for the user's Mysella KY123 reference photos."""
from pathlib import Path
import math

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Ellipse, Polygon, Rectangle, FancyArrowPatch

OUT = Path("outputs")
OUT.mkdir(exist_ok=True)

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 7,
    "svg.fonttype": "none",
    "pdf.fonttype": 42,
})
fig = plt.figure(figsize=(16.54, 11.69), facecolor="white")
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, 420)
ax.set_ylim(0, 297)
ax.set_aspect("equal")
ax.axis("off")

INK = "#20272c"
MID = "#62727b"
BLUE = "#23668a"
PALE = "#e7edf0"
CUSHION = "#d5e6ed"
HATCH = "#f2f4f5"
DASH = (0, (4, 3))

def line(a, b, color=INK, width=0.8, style="-"):
    ax.plot([a[0], b[0]], [a[1], b[1]], color=color, lw=width,
            ls=style, solid_capstyle="round", zorder=3)

def txt(x, y, value, size=7, ha="left", va="center", color=INK,
        weight="normal", rotation=0):
    ax.text(x, y, value, fontsize=size, ha=ha, va=va, color=color,
            weight=weight, rotation=rotation, zorder=9)

def box(x, y, width, height, edge=INK, fill=None, lw=0.9, style="-"):
    ax.add_patch(Rectangle((x, y), width, height, ec=edge,
                           fc=fill if fill else "none", lw=lw, ls=style, zorder=2))

def poly(points, fill=None, edge=INK, lw=0.8, z=2):
    ax.add_patch(Polygon(points, closed=True, fc=fill if fill else "none",
                         ec=edge, lw=lw, joinstyle="round", zorder=z))

def circ(x, y, radius, edge=INK, fill=None, lw=0.9, style="-"):
    ax.add_patch(Circle((x, y), radius, ec=edge,
                        fc=fill if fill else "none", lw=lw, ls=style, zorder=3))

def hdim(x1, x2, y, from_y1, from_y2, label, size=7):
    line((x1, from_y1), (x1, y + (2 if y > from_y1 else -2)), MID, .45)
    line((x2, from_y2), (x2, y + (2 if y > from_y2 else -2)), MID, .45)
    line((x1, y), (x2, y), MID, .55)
    for x, d in ((x1, 1), (x2, -1)):
        ax.add_patch(FancyArrowPatch((x + 4*d, y), (x, y), arrowstyle="-|>",
                                     mutation_scale=6, lw=.55, color=MID, zorder=5))
    txt((x1+x2)/2, y+3.3, label, size=size, ha="center")

def vdim(y1, y2, x, from_x1, from_x2, label, size=7):
    line((from_x1, y1), (x + (2 if x > from_x1 else -2), y1), MID, .45)
    line((from_x2, y2), (x + (2 if x > from_x2 else -2), y2), MID, .45)
    line((x, y1), (x, y2), MID, .55)
    for y, d in ((y1, 1), (y2, -1)):
        ax.add_patch(FancyArrowPatch((x, y + 4*d), (x, y), arrowstyle="-|>",
                                     mutation_scale=6, lw=.55, color=MID, zorder=5))
    txt(x-3, (y1+y2)/2, label, size=size, ha="center", rotation=90)

def leader(point, label_pos, label, color=MID, size=6.7, align="left"):
    line(point, label_pos, color, .45)
    circ(point[0], point[1], .6, color, color, .4)
    txt(label_pos[0] + (1 if align == "left" else -1), label_pos[1]+1,
        label, size=size, ha=align)

def heading(x, y, letter, title, rule_width):
    txt(x, y, f"{letter}  {title}", 9.4, weight="bold")
    line((x, y-3.5), (x+rule_width, y-3.5), BLUE, .85)

# Open technical sheet. The drawing file has A3 geometry, but the sheet size is not labeled.
box(7, 7, 406, 283, lw=.9)
txt(14, 283, "MYSELLA KY123  |  SKETSA DIMENSI & PENEMPATAN KOMPONEN", 14.2,
    weight="bold")
txt(406, 283, "DIMENSI mm  ·  GEOMETRI SKEMATIS", 7.4, ha="right", color=MID)
line((7, 276), (413, 276), INK, .7)

# Coordinate convention: x forward, y left from occupant, z upward; mm -> sheet mm.
S = 7.5
sx = lambda x: 94 + x/S
sz = lambda z: 139 + z/S

# A — right side elevation.
heading(17, 268, "A", "TAMPAK SAMPING KANAN", 180)
line((22, sz(0)), (166, sz(0)), MID, .55)
for wx, radius in ((-265, 160), (315, 50)):
    circ(sx(wx), sz(radius), radius/S, lw=1.3)
    circ(sx(wx), sz(radius), radius*.6/S, edge=MID, lw=.65)
    circ(sx(wx), sz(radius), radius*.13/S, edge=MID, fill=PALE, lw=.65)
    line((sx(wx)-radius/S-2, sz(radius)),
         (sx(wx)+radius/S+2, sz(radius)), MID, .35, DASH)

# Lower frame, folding brace, back tube, seat, front post, footplate.
for p, q, width in [
    ((-345, 235), (335, 235), 1.2),
    ((-280, 400), (175, 400), 1.2),
    ((-280, 400), (-325, 230), 1.0),
    ((175, 400), (305, 205), 1.0),
    ((-300, 270), (175, 400), 1.0),
    ((-285, 400), (85, 240), 1.0),
    ((-270, 400), (-270, 900), 1.5),
    ((-245, 400), (-245, 860), .7),
    ((-270, 900), (-455, 915), 1.1),
]:
    line((sx(p[0]), sz(p[1])), (sx(q[0]), sz(q[1])), INK, width)
box(sx(-250), sz(395), 400/S, 25/S, fill=CUSHION, lw=.7)
poly([(sx(-260), sz(450)), (sx(-235), sz(450)),
      (sx(-235), sz(860)), (sx(-260), sz(860))], CUSHION, lw=.7)
line((sx(-230), sz(650)), (sx(190), sz(650)), INK, 4.0)
line((sx(175), sz(400)), (sx(175), sz(650)), INK, .9)
box(sx(353), sz(72), 122/S, 18/S, fill=HATCH, lw=1.0)
line((sx(305), sz(205)), (sx(390), sz(90)), INK, 1.2)

# Battery and one visible rear drive motor, below and behind seat.
box(sx(-365), sz(190), 170/S, 155/S, fill=HATCH, lw=.85)
box(sx(-325), sz(210), 92/S, 88/S, fill=PALE, lw=.7)
circ(sx(-265), sz(160), 30/S, edge=MID, fill=PALE, lw=.75)
leader((sx(-290), sz(280)), (30, 183), "AKI")
leader((sx(-265), sz(160)), (53, 151), "MOTOR / HUB")

# Right joystick plate and removable lidar bridge.
box(sx(125), sz(650), 105/S, 18/S, fill=PALE, lw=.9)
line((sx(166), sz(669)), (sx(166), sz(714)), INK, 1.1)
circ(sx(166), sz(722), 10/S, fill=INK)
line((sx(165), sz(650)), (sx(260), sz(675)), BLUE, 1.7)
box(sx(244), sz(660), 31/S, 17/S, edge=BLUE, fill="white", lw=.8)
box(sx(248), sz(676), 23/S, 28/S, fill=PALE, lw=.8)
leader((sx(260), sz(690)), (124, 243), "LiDAR 2D")
leader((sx(167), sz(718)), (110, 252), "JOYSTICK")

# Side dimensions; only explicitly readable reference measures are numbered.
hdim(sx(-475), sx(475), 122, sz(0), sz(0), "950")
vdim(sz(0), sz(400), 171, sx(150), sx(150), "400 TINGGI DUDUKAN")
vdim(sz(0), sz(675), 187, sx(260), sx(260), "675 NOMINAL (TARGET 650–700)")
leader((sx(-265), sz(160)), (29, 211), "RODA UTAMA Ø320")
leader((sx(315), sz(50)), (139, 152), "RODA DEPAN Ø100")

# B — rear elevation: wheels edge-on, motor at each drive wheel.
heading(205, 268, "B", "TAMPAK BELAKANG", 94)
fx = lambda y: 250 + y/S
line((204, sz(0)), (298, sz(0)), MID, .5)
for yside in (-290, 290):
    box(fx(yside)-4, sz(0), 8, 320/S, fill=HATCH, lw=1.15)
    line((fx(yside), sz(160)), (fx(yside), sz(160)), MID, .5)
for yside in (-225, 225):
    line((fx(yside), sz(210)), (fx(yside), sz(650)), INK, 1.25)
    box(fx(yside)-3, sz(638), 6, 4, fill=PALE, lw=.7)
# Seat and backrest widths from user sketch.
box(fx(-225), sz(395), 450/S, 25/S, fill=CUSHION, lw=.9)
box(fx(-200), sz(440), 400/S, 405/S, fill=CUSHION, lw=1.0)
box(fx(-180), sz(460), 360/S, 360/S, edge=BLUE, fill="#edf4f7", lw=.55)
# lower cross brace and central battery.
line((fx(-220), sz(260)), (fx(220), sz(390)), MID, 1.0)
line((fx(220), sz(260)), (fx(-220), sz(390)), MID, 1.0)
box(fx(-125), sz(140), 250/S, 175/S, fill=HATCH, lw=.85)
for yside in (-265, 265):
    box(fx(yside)-7, sz(122), 14, 19, fill=PALE, lw=.8)
    line((fx(yside), sz(160)), (fx(yside)*.55 + fx(0)*.45, sz(160)), INK, .85)
# right arm/joystick on viewer left, lidar centered.
box(fx(-225)-3, sz(650), 6, 3.5, fill=PALE, lw=.7)
box(fx(-265)-4, sz(651), 9, 5, fill=PALE, lw=.75)
line((fx(-265), sz(656)), (fx(-265), sz(700)), INK, 1.1)
circ(fx(-265), sz(707), 8/S, fill=INK)
line((fx(-215), sz(650)), (fx(0), sz(675)), BLUE, 1.65)
box(fx(-15), sz(662), 30/S, 13/S, edge=BLUE, fill="white", lw=.7)
box(fx(-11), sz(676), 22/S, 25/S, fill=PALE, lw=.7)
line((fx(0), sz(675)-10), (fx(0), sz(675)+12), MID, .4, DASH)
hdim(fx(-325), fx(325), 124, sz(0), sz(0), "650 LEBAR KESELURUHAN")
hdim(fx(-225), fx(225), 197, sz(400), sz(400), "450 DUDUKAN")
hdim(fx(-200), fx(200), 257, sz(845), sz(845), "400 SANDARAN")
leader((fx(-110), sz(210)), (207, 155), "AKI")
leader((fx(265), sz(160)), (286, 154), "MOTOR KANAN/KIRI", align="right")

# C — plan view: exact overall envelope and seating rectangle.
heading(17, 117, "C", "TAMPAK ATAS", 174)
tx = lambda x: 94 + x/S
ty = lambda y: 63 + y/S
box(tx(-475), ty(-325), 950/S, 650/S, lw=.9)
for yside in (-295, 295):
    box(tx(-410), ty(yside)-4, 320/S, 8, fill=HATCH, lw=.75)
for yside in (-240, 240):
    box(tx(265), ty(yside)-2.5, 100/S, 5, fill=HATCH, lw=.75)
box(tx(-250), ty(-225), 400/S, 450/S, fill=CUSHION, lw=.8)
box(tx(-275), ty(-200), 20/S, 400/S, fill=PALE, lw=.75)
for yside in (-255, 255):
    box(tx(-210), ty(yside)-3.5, 415/S, 7, fill=PALE, lw=.7)
# footprint of battery and footplate.
box(tx(-375), ty(-135), 160/S, 270/S, edge=MID, lw=.7, style=DASH)
box(tx(355), ty(-210), 120/S, 420/S, fill=HATCH, lw=.8)
# joystick at occupant's right (lower side) and removable bridge.
box(tx(90), ty(-310), 100/S, 70/S, fill=PALE, lw=.75)
circ(tx(135), ty(-275), 10/S, fill=INK)
line((tx(130), ty(-255)), (tx(240), ty(-255)), BLUE, 1.6)
line((tx(240), ty(-255)), (tx(265), ty(0)), BLUE, 1.6)
circ(tx(265), ty(0), 14/S, edge=BLUE, fill="white", lw=.9)
line((tx(-475), ty(0)), (tx(475), ty(0)), MID, .4, DASH)
hdim(tx(-475), tx(475), 12, ty(-325), ty(-325), "950")
hdim(tx(-250), tx(150), 104, ty(225), ty(225), "400 KEDALAMAN DUDUKAN")
vdim(ty(-325), ty(325), 169, tx(475), tx(475), "650 KESELURUHAN")
vdim(ty(-225), ty(225), 181, tx(150), tx(150), "450 DUDUKAN")

# D — axonometric structural schematic, aligned to the projections above.
heading(304, 268, "D", "ISOMETRI STRUKTUR", 102)
def iso(x, y, z):
    return (353 + .074*(x-y), 162 + .028*(x+y) + .085*z)
def iso_line(a, b, color=INK, lw=.9):
    line(iso(*a), iso(*b), color, lw)
def iso_poly(points, fill, edge=INK, lw=.75, z=2):
    poly([iso(*p) for p in points], fill, edge, lw, z)
def disk_xz(x0, y0, z0, radius, fill="white", lw=1):
    pts=[]
    for i in range(49):
        t=2*math.pi*i/48
        pts.append(iso(x0+radius*math.cos(t), y0, z0+radius*math.sin(t)))
    poly(pts, fill, INK, lw, 5)
    circ(*iso(x0,y0,z0), 2.1, MID, PALE, .5)

# Far wheels first, then rear drivetrain and folding structure.
for yside in (290, -290):
    disk_xz(-265, yside, 160, 160, "#f9fafb", 1.0)
    disk_xz(315, yside, 50, 50, "#f9fafb", .9)
for yside in (225, -225):
    for a,b in [((-335,yside,235),(310,yside,235)),
                ((-265,yside,400),(160,yside,400)),
                ((-270,yside,400),(-270,yside,885)),
                ((-220,yside,650),(190,yside,650)),
                ((-285,yside,265),(120,yside,400))]:
        iso_line(a,b,INK,1.1)
for x,z in ((-335,235),(-265,400),(170,400)):
    iso_line((x,-225,z),(x,225,z),INK,.9)
iso_line((-340,-220,240),(175,220,390),MID,.75)
iso_line((-340,220,240),(175,-220,390),MID,.75)
# Battery box in underseat space.
iso_poly([(-360,-145,185),(-190,-145,185),(-190,145,185),(-360,145,185)],
         HATCH,MID,.65,3)
iso_poly([(-360,-145,185),(-360,-145,335),(-360,145,335),(-360,145,185)],
         "#dce3e7",MID,.65,3)
for yside in (-265,265):
    p=iso(-265,yside*.78,160)
    box(p[0]-4,p[1]-3,8,6,fill="#dce3e7",lw=.7)
# Seat and backrest faces, then armrests and footplate.
iso_poly([(-250,-225,420),(150,-225,420),(150,225,420),(-250,225,420)],
         CUSHION,BLUE,.9,6)
iso_poly([(-260,-200,440),(-260,200,440),(-260,200,850),(-260,-200,850)],
         CUSHION,BLUE,.9,6)
for yside in (-255,255):
    iso_line((-205,yside,650),(205,yside,650),INK,3.2)
iso_poly([(350,-210,85),(475,-210,85),(475,210,85),(350,210,85)],
         PALE,INK,.85,6)
for yside in (-225,225):
    iso_line((270,yside,230),(350,yside,85),INK,.85)
# Right joystick and central lidar.
j=iso(125,-270,666)
box(j[0]-4,j[1]-2,8,4,fill=PALE,lw=.8)
iso_line((125,-270,670),(125,-270,712),INK,1.0)
circ(*iso(125,-270,720),1.65,INK,INK,.6)
iso_line((150,-255,650),(265,-255,675),BLUE,1.55)
iso_line((265,-255,675),(265,0,675),BLUE,1.55)
circ(*iso(265,0,695),2.2,INK,PALE,.75)
leader(iso(265,0,695),(385,247),"LiDAR",align="right")

# E — enlarged mount placement, without speculative hardware dimensions.
heading(205, 117, "E", "PENEMPATAN JOYSTICK & LiDAR", 201)
box(207, 18, 198, 88, edge=MID, lw=.5)
txt(216, 98, "TAMPAK ATAS - AREA DEPAN PENGGUNA", 7.5, color=MID)
# relative seating and two armrests
box(228, 40, 103, 43, edge=MID, fill="#f8fafb", lw=.8)
box(228, 38, 88, 4, fill=PALE, lw=.9)
box(228, 83, 88, 4, fill=PALE, lw=.9)
txt(281, 62, "PENGGUNA", 8, ha="center", color=MID)
line((228, 63), (378, 63), MID, .45, DASH)
txt(374, 69, "SUMBU TENGAH KURSI", 6.8, ha="right", color=MID)
# right arm is lower on plan; socket, removable arm, lidar at seat centerline.
box(293, 34, 24, 13, fill=PALE, lw=.9)
circ(302, 41, 2.0, INK, INK, .6)
line((311, 43), (338, 43), BLUE, 2.0)
line((338, 43), (338, 56), BLUE, 2.0)
box(333, 55, 10, 4, edge=BLUE, fill="white", lw=.9)
circ(338, 63, 4.0, INK, PALE, .9)
leader((302, 41), (270, 24), "PLAT JOYSTICK")
leader((317, 43), (355, 26), "SAMBUNGAN LEPAS-PASANG")
leader((338, 63), (357, 77), "LiDAR DI DEPAN PENGGUNA")
txt(216, 22, "ARMREST KANAN", 7.2, color=INK)

fig.savefig(OUT/"mysella_ky123_sketsa_dimensi.pdf", format="pdf")
fig.savefig(OUT/"mysella_ky123_sketsa_dimensi.svg", format="svg")
fig.savefig(OUT/"mysella_ky123_sketsa_dimensi.png", format="png", dpi=180)
print("saved")
