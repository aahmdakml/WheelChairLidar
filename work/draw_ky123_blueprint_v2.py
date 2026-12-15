"""Dimensional reference sheet for the user's blue Mysella KY123 wheelchair.

Only dimensions supplied in the user's sketches / messages are numbered.
Undimensioned geometry follows the provided multi-angle photos schematically.
"""
from pathlib import Path
from math import cos, sin, pi

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle, FancyArrowPatch, Arc

OUT = Path("outputs")
OUT.mkdir(exist_ok=True)
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 7,
                     "svg.fonttype": "none", "pdf.fonttype": 42})

fig = plt.figure(figsize=(23.39, 16.54), facecolor="white")
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, 594)
ax.set_ylim(0, 420)
ax.set_aspect("equal")
ax.axis("off")

K = "#1e292f"
G = "#64737b"
BL = "#1d6c96"
TUBE = "#e7ebed"
FABRIC = "#dce9f0"
METAL = "#f5f6f7"
ACCESSORY = "#eff4f6"
DASH = (0, (4, 3))

def ln(a, b, c=K, w=.8, style="-", z=4):
    ax.plot((a[0], b[0]), (a[1], b[1]), color=c, lw=w, ls=style,
            solid_capstyle="round", zorder=z)

def tx(x, y, s, size=7, ha="left", va="center", c=K, weight="normal", rot=0):
    ax.text(x, y, s, fontsize=size, ha=ha, va=va, color=c,
            weight=weight, rotation=rot, zorder=12)

def rect(x, y, w, h, fill=None, edge=K, lw=.85, style="-", z=3):
    ax.add_patch(Rectangle((x,y),w,h,fc=fill if fill else "none",ec=edge,
                           lw=lw,ls=style,zorder=z))

def circ(x, y, r, fill=None, edge=K, lw=.8, style="-", z=5):
    ax.add_patch(Circle((x,y),r,fc=fill if fill else "none",ec=edge,
                        lw=lw,ls=style,zorder=z))

def poly(pts, fill=None, edge=K, lw=.8, z=3):
    ax.add_patch(Polygon(pts,closed=True,fc=fill if fill else "none",
                         ec=edge,lw=lw,joinstyle="round",zorder=z))

def arrow(x, y, dx, dy):
    ax.add_patch(FancyArrowPatch((x+dx,y+dy),(x,y),arrowstyle="-|>",
                                 mutation_scale=6,lw=.55,color=G,zorder=8))

def dim_h(x1,x2,y,a1,a2,label,size=7):
    side = 2 if y>max(a1,a2) else -2
    ln((x1,a1),(x1,y+side),G,.4)
    ln((x2,a2),(x2,y+side),G,.4)
    ln((x1,y),(x2,y),G,.5)
    arrow(x1,y,4,0);arrow(x2,y,-4,0)
    tx((x1+x2)/2,y+3.4,label,size=size,ha="center")

def dim_v(y1,y2,x,a1,a2,label,size=7):
    ln((a1,y1),(x+2,y1),G,.4)
    ln((a2,y2),(x+2,y2),G,.4)
    ln((x,y1),(x,y2),G,.5)
    arrow(x,y1,0,4);arrow(x,y2,0,-4)
    tx(x-3.5,(y1+y2)/2,label,size=size,ha="center",rot=90)

def leader(p,q,label,size=6.8,align="left"):
    ln(p,q,G,.45)
    circ(p[0],p[1],.6,fill=G,edge=G,lw=.4)
    tx(q[0]+(1 if align=="left" else -1),q[1]+1,label,
       size=size,ha=align)

def header(x,y,code,label,width):
    tx(x,y,f"{code}  {label}",size=9.6,weight="bold")
    ln((x,y-3.4),(x+width,y-3.4),BL,.9)

def joint(p,kind="R"):
    circ(*p,1.9,fill="white",edge=K,lw=.8)
    circ(*p,.6,fill=K,edge=K,lw=.4)
    if kind=="S":
        ln((p[0],p[1]-4),(p[0],p[1]+4),BL,.55)

def wheel_side(x,z,r):
    circ(x,z,r,fill="white",lw=1.3)
    circ(x,z,r*.72,edge=G,lw=.65)
    circ(x,z,r*.15,fill=TUBE,edge=G,lw=.8)
    for t in (0,72,144,216,288):
        a=t*pi/180
        ln((x+r*.2*cos(a),z+r*.2*sin(a)),
           (x+r*.68*cos(a+.11),z+r*.68*sin(a+.11)),G,.75)

# Frame and title, without paper-format or notes panels.
rect(7,7,580,406,edge=K,lw=.9)
tx(15,403,"MYSELLA KY123  |  GAMBAR DIMENSI & STRUKTUR",size=16,weight="bold")
tx(579,403,"satuan: mm  ·  geometri tak berdimensi: skematis",size=7.8,
   ha="right",c=G)
ln((7,394),(587,394),K,.8)

# A — RIGHT SIDE, rear left / front right. Scale 1:6.5 on sheet.
header(16,386,"A","TAMPAK SAMPING KANAN",209)
S=6.5
sx=lambda x:103+x/S
sz=lambda z:228+z/S
ground=sz(0)
ln((20,ground),(209,ground),G,.55)
rear=(-250,160); caster=(230,100)
wheel_side(sx(rear[0]),sz(rear[1]),160/S)
wheel_side(sx(caster[0]),sz(caster[1]),100/S)
# Visible rear drive motor and manual release.
rect(sx(-318),sz(126),115/S,68/S,fill=TUBE,lw=.85)
rect(sx(-331),sz(145),35/S,30/S,fill=METAL,lw=.75)
ln((sx(-287),sz(198)),(sx(-287),sz(235)),K,1.15)
poly([(sx(-296),sz(235)),(sx(-279),sz(235)),
      (sx(-279),sz(245)),(sx(-296),sz(245))],fill=METAL,lw=.7)
leader((sx(-275),sz(165)),(41,255),"MOTOR + GEARBOX")
leader((sx(-287),sz(235)),(24,291),"TUAS FREEWHEEL")
# Main folding frame: twin tube outlines, seat support, crossed braces.
side_lines=[
    ((-340,232),(255,232),1.4),
    ((-315,254),(245,254),.65),
    ((-285,400),(175,400),1.4),
    ((-272,421),(170,421),.55),
    ((-338,232),(-284,400),1.2),
    ((175,400),(248,305),1.1),
    ((-300,255),(155,400),1.1),
    ((-275,400),(155,255),1.1),
    ((-266,398),(-266,890),1.55),
    ((-244,398),(-244,855),.65),
    ((-266,890),(-470,905),1.1),
]
for a,b,w in side_lines:
    ln((sx(a[0]),sz(a[1])),(sx(b[0]),sz(b[1])),K,w)
poly([(sx(-250),sz(397)),(sx(150),sz(397)),
      (sx(150),sz(420)),(sx(-250),sz(420))],fill=FABRIC,lw=.7)
poly([(sx(-260),sz(425)),(sx(-237),sz(425)),
      (sx(-237),sz(845)),(sx(-260),sz(845))],fill=FABRIC,lw=.7)
# Armrest, side guard, front caster swivel and fork.
poly([(sx(-226),sz(565)),(sx(155),sz(565)),
      (sx(195),sz(622)),(sx(180),sz(650)),
      (sx(-213),sz(650))],fill=TUBE,lw=.9)
ln((sx(-220),sz(650)),(sx(175),sz(650)),K,3.2)
ln((sx(178),sz(645)),(sx(175),sz(400)),K,.9)
ln((sx(250),sz(300)),(sx(250),sz(205)),K,1.3)
ln((sx(250),sz(205)),(sx(230),sz(100)),K,1.4)
joint((sx(250),sz(300)),"S")
joint((sx(-250),sz(330)))
joint((sx(-30),sz(327)))
leader((sx(-30),sz(327)),(109,260),"PIVOT RANGKA LIPAT")
# Two footrests are coincident in the side view; both in front view.
ln((sx(255),sz(315)),(sx(335),sz(178)),K,1.2)
poly([(sx(344),sz(78)),(sx(475),sz(78)),
      (sx(475),sz(100)),(sx(344),sz(100))],fill=METAL,lw=.85)
joint((sx(255),sz(315)))
leader((sx(400),sz(90)),(141,247),"PIJAKAN KAKI LIPAT")
# Central rear battery housing: intentionally dashed, estimated size.
rect(sx(-365),sz(235),190/S,100/S,fill=ACCESSORY,edge=G,lw=.75,
     style=DASH,z=3)
leader((sx(-260),sz(285)),(23,309),"BOX AKI (EST.)")
# Optional joystick and proposed lidar shown in blue, secondary to frame.
rect(sx(155),sz(653),72/S,15/S,fill=ACCESSORY,edge=G,lw=.7)
ln((sx(179),sz(669)),(sx(179),sz(707)),K,.9)
circ(sx(179),sz(714),8/S,fill=K)
ln((sx(185),sz(650)),(sx(265),sz(675)),BL,1.45)
rect(sx(252),sz(674),27/S,21/S,fill=ACCESSORY,edge=BL,lw=.7)
leader((sx(265),sz(690)),(146,348),"LiDAR (TARGET)")
# Main dimensions.
dim_h(sx(-475),sx(475),211,ground,ground,"950 PANJANG TOTAL")
dim_h(sx(-250),sx(250),286,sz(330),sz(300),"500 ANTAR PIVOT")
dim_v(ground,sz(400),198,sx(150),sx(150),"400 TINGGI DUDUKAN")
dim_v(ground,sz(675),218,sx(265),sx(265),"675 LiDAR NOMINAL")
tx(221,sz(675)+1,"target 650–700",size=6.8,c=G)
# Offset of the structural pivots, intentionally separate from axle heights.
ln((sx(250),sz(300)),(191,sz(300)),G,.42)
ln((sx(-250),sz(330)),(191,sz(330)),G,.42)
ln((191,sz(300)),(191,sz(330)),G,.55)
arrow(191,sz(300),0,3.5);arrow(191,sz(330),0,-3.5)
tx(194,(sz(300)+sz(330))/2,"30 ΔZ PIVOT",size=6.6)
leader((sx(-250),sz(320)),(81,341),"Ø320 RODA PENGGERAK")
leader((sx(230),sz(100)),(151,304),"Ø200 CASTER")

# B — REAR. The rear wheels are edge-on and the gearboxes are inside the track.
header(235,386,"B","TAMPAK BELAKANG",113)
rx=lambda y:291+y/S
ln((236,ground),(350,ground),G,.55)
for y in (-294,294):
    rect(rx(y)-4.7,ground,9.4,320/S,fill=METAL,lw=1.15)
    rect(rx(y)-3.3,ground+4,6.6,320/S-8,edge=G,lw=.4)
    circ(rx(y),sz(160),1.6,fill=TUBE,edge=G,lw=.6)
for y in (-225,225):
    ln((rx(y),sz(225)),(rx(y),sz(875)),K,1.2)
# Fabric backrest and sagging seat; X-brace beneath seat.
poly([(rx(-200),sz(850)),(rx(200),sz(850)),
      (rx(200),sz(425)),(rx(0),sz(405)),(rx(-200),sz(425))],
     fill=FABRIC,lw=.9)
poly([(rx(-225),sz(405)),(rx(225),sz(405)),
      (rx(200),sz(380)),(rx(0),sz(367)),(rx(-200),sz(380))],
     fill=FABRIC,lw=.8)
for y in (-220,220):
    ln((rx(y),sz(650)),(rx(y),sz(505)),K,1.2)
    ln((rx(y-10),sz(650)),(rx(y+10),sz(650)),K,3.0)
ln((rx(-225),sz(240)),(rx(225),sz(385)),K,1.25)
ln((rx(225),sz(240)),(rx(-225),sz(385)),K,1.25)
joint((rx(0),sz(313)))
leader((rx(0),sz(313)),(278,262),"PIVOT X")
# Rear motors at each wheel axle, with release lever.
for y in (-255,255):
    rect(rx(y)-11,sz(126),22,10.5,fill=TUBE,lw=.75)
    ln((rx(y),sz(198)),(rx(y),sz(233)),K,.8)
    ln((rx(y)-2,sz(233)),(rx(y)+2,sz(233)),BL,1.2)
leader((rx(-255),sz(164)),(239,251),"MOTOR KIRI")
leader((rx(255),sz(164)),(332,251),"MOTOR KANAN",align="right")
# Battery is absent in original photos; show its proposed rear envelope dashed.
rect(rx(-115),sz(190),230/S,100/S,fill=ACCESSORY,edge=G,lw=.65,style=DASH)
leader((rx(0),sz(240)),(302,236),"BOX AKI")
dim_h(rx(-325),rx(325),213,ground,ground,"650 LEBAR KESELURUHAN")
dim_h(rx(-225),rx(225),sz(472),sz(400),sz(400),"450 DUDUKAN")
dim_h(rx(-200),rx(200),sz(882),sz(850),sz(850),"400 SANDARAN")

# C — FRONT: two separate footplates, cross-brace, and caster forks.
header(358,386,"C","TAMPAK DEPAN",114)
fx=lambda y:414+y/S
ln((357,ground),(472,ground),G,.55)
for y in (-294,294):
    rect(fx(y)-4.7,ground,9.4,320/S,fill=METAL,lw=1)
for y in (-245,245):
    rect(fx(y)-5.2,ground,10.4,200/S,fill=METAL,lw=1)
    ln((fx(y),sz(100)),(fx(y),sz(295)),K,1.0)
    joint((fx(y),sz(300)),"S")
for y in (-220,220):
    ln((fx(y),sz(235)),(fx(y),sz(865)),K,1.15)
poly([(fx(-200),sz(845)),(fx(200),sz(845)),
      (fx(200),sz(425)),(fx(0),sz(405)),(fx(-200),sz(425))],
     fill=FABRIC,lw=.85)
poly([(fx(-225),sz(405)),(fx(225),sz(405)),
      (fx(190),sz(375)),(fx(0),sz(365)),(fx(-190),sz(375))],
     fill=FABRIC,lw=.8)
for y in (-225,225):
    ln((fx(y),sz(650)),(fx(y),sz(520)),K,1.0)
    ln((fx(y-12),sz(650)),(fx(y+12),sz(650)),K,3)
ln((fx(-220),sz(235)),(fx(220),sz(390)),K,1.2)
ln((fx(220),sz(235)),(fx(-220),sz(390)),K,1.2)
joint((fx(0),sz(312)))
# Footrest stems and individual plates; optional joystick on user's right.
for y in (-158,158):
    ln((fx(y),sz(395)),(fx(y),sz(160)),K,1.15)
    joint((fx(y),sz(395)))
    rect(fx(y)-12,sz(75),24,5.8,fill=METAL,lw=.8)
    ln((fx(y),sz(160)),(fx(y),sz(85)),K,.8)
leader((fx(158),sz(76)),(450,246),"PIJAKAN TERPISAH")
rect(fx(-260)-3,sz(651),12,5,fill=ACCESSORY,edge=G,lw=.7)
ln((fx(-257),sz(656)),(fx(-257),sz(710)),K,.8)
circ(fx(-257),sz(717),1.2,fill=K)
# Proposed central lidar from user's right arm.
ln((fx(-215),sz(650)),(fx(0),sz(675)),BL,1.25)
rect(fx(-14),sz(674),28/S,19/S,fill=ACCESSORY,edge=BL,lw=.7)
ln((fx(0),sz(645)),(fx(0),sz(708)),G,.4,DASH)
tx(fx(0)+3,sz(700),"SUMBU TENGAH",size=6.5,c=G)
dim_h(fx(-325),fx(325),213,ground,ground,"650 KESELURUHAN")

# D — AXONOMETRIC VIEW: structural form based on the multi-angle photos.
header(481,386,"D","ISOMETRI",99)
def P(x,y,z):
    return (532 + .060*(x-y),249 + .023*(x+y) + .102*z)
def il(a,b,c=K,w=.9): ln(P(*a),P(*b),c,w)
def ip(pts,fill,edge=K,lw=.75,z=3): poly([P(*p) for p in pts],fill,edge,lw,z)
def disk(x,y,z,r,fill="white",lw=.9):
    pts=[P(x+r*cos(2*pi*i/48),y,z+r*sin(2*pi*i/48)) for i in range(48)]
    poly(pts,fill,K,lw,5)
    circ(*P(x,y,z),1.55,fill=TUBE,edge=G,lw=.5)
    if r>120:
        for angle in (0,72,144,216,288):
            a=angle*pi/180
            il((x+r*.18*cos(a),y,z+r*.18*sin(a)),
               (x+r*.72*cos(a+.10),y,z+r*.72*sin(a+.10)),G,.75)
# Draw far wheels, frame, drive motors, casters, fabric, armrests, handles.
for y in (294,-294):
    disk(-250,y,160,160,METAL,1)
    disk(230,y,100,100,METAL,.9)
for y in (225,-225):
    for a,b in [((-315,y,235),(240,y,235)),
                ((-285,y,400),(175,y,400)),
                ((-265,y,400),(-265,y,885)),
                ((-215,y,650),(188,y,650)),
                ((-310,y,250),(155,y,400))]:
        il(a,b,K,1.2)
    il((250,y,300),(230,y,100),K,1)
    il((260,y,300),(250,y,210),K,.8)
for x,z in ((-315,235),(-285,400),(170,400)):
    il((x,-225,z),(x,225,z),K,.9)
il((-290,-225,250),(140,225,390),K,.9)
il((-290,225,250),(140,-225,390),K,.9)
joint(P(-50,0,320))
for y in (-255,255):
    ip([(-325,y-33,120),(-195,y-33,120),
        (-195,y-33,205),(-325,y-33,205)],TUBE,G,.7,6)
    ip([(-325,y-33,205),(-195,y-33,205),
        (-195,y+33,205),(-325,y+33,205)],METAL,G,.6,6)
    il((-250,y,160),(-250,y-40 if y>0 else y+40,160),K,.8)
# Actual KY123 fabric backrest and seat, shown translucent light blue.
ip([(-260,-200,430),(-260,200,430),
    (-260,200,845),(-260,-200,845)],FABRIC,BL,.85,7)
ip([(-250,-225,412),(150,-225,412),
    (150,225,412),(-250,225,412)],FABRIC,BL,.85,7)
for y in (-255,255):
    il((-215,y,650),(190,y,650),K,2.4)
    il((-265,y,885),(-460,y,910),K,1.2)
    ip([(-215,y,545),(175,y,545),(195,y,620),
        (175,y,650),(-215,y,650)],TUBE,K,.65,8)
# Split footplates.
for y in (-155,155):
    il((255,y,310),(350,y,120),K,1)
    ip([(350,y-58,82),(475,y-58,82),
        (475,y+58,82),(350,y+58,82)],METAL,K,.75,6)
# Secondary accessories.
ip([(-360,-115,230),(-170,-115,230),
    (-170,115,230),(-360,115,230)],ACCESSORY,G,.55,2)
ip([(120,-285,660),(205,-285,660),(205,-225,660),
    (120,-225,660)],ACCESSORY,K,.7,9)
il((154,-255,668),(154,-255,704),K,.9)
circ(*P(154,-255,711),1.8,fill=K)
il((150,-255,650),(270,-255,675),BL,1.35)
il((270,-255,675),(270,0,675),BL,1.35)
circ(*P(270,0,690),1.7,fill=ACCESSORY,edge=BL,lw=.7)
leader(P(270,0,690),(568,352),"LiDAR")

# E — TOP ORTHOGRAPHIC; right arm is lower side in the drawing.
header(16,190,"E","TAMPAK ATAS",210)
ex=lambda x:104+x/S
ey=lambda y:105+y/S
rect(ex(-475),ey(-325),950/S,650/S,lw=.9)
for y in (-294,294):
    rect(ex(-410),ey(y)-4.5,320/S,9,fill=METAL,lw=.75)
for y in (-245,245):
    rect(ex(165),ey(y)-4,200/S,8,fill=METAL,lw=.75)
# Outer tube rails, seat and backrest.
for y in (-225,225):
    ln((ex(-330),ey(y)),(ex(275),ey(y)),K,1.15)
    rect(ex(-190),ey(y)-3.6,390/S,7.2,fill=TUBE,lw=.75)
rect(ex(-250),ey(-225),400/S,450/S,fill=FABRIC,lw=.85)
rect(ex(-274),ey(-200),24/S,400/S,fill=TUBE,lw=.9)
# Battery outline behind seat, two motors by rear wheels, central axis.
rect(ex(-365),ey(-115),190/S,230/S,fill=ACCESSORY,edge=G,lw=.7,style=DASH)
for y in (-255,255):
    rect(ex(-303),ey(y)-5,110/S,10,fill=TUBE,lw=.7)
for y in (-155,155):
    rect(ex(345),ey(y)-9,130/S,18,fill=METAL,lw=.8)
    joint((ex(255),ey(y)))
for y in (-245,245): joint((ex(250),ey(y)),"S")
ln((ex(-475),ey(0)),(ex(475),ey(0)),G,.45,DASH)
# Actual joystick outline on right arm; lidar detachable central mount.
poly([(ex(82),ey(-310)),(ex(160),ey(-310)),
      (ex(178),ey(-255)),(ex(160),ey(-223)),
      (ex(82),ey(-223))],fill=ACCESSORY,lw=.8)
circ(ex(110),ey(-268),2.4,fill=K)
ln((ex(160),ey(-255)),(ex(270),ey(-255)),BL,1.4)
ln((ex(270),ey(-255)),(ex(270),ey(0)),BL,1.4)
circ(ex(270),ey(0),2.5,fill=ACCESSORY,edge=BL,lw=.8)
leader((ex(270),ey(0)),(151,120),"LiDAR DI SUMBU TENGAH")
leader((ex(110),ey(-268)),(145,50),"JOYSTICK KANAN")
dim_h(ex(-475),ex(475),32,ey(-325),ey(-325),"950 PANJANG TOTAL")
dim_h(ex(-250),ex(150),163,ey(225),ey(225),"400 KEDALAMAN DUDUKAN")
dim_v(ey(-325),ey(325),202,ex(475),ex(475),"650 LEBAR TOTAL")
dim_v(ey(-225),ey(225),216,ex(150),ex(150),"450 LEBAR DUDUKAN")

# F — CHASSIS PLAN, exposes structural joints and motor packaging.
header(235,190,"F","RANGKA BAWAH / POSISI JOINT",169)
ux=lambda x:315+x/S
uy=lambda y:105+y/S
for y in (-235,235):
    ln((ux(-375),uy(y)),(ux(250),uy(y)),K,2.0)
    ln((ux(-375),uy(y-17)),(ux(250),uy(y-17)),G,.55)
for x in (-300,-210,175,250):
    ln((ux(x),uy(-235)),(ux(x),uy(235)),K,1.0)
# Folding X underseat with center joint.
ln((ux(-255),uy(-225)),(ux(180),uy(225)),K,1.45)
ln((ux(-255),uy(225)),(ux(180),uy(-225)),K,1.45)
joint((ux(-37),uy(0)))
leader((ux(-37),uy(0)),(247,131),"PIVOT X RANGKA LIPAT")
# rear drive motors attached inside each wheel, caster swivels in front.
for y in (-255,255):
    rect(ux(-305),uy(y)-4.3,110/S,8.6,fill=TUBE,lw=.8)
    rect(ux(-410),uy(y)-7,320/S,14,fill=METAL,lw=.8)
    joint((ux(-250),uy(y)))
    rect(ux(160),uy(y)-4.6,200/S,9.2,fill=METAL,lw=.8)
    joint((ux(250),uy(y)),"S")
for y in (-160,160):
    ln((ux(250),uy(y)),(ux(450),uy(y)),K,1.0)
    joint((ux(250),uy(y)))
# Battery housing rear center dashed; wire route omitted.
rect(ux(-365),uy(-115),190/S,230/S,fill=ACCESSORY,edge=G,lw=.7,style=DASH)
leader((ux(-270),uy(0)),(240,71),"BOX AKI BELAKANG")
leader((ux(-240),uy(-255)),(239,50),"MOTOR / REDUKTOR")
leader((ux(250),uy(255)),(359,145),"SWIVEL CASTER")
leader((ux(255),uy(-160)),(360,50),"ENGSEL PIJAKAN")
# Supplied horizontal pivot separation, distinct from wheel axle heights.
dim_h(ux(-250),ux(250),42,uy(-255),uy(-255),"500 PIVOT–PIVOT")

# G — accessory attachment and rear box outline, deliberately secondary.
header(414,190,"G","AKSESORI / DUDUKAN LiDAR",165)
rect(415,22,165,149,edge=G,lw=.45)
tx(423,161,"TAMPAK ATAS - SISI KANAN PENGGUNA",size=7.2,c=G)
# seating boundary and centerline
rect(429,95,84,46,fill="white",edge=G,lw=.75)
rect(429,91,98,5.5,fill=TUBE,lw=.75)
rect(429,141,98,5.5,fill=TUBE,lw=.75)
ln((425,118),(570,118),G,.45,DASH)
tx(565,122,"SUMBU TENGAH",size=6.8,ha="right",c=G)
tx(466,120,"PENGGUNA",size=7.5,ha="center",c=G)
# real manual joystick cover: elongated rounded case with a high stick.
ax.add_patch(Arc((505,83),30,17,theta1=180,theta2=360,ec=K,lw=.85,zorder=4))
poly([(490,83),(490,91),(519,91),(519,83)],fill=ACCESSORY,lw=.8)
circ(498,86,2.2,fill=K)
for x in (507,512,517): circ(x,86,.8,fill=G,edge=G,lw=.4)
ln((498,89),(498,104),K,1.1)
circ(498,106,2.1,fill=K)
leader((505,84),(423,72),"COVER JOYSTICK")
# removable transverse bridge from plate to center, lidar mount.
ln((516,94),(542,94),BL,1.8)
ln((542,94),(542,118),BL,1.8)
rect(538,113,8,4,fill="white",edge=BL,lw=.8)
circ(542,120,3.3,fill=ACCESSORY,edge=BL,lw=.85)
leader((542,120),(552,151),"LiDAR",align="right")
leader((528,94),(553,69),"LEPAS-PASANG",align="right")
# Rear battery box mini detail: dimensions are estimates supplied by user.
ln((422,56),(573,56),G,.45)
tx(423,49,"BOX AKI BELAKANG (EST.)",size=7.3,weight="bold")
rect(423,27,41,17,fill=ACCESSORY,edge=G,lw=.8,style=DASH)
tx(470,36,"190 × 230 × 100 mm",size=8.2)
tx(470,29,"ukuran kotak; arah P/L belum dipastikan",size=6.4,c=G)

fig.savefig(OUT/"mysella_ky123_blueprint_dimensi_v2.pdf",format="pdf")
fig.savefig(OUT/"mysella_ky123_blueprint_dimensi_v2.svg",format="svg")
fig.savefig(OUT/"mysella_ky123_blueprint_dimensi_v2.png",format="png",dpi=160)
print("saved")
