"""Black-line orthographic drawing of the user's KY123 reference wheelchair.

Dimension values come from the user's sketches and follow-up measurements.
Unmeasured contours are traced schematically from the supplied photographs.
"""
from pathlib import Path
from math import cos, sin, pi

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle, Arc, FancyArrowPatch

OUT=Path("outputs")
OUT.mkdir(exist_ok=True)
plt.rcParams.update({"font.family":"DejaVu Sans","font.size":7.5,
                     "svg.fonttype":"none","pdf.fonttype":42})
fig=plt.figure(figsize=(23.39,16.54),facecolor="white")
ax=fig.add_axes([0,0,1,1])
ax.set_xlim(0,594);ax.set_ylim(0,420);ax.set_aspect("equal");ax.axis("off")
BLACK="#111111"; DIM="#555555"; HIDDEN=(0,(3,2)); CENTER=(0,(7,2,1,2))

def line(a,b,w=.8,c=BLACK,ls="-",z=4):
    ax.plot([a[0],b[0]],[a[1],b[1]],color=c,lw=w,ls=ls,
            solid_capstyle="round",zorder=z)
def path(points,w=.8,c=BLACK,ls="-",z=4):
    ax.plot([p[0] for p in points],[p[1] for p in points],color=c,lw=w,
            ls=ls,solid_joinstyle="round",solid_capstyle="round",zorder=z)
def text(x,y,s,size=7.5,ha="left",va="center",rot=0,weight="normal",c=BLACK):
    ax.text(x,y,s,fontsize=size,ha=ha,va=va,rotation=rot,weight=weight,
            color=c,zorder=20)
def circle(x,y,r,w=.8,fc="none",ec=BLACK,ls="-",z=5):
    ax.add_patch(Circle((x,y),r,ec=ec,fc=fc,lw=w,ls=ls,zorder=z))
def rect(x,y,w,h,lw=.8,fc="none",ec=BLACK,ls="-",z=3):
    ax.add_patch(Rectangle((x,y),w,h,lw=lw,fc=fc,ec=ec,ls=ls,zorder=z))
def polygon(points,lw=.8,fc="none",ec=BLACK,z=3):
    ax.add_patch(Polygon(points,closed=True,ec=ec,fc=fc,lw=lw,zorder=z))
def arrow(x,y,dx,dy):
    ax.add_patch(FancyArrowPatch((x+dx,y+dy),(x,y),arrowstyle="-|>",
                                 mutation_scale=6,lw=.45,color=DIM,zorder=10))
def dh(x1,x2,y,ref1,ref2,label):
    sign=2 if y>max(ref1,ref2) else -2
    line((x1,ref1),(x1,y+sign),.4,DIM)
    line((x2,ref2),(x2,y+sign),.4,DIM)
    line((x1,y),(x2,y),.5,DIM)
    arrow(x1,y,4,0);arrow(x2,y,-4,0)
    text((x1+x2)/2,y+3.4,label,7.4,ha="center")
def dv(y1,y2,x,ref1,ref2,label):
    line((ref1,y1),(x+2,y1),.4,DIM)
    line((ref2,y2),(x+2,y2),.4,DIM)
    line((x,y1),(x,y2),.5,DIM)
    arrow(x,y1,0,4);arrow(x,y2,0,-4)
    text(x-3.5,(y1+y2)/2,label,7.3,ha="center",rot=90)
def note(p,q,s,align="left"):
    line(p,q,.42,DIM)
    circle(*p,.45,.4,fc=DIM,ec=DIM)
    text(q[0]+(1 if align=="left" else -1),q[1]+1,s,6.9,ha=align)
def view_title(x,y,code,name):
    text(x,y,f"{code}  {name}",9.3,weight="bold")
def bolt(x,y,r=1):
    circle(x,y,r,.65,fc="white")
    line((x-r*.65,y),(x+r*.65,y),.4)
    line((x,y-r*.65),(x,y+r*.65),.4)
def pivot(x,y):
    circle(x,y,1.85,.85,fc="white")
    circle(x,y,.58,.5,fc=BLACK)
def tread(x,y,r):
    for a in range(0,360,20):
        t=a*pi/180
        p1=(x+(r-.8)*cos(t),y+(r-.8)*sin(t))
        p2=(x+(r-2.1)*cos(t+.025),y+(r-2.1)*sin(t+.025))
        line(p1,p2,.45,z=7)
def main_wheel(x,y,r):
    circle(x,y,r,1.4,fc="white")
    circle(x,y,r-2.4,.5)
    circle(x,y,r*.73,1.1)
    circle(x,y,r*.20,.9)
    circle(x,y,r*.11,.7,fc="white")
    for a in range(0,360,72):
        t=a*pi/180
        p=[(x+r*.22*cos(t-.13),y+r*.22*sin(t-.13)),
           (x+r*.69*cos(t-.10),y+r*.69*sin(t-.10)),
           (x+r*.69*cos(t+.10),y+r*.69*sin(t+.10)),
           (x+r*.22*cos(t+.13),y+r*.22*sin(t+.13))]
        polygon(p,.5,fc="white",z=7)
    tread(x,y,r)
def caster_wheel(x,y,r):
    circle(x,y,r,1.25,fc="white")
    circle(x,y,r-1.7,.55)
    circle(x,y,r*.46,.9)
    circle(x,y,r*.12,.6,fc="white")
    tread(x,y,r)

# Header: no paper size, border, or design-notes table.
text(22,405,"MYSELLA KY123",16,weight="bold")
text(22,397,"GAMBAR TEKNIK · PROYEKSI ORTOGRAFIS",8.6)
text(572,401,"SEMUA DIMENSI DALAM mm",7.8,ha="right")
line((22,391),(572,391),.8)

S=6.0
sx=lambda x:126+x/S
sz=lambda z:221+z/S
base=sz(0)

# 01 SIDE ELEVATION — large and unobstructed.
view_title(24,382,"01","TAMPAK SAMPING KANAN")
line((28,base),(224,base),.65)
main_wheel(sx(-250),sz(160),160/S)
caster_wheel(sx(230),sz(100),100/S)
# Rear motor/gearbox: behind wheel plane, dashed where hidden.
rect(sx(-326),sz(128),116/S,66/S,.75,ls=HIDDEN)
path([(sx(-329),sz(125)),(sx(-336),sz(150)),(sx(-336),sz(185)),
      (sx(-322),sz(201))],.8)
circle(sx(-273),sz(160),2.1,.6)
line((sx(-295),sz(205)),(sx(-295),sz(250)),1)
polygon([(sx(-301),sz(248)),(sx(-287),sz(248)),
         (sx(-287),sz(259)),(sx(-301),sz(259))],.7,fc="white")
# Main chassis tubes. Paired lines suggest actual tube diameter.
path([(sx(-370),sz(245)),(sx(-320),sz(225)),(sx(140),sz(225)),
      (sx(225),sz(260)),(sx(255),sz(300))],1.45)
path([(sx(-370),sz(260)),(sx(-320),sz(240)),(sx(140),sz(240)),
      (sx(225),sz(275)),(sx(255),sz(314))],.6)
path([(sx(-327),sz(245)),(sx(-305),sz(348)),(sx(-265),sz(407)),
      (sx(176),sz(407)),(sx(225),sz(299))],1.1)
path([(sx(-318),sz(245)),(sx(-295),sz(348)),(sx(-255),sz(419)),
      (sx(170),sz(419))],.55)
# Folding X tubes, pivot and end joints.
line((sx(-280),sz(407)),(sx(133),sz(240)),1.25)
line((sx(-290),sz(260)),(sx(155),sz(407)),1.25)
circle(sx(-35),sz(325),2.1,.9,fc="white")
bolt(sx(-280),sz(407),1.3);bolt(sx(143),sz(407),1.3)
# Upright back tube and bent push handle.
path([(sx(-268),sz(407)),(sx(-268),sz(880)),
      (sx(-284),sz(905)),(sx(-445),sz(905)),
      (sx(-467),sz(890))],1.5)
path([(sx(-251),sz(407)),(sx(-251),sz(865)),
      (sx(-282),sz(888)),(sx(-435),sz(888))],.55)
rect(sx(-468),sz(884),75/S,25/S,.8,fc="white")
# Fabric seat and backrest with top/bottom hems and stitching.
polygon([(sx(-255),sz(405)),(sx(150),sz(405)),
         (sx(147),sz(426)),(sx(-246),sz(426))],.95,fc="white")
path([(sx(-247),sz(416)),(sx(-100),sz(411)),
      (sx(35),sz(411)),(sx(148),sz(418))],.45)
polygon([(sx(-265),sz(432)),(sx(-241),sz(432)),
         (sx(-241),sz(852)),(sx(-265),sz(852))],.9,fc="white")
for z in (445,473,817,844):
    line((sx(-262),sz(z)),(sx(-244),sz(z)),.4)
# Side guard in photograph: full contoured protective panel below armrest.
polygon([(sx(-224),sz(641)),(sx(143),sz(641)),
         (sx(195),sz(591)),(sx(191),sz(551)),
         (sx(-207),sz(551)),(sx(-240),sz(581))],1.0,fc="white")
path([(sx(-210),sz(629)),(sx(130),sz(629)),
      (sx(178),sz(587))],.55)
line((sx(-216),sz(650)),(sx(175),sz(650)),3.0)
for x in (-202,174): bolt(sx(x),sz(569),1.05)
line((sx(171),sz(550)),(sx(171),sz(407)),.9)
# Front swivel tube/fork, with axis independent of wheel axle.
path([(sx(250),sz(309)),(sx(250),sz(252)),
      (sx(240),sz(170)),(sx(230),sz(100))],1.5)
path([(sx(263),sz(309)),(sx(261),sz(252)),
      (sx(251),sz(170)),(sx(230),sz(100))],.65)
rect(sx(245),sz(300),22/S,24/S,.8,fc="white")
pivot(sx(250),sz(309))
# Two split footrests overlap in side projection; one shown forward.
path([(sx(255),sz(306)),(sx(304),sz(280)),
      (sx(352),sz(160)),(sx(365),sz(106))],1.35)
path([(sx(266),sz(302)),(sx(315),sz(274)),
      (sx(362),sz(160))],.55)
pivot(sx(255),sz(307))
polygon([(sx(350),sz(78)),(sx(473),sz(78)),
         (sx(480),sz(103)),(sx(362),sz(103))],1.0,fc="white")
for x in (380,405,430,455):
    line((sx(x),sz(81)),(sx(x+8),sz(99)),.4)
# Actual joystick is accessory, on occupant right arm.
path([(sx(154),sz(655)),(sx(205),sz(655)),
      (sx(222),sz(666)),(sx(213),sz(679)),
      (sx(155),sz(679))],.8,ls=HIDDEN)
line((sx(180),sz(678)),(sx(180),sz(716)),.8,ls=HIDDEN)
circle(sx(180),sz(723),1.4,.7,ls=HIDDEN)
# Lidar mount proposed: thin dashed extension, target axis 675 mm.
line((sx(183),sz(650)),(sx(270),sz(675)),.75,ls=HIDDEN)
rect(sx(259),sz(675),22/S,26/S,.65,ls=HIDDEN)
# Battery: estimated rear rectangular envelope, dashed because absent in photos.
rect(sx(-362),sz(232),190/S,100/S,.65,ls=HIDDEN)
# Pivot pair explicitly dimensioned; not wheel axle centers.
pivot(sx(-250),sz(339))
line((sx(-250),sz(339)),(sx(-250),sz(291)),.4,ls=CENTER)
line((sx(250),sz(309)),(sx(250),sz(276)),.4,ls=CENTER)
dh(sx(-250),sx(250),211,sz(339),sz(309),"500 ANTAR PIVOT")
line((sx(-250),sz(339)),(216,sz(339)),.35,DIM)
line((sx(250),sz(309)),(216,sz(309)),.35,DIM)
line((216,sz(309)),(216,sz(339)),.45,DIM)
text(219,(sz(309)+sz(339))/2,"30",7.1)
# Dimensions positioned outside the silhouette.
dh(sx(-475),sx(480),198,base,base,"950 PANJANG KESELURUHAN")
dv(base,sz(400),238,sx(150),sx(150),"400 TINGGI DUDUKAN")
dv(base,sz(675),260,sx(270),sx(270),"675 NOMINAL LiDAR")
text(263,sz(675)+4,"TARGET 650–700",6.8,c=DIM)
note((sx(-250),sz(320)),(87,352),"Ø320 RODA BELAKANG")
note((sx(230),sz(200)),(205,333),"Ø200 CASTER")
note((sx(-35),sz(325)),(114,253),"PIVOT LIPAT")
note((sx(-270),sz(280)),(31,274),"BOX AKI ≈190×230×100")

# 02 REAR: aligned ground level with side, detailed motor and fabric form.
view_title(315,382,"02","TAMPAK BELAKANG")
rx=lambda y:369+y/S
line((310,base),(430,base),.65)
for y in (-296,296):
    rect(rx(y)-4.9,base,9.8,320/S,1.2,fc="white")
    rect(rx(y)-3.4,base+2,6.8,320/S-4,.45)
    for z in range(14,316,22):line((rx(y)-4.8,sz(z)),(rx(y)+4.8,sz(z)+2),.32)
    circle(rx(y),sz(160),2.2,.7)
for y in (-225,225):
    line((rx(y),sz(235)),(rx(y),sz(883)),1.3)
    line((rx(y)+2.8,sz(235)),(rx(y)+2.8,sz(870)),.5)
# curved push grips
for y,sgn in ((-225,-1),(225,1)):
    path([(rx(y),sz(883)),(rx(y+sgn*17),sz(908)),
          (rx(y+sgn*77),sz(908))],1.35)
    rect(rx(y+sgn*78)-2,sz(901),4.8,13,.6,fc="white")
# Back mesh with edging, seam and pocket.
polygon([(rx(-205),sz(850)),(rx(205),sz(850)),
         (rx(205),sz(430)),(rx(0),sz(409)),(rx(-205),sz(430))],1.15,fc="white")
polygon([(rx(-182),sz(827)),(rx(182),sz(827)),
         (rx(182),sz(449)),(rx(0),sz(429)),(rx(-182),sz(449))],.45)
for z in (485,534,583,632,681,730):
    line((rx(-180),sz(z)),(rx(180),sz(z)),.24,DIM)
rect(rx(-115),sz(483),230/S,127/S,.65,fc="white")
line((rx(-115),sz(583)),(rx(115),sz(583)),.4)
path([(rx(-225),sz(401)),(rx(0),sz(384)),
      (rx(225),sz(401))],1.0)
path([(rx(-210),sz(411)),(rx(0),sz(396)),
      (rx(210),sz(411))],.5)
# Armrests / side guard rear edges.
for y in (-225,225):
    rect(rx(y)-5,sz(555),10,102/S,.9,fc="white")
    line((rx(y)-8,sz(651)),(rx(y)+8,sz(651)),2.5)
# X brace and motor cans with red manual release rendered in black line.
line((rx(-225),sz(225)),(rx(225),sz(387)),1.35)
line((rx(225),sz(225)),(rx(-225),sz(387)),1.35)
pivot(rx(0),sz(306))
for y in (-275,275):
    rect(rx(y)-12.5,sz(121),25,14.5,1.0,fc="white")
    rect(rx(y)-7.2,sz(125),14.4,6,.45)
    line((rx(y),sz(205)),(rx(y),sz(242)),.8)
    rect(rx(y)-2.4,sz(240),4.8,5.4,.7,fc="white")
# Rear battery box, supplied approximate envelope.
rect(rx(-115),sz(218),230/S,100/S,.6,ls=HIDDEN)
dh(rx(-325),rx(325),198,base,base,"650 LEBAR KESELURUHAN")
dh(rx(-225),rx(225),211,sz(400),sz(400),"450 LEBAR DUDUKAN")
dh(rx(-200),rx(200),sz(892),sz(850),sz(850),"400 LEBAR SANDARAN")

# 03 FRONT: distinct footrests/casters and X-brace visible.
view_title(447,382,"03","TAMPAK DEPAN")
fx=lambda y:505+y/S
line((446,base),(565,base),.65)
for y in (-295,295):
    rect(fx(y)-4.7,base,9.4,320/S,1.05,fc="white")
for y in (-245,245):
    rect(fx(y)-5.2,base,10.4,200/S,1.1,fc="white")
    circle(fx(y),sz(100),2,.65)
    path([(fx(y),sz(100)),(fx(y)-3,sz(226)),
          (fx(y),sz(302))],.9)
    pivot(fx(y),sz(302))
for y in (-225,225):
    line((fx(y),sz(235)),(fx(y),sz(875)),1.15)
    line((fx(y)+2.8,sz(235)),(fx(y)+2.8,sz(860)),.45)
# Front mesh upholstered back and seat, more contour than previous drafts.
polygon([(fx(-200),sz(847)),(fx(200),sz(847)),
         (fx(200),sz(430)),(fx(0),sz(411)),(fx(-200),sz(430))],1.1,fc="white")
path([(fx(-180),sz(822)),(fx(-180),sz(458)),
      (fx(0),sz(436)),(fx(180),sz(458)),
      (fx(180),sz(822))],.45)
for z in (475,545,615,685,755):
    line((fx(-178),sz(z)),(fx(178),sz(z)),.25,DIM)
path([(fx(-225),sz(405)),(fx(0),sz(382)),
      (fx(225),sz(405))],1.0)
path([(fx(-205),sz(414)),(fx(0),sz(394)),
      (fx(205),sz(414))],.45)
for y in (-225,225):
    rect(fx(y)-5,sz(550),10,100/S,.8,fc="white")
    line((fx(y)-8,sz(651)),(fx(y)+8,sz(651)),2.3)
# Folding X and footrest uprights with two ribbed pads.
line((fx(-225),sz(231)),(fx(225),sz(385)),1.15)
line((fx(225),sz(231)),(fx(-225),sz(385)),1.15)
pivot(fx(0),sz(307))
for y in (-160,160):
    path([(fx(y),sz(400)),(fx(y),sz(307)),
          (fx(y),sz(136)),(fx(y),sz(88))],1.05)
    pivot(fx(y),sz(400))
    rect(fx(y)-12,sz(70),24,6,.8,fc="white")
    for dx in (-7,-3,1,5):line((fx(y)+dx,sz(71)),(fx(y)+dx+3,sz(75)),.35)
# Joystick and proposed lidar centered; dashed as secondary.
rect(fx(-265)-3,sz(651),12,6,.55,ls=HIDDEN)
line((fx(-260),sz(657)),(fx(-260),sz(717)),.6,ls=HIDDEN)
line((fx(-220),sz(650)),(fx(0),sz(675)),.65,ls=HIDDEN)
rect(fx(-12),sz(675),24/S,26/S,.55,ls=HIDDEN)
line((fx(0),sz(646)),(fx(0),sz(715)),.35,DIM,CENTER)
dh(fx(-325),fx(325),198,base,base,"650 LEBAR KESELURUHAN")

# 04 TOP: same longitudinal origin and wheel/armrest geometry as side.
view_title(24,187,"04","TAMPAK ATAS")
xt=lambda x:126+x/S
yt=lambda y:101+y/S
rect(xt(-475),yt(-325),950/S,650/S,.75)
for y in (-295,295):
    rect(xt(-410),yt(y)-5,320/S,10,1.1,fc="white")
    for x in range(-400,-100,20):line((xt(x),yt(y)-5),(xt(x+5),yt(y)+5),.32)
for y in (-245,245):
    rect(xt(130),yt(y)-4.5,200/S,9,.9,fc="white")
    pivot(xt(250),yt(y))
# Backrest end view, fabric seat, peripheral frame and side guards.
rect(xt(-273),yt(-200),25/S,400/S,.9,fc="white")
rect(xt(-250),yt(-225),400/S,450/S,.95,fc="white")
path([(xt(-235),yt(-205)),(xt(130),yt(-205)),
      (xt(130),yt(205)),(xt(-235),yt(205))],.4)
for y in (-255,255):
    path([(xt(-330),yt(y)),(xt(225),yt(y)),
          (xt(270),yt(y-10 if y>0 else y+10))],1.0)
    rect(xt(-215),yt(y)-3.7,405/S,7.4,.65,fc="white")
    for x in (-195,175):bolt(xt(x),yt(y),.8)
# Separate footplate outlines.
for y in (-160,160):
    path([(xt(255),yt(y)),(xt(345),yt(y))],.9)
    pivot(xt(255),yt(y))
    rect(xt(345),yt(y)-12,125/S,24,.9,fc="white")
    for xx in (365,390,415,440):
        line((xt(xx),yt(y)-11),(xt(xx+7),yt(y)+11),.3)
# Rear battery and motor housings, dashed hidden contour.
rect(xt(-364),yt(-115),190/S,230/S,.6,ls=HIDDEN)
for y in (-255,255):
    rect(xt(-315),yt(y)-5.8,116/S,11.6,.75,ls=HIDDEN)
line((xt(-475),yt(0)),(xt(475),yt(0)),.45,DIM,CENTER)
# Actual joystick cover approximate top outline; proposed lidar dotted.
polygon([(xt(96),yt(-310)),(xt(166),yt(-310)),
         (xt(181),yt(-275)),(xt(160),yt(-240)),
         (xt(96),yt(-240))],.7,fc="white")
circle(xt(121),yt(-273),2.2,.65)
for x in (145,154,163):circle(xt(x),yt(-275),.55,.4)
line((xt(165),yt(-255)),(xt(270),yt(-255)),.65,ls=HIDDEN)
line((xt(270),yt(-255)),(xt(270),yt(0)),.65,ls=HIDDEN)
circle(xt(270),yt(0),2.2,.65,ls=HIDDEN)
dh(xt(-475),xt(480),24,yt(-325),yt(-325),"950 PANJANG KESELURUHAN")
dh(xt(-250),xt(150),166,yt(225),yt(225),"400 KEDALAMAN DUDUKAN")
dv(yt(-325),yt(325),222,xt(480),xt(480),"650 LEBAR KESELURUHAN")
dv(yt(-225),yt(225),237,xt(150),xt(150),"450 LEBAR DUDUKAN")

# 05 UNDERSIDE / JOINT LAYOUT: deliberately larger than former mini-panel.
view_title(286,187,"05","RANGKA BAWAH & SAMBUNGAN")
xu=lambda x:371+x/S
yu=lambda y:101+y/S
for y in (-235,235):
    path([(xu(-355),yu(y)),(xu(180),yu(y)),
          (xu(250),yu(y-10 if y>0 else y+10))],1.4)
    path([(xu(-355),yu(y-15)),(xu(180),yu(y-15)),
          (xu(250),yu(y-25 if y>0 else y+25))],.55)
for x in (-300,-210,175,250):
    line((xu(x),yu(-235)),(xu(x),yu(235)),.95)
# X pair, center hinge, side attachment bolts.
line((xu(-270),yu(-220)),(xu(165),yu(220)),1.3)
line((xu(-270),yu(220)),(xu(165),yu(-220)),1.3)
pivot(xu(-52),yu(0))
for x in (-270,165):
    for y in (-220,220):bolt(xu(x),yu(y),1.0)
# Left/right independent drive chains and wheel footprints.
for y in (-290,290):
    rect(xu(-410),yu(y)-4.5,320/S,9,1.05,fc="white")
    rect(xu(-330),yu(y-42 if y>0 else y+20),125/S,22/S,.8,fc="white")
    pivot(xu(-250),yu(y))
# Castor swivels and footrest hinge separated as physical joints.
for y in (-245,245):
    rect(xu(138),yu(y)-4.4,200/S,8.8,.85,fc="white")
    pivot(xu(250),yu(y))
    circle(xu(250),yu(y),3.1,.5)
for y in (-160,160):
    line((xu(250),yu(y)),(xu(455),yu(y)),1.0)
    pivot(xu(250),yu(y))
# Estimated rear battery outer envelope, unmeasured mounting position.
rect(xu(-362),yu(-115),190/S,230/S,.55,ls=HIDDEN)
line((xu(-475),yu(0)),(xu(475),yu(0)),.35,DIM,CENTER)
dh(xu(-250),xu(250),24,yu(-290),yu(-245),"500 PIVOT–PIVOT")
note((xu(-52),yu(0)),(333,160),"PIVOT RANGKA LIPAT")
note((xu(-255),yu(-290)),(289,50),"MOTOR / REDUKTOR KIRI–KANAN")
note((xu(250),yu(245)),(450,162),"SWIVEL CASTER")
note((xu(250),yu(-160)),(450,50),"ENGSEL PIJAKAN")

# Small legend of line interpretation, not a design-notes box.
line((24,11),(40,11),.85)
text(43,11,"komponen terlihat",6.7)
line((95,11),(111,11),.65,ls=HIDDEN)
text(114,11,"komponen tidak terpasang / tersembunyi",6.7)
line((227,11),(243,11),.45,DIM,CENTER)
text(246,11,"sumbu",6.7)
text(572,11,"KY123  /  REVISI ORTOGRAFIS",6.7,ha="right")

fig.savefig(OUT/"mysella_ky123_gamtek_ortografis_v3.pdf",format="pdf")
fig.savefig(OUT/"mysella_ky123_gamtek_ortografis_v3.svg",format="svg")
fig.savefig(OUT/"mysella_ky123_gamtek_ortografis_v3.png",format="png",dpi=170)
print("saved")
