"""Orthographic accessory placement study for the user's Mysella KY123.

Known dimensions are user supplied. Blue hardware is a placement proposal;
its fabrication dimensions await the exact lidar model and armrest interface.
"""
from pathlib import Path
from math import cos, sin, pi

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle, FancyBboxPatch, FancyArrowPatch, Arc

OUT = Path("outputs")
OUT.mkdir(exist_ok=True)
plt.rcParams.update({"font.family":"DejaVu Sans", "font.size":8,
                     "svg.fonttype":"none", "pdf.fonttype":42})
fig = plt.figure(figsize=(16.54,11.69), facecolor="white")
ax = fig.add_axes([0,0,1,1])
ax.set_xlim(0,420); ax.set_ylim(0,297); ax.set_aspect("equal"); ax.axis("off")
K="#141414"; G="#626262"; B="#176B9A"; F="#EAF4F9"
DASH=(0,(4,2)); AXIS=(0,(8,2,1,2))

def ln(a,b,w=.8,c=K,ls="-",z=4):
    ax.plot((a[0],b[0]),(a[1],b[1]),lw=w,color=c,ls=ls,zorder=z,
            solid_capstyle="round")
def poly(p,w=.8,c=K,ls="-",z=4):
    ax.plot([t[0] for t in p],[t[1] for t in p],lw=w,color=c,ls=ls,zorder=z,
            solid_capstyle="round",solid_joinstyle="round")
def box(x,y,w,h,lw=.8,c=K,fc="none",ls="-",z=4):
    ax.add_patch(Rectangle((x,y),w,h,lw=lw,ec=c,fc=fc,ls=ls,zorder=z))
def roundbox(x,y,w,h,r,lw=.8,c=K,fc="none",ls="-",z=4):
    ax.add_patch(FancyBboxPatch((x,y),w,h,
        boxstyle=f"round,pad=0,rounding_size={r}",lw=lw,ec=c,fc=fc,ls=ls,zorder=z))
def circ(x,y,r,lw=.8,c=K,fc="none",ls="-",z=5):
    ax.add_patch(Circle((x,y),r,lw=lw,ec=c,fc=fc,ls=ls,zorder=z))
def txt(x,y,s,size=8,c=K,ha="left",rot=0,weight="normal"):
    ax.text(x,y,s,fontsize=size,color=c,ha=ha,va="center",rotation=rot,
            weight=weight,zorder=20)
def arrow(x,y,dx,dy,c=G):
    ax.add_patch(FancyArrowPatch((x+dx,y+dy),(x,y),arrowstyle="-|>",
                     mutation_scale=6,lw=.55,color=c,zorder=12))
def dimh(x1,x2,y,ref1,ref2,s):
    ln((x1,ref1),(x1,y+2),.45,G);ln((x2,ref2),(x2,y+2),.45,G)
    ln((x1,y),(x2,y),.55,G);arrow(x1,y,4,0);arrow(x2,y,-4,0)
    txt((x1+x2)/2,y+3.5,s,8,ha="center")
def dimv(y1,y2,x,ref1,ref2,s):
    ln((ref1,y1),(x+2,y1),.45,G);ln((ref2,y2),(x+2,y2),.45,G)
    ln((x,y1),(x,y2),.55,G);arrow(x,y1,0,4);arrow(x,y2,0,-4)
    txt(x-3.5,(y1+y2)/2,s,8,ha="center",rot=90)
def leader(p,q,label,c=G,ha="left"):
    ln(p,q,.55,c);circ(*p,.65,.4,c,fc=c)
    txt(q[0]+(2 if ha=="left" else -2),q[1]+1,label,7.8,c,ha=ha)

txt(18,283,"MYSELLA KY123",17,weight="bold")
txt(18,273,"DETAIL PENEMPATAN JOYSTICK DAN LiDAR 2D",10)
txt(401,278,"DIMENSI DALAM mm",8,ha="right")
ln((18,266),(402,266),.95)
ln((237,22),(237,260),.55,G)
ln((245,147),(402,147),.55,G)

# 01 PLAN: wheelchair front points down; the seated user's right is page left.
txt(22,255,"01  TAMPAK ATAS · DEPAN KE BAWAH",10,weight="bold")
cx=127; scale=5
xx=lambda mm: cx+mm/scale
yy=lambda mm: 218-mm/scale  # 0 = rear edge of seat, positive towards front
box(xx(-325),yy(925),650/scale,950/scale,.6,G)
for side in (-1,1):
    wx=xx(side*295)
    box(wx-5,yy(245),10,58,1,K,fc="white")
    for dy in range(8,56,10): ln((wx-5,yy(245)+dy),(wx+5,yy(245)+dy+2),.3,G)
    box(xx(side*245)-4.5,yy(800),9,30,.9,K,fc="white")
    circ(xx(side*245),yy(650),1.3,.5,K,fc="white")
# back fabric, seat fabric, armrest tubes and footrests.
box(xx(-215),yy(0),430/scale,5,1,K,fc="white")
box(xx(-225),yy(400),450/scale,400/scale,1.0,K,fc="white")
box(xx(-202),yy(375),404/scale,350/scale,.45,G)
for side in (-1,1):
    a=xx(side*240)
    ln((a,yy(15)),(a,yy(455)),1.65,K)
    ln((a-2.2,yy(20)),(a-2.2,yy(435)),.45,G)
    circ(a,yy(440),1.2,.5,K,fc="white")
    box(xx(side*160)-14,yy(920),28,8,.8,K,fc="white")
ln((cx,yy(-20)),(cx,yy(940)),.45,G,AXIS)
txt(cx+3,230,"SUMBU KURSI",7.7,G)
txt(127,180,"AREA PENGGUNA",8.4,G,ha="center")
txt(127,156,"DEPAN LUTUT",7.2,G,ha="center")
# Manual controller: visual proportions from the user's photos, no size claim.
roundbox(57,128,20,47,9.8,1.15,K,"white",z=10)
roundbox(59,130,16,43,7.8,.45,K,z=11)
circ(67,137,4.3,.8,K,"white",z=12)
circ(67,137,1.4,.65,K,"white",z=13)
for bx,by,bw in ((63,151,2.7),(71,151,2.7),(67,158,5),(67,165,5)):
    roundbox(bx-bw/2,by-1.4,bw,2.8,.9,.5,K,"white",z=13)
txt(63,151,"+",5.2,ha="center")
txt(71,151,"−",5.2,ha="center")
ln((67,131),(67,143),.35,G,AXIS)
leader((61,169),(28,190),"JOYSTICK ASLI",G)
# Estimated clamp, removable bridge and centerline sensor.
box(74,128,9,9,1.2,B,F,z=14)
circ(79,132.5,1.1,.75,B,"white",z=15)
for y in (130,134): ln((83,y),(127,y),1.35,B,DASH,z=15)
for x in (125,129): ln((x,130),(x,119),1.2,B,DASH,z=15)
roundbox(117,111,20,8,2,1.4,B,F,DASH,z=16)
circ(127,115,6.4,1.25,B,F,DASH,z=17)
circ(127,115,1.2,.7,B,"white",DASH,z=18)
leader((79,132),(31,112),"KLEM LEPAS PASANG",B)
leader((105,132),(45,99),"LENGAN PENOPANG",B)
leader((127,115),(165,108),"LiDAR 2D · POSISI ESTIMASI",B)
dimh(xx(-325),xx(325),54,yy(920),yy(920),"650 LEBAR KESELURUHAN")
dimh(xx(-225),xx(225),239,yy(0),yy(0),"450 LEBAR DUDUKAN")
dimv(yy(400),yy(0),218,xx(225),xx(225),"400 KEDALAMAN DUDUKAN")

# 02 RIGHT SIDE: the target sensor axis is user specified; hardware sizes are open.
txt(246,255,"02  TAMPAK SAMPING KANAN",10,weight="bold")
floor=168; zs=8.55
z=lambda mm:floor+mm/zs
ln((251,floor),(399,floor),.9,K)
cxr=280; cxf=363
circ(cxr,z(160),160/zs,1.1,K,"white")
circ(cxr,z(160),12.7,.45,G)
circ(cxf,z(100),100/zs,1.05,K,"white")
circ(cxf,z(100),5.5,.45,G)
poly([(267,z(405)),(340,z(405)),(340,z(415)),(267,z(415))],1.0,K)
poly([(270,z(405)),(270,236),(273,240)],1.2,K)
poly([(267,239),(270,242),(273,239),(276,242)],.75,K)
poly([(274,z(650)),(335,z(650)),(343,z(637))],2.5,K)
poly([(277,z(625)),(329,z(625)),(343,z(637))],.75,K)
# side guard, frame X, and a simple seated envelope.
poly([(271,z(406)),(341,z(406)),(346,z(395))],1.0,K)
poly([(273,z(407)),(333,z(259)),(279,z(247))],1.0,K)
poly([(280,z(247)),(330,z(406))],1.0,K)
ln((279,z(300)),(357,z(295)),1.0,K)
poly([(340,z(403)),(359,z(309)),(372,z(180))],.9,K)
box(291,z(410),37,28,.45,G,fc="#F7F7F7",ls=DASH)
txt(309.5,z(545),"AREA DADA",7.4,G,ha="center")
# actual joystick housing and estimated attachment.
roundbox(324,z(650),26,7,3,.9,K,"white",z=10)
ax.add_patch(Arc((337,z(650)),26,5,theta1=180,theta2=360,ec=K,lw=.9,zorder=11))
ln((334,z(657)),(334,z(706)),.9,K)
circ(334,z(717),2,.75,K,"white")
box(348,z(648),8,7,1.0,B,F,DASH,z=12)
ln((356,z(675)),(373,z(675)),1.3,B,DASH,z=12)
roundbox(371,z(675)-6,11,12,2,1.25,B,F,DASH,z=13)
ln((376.5,z(649)),(376.5,z(692)),.45,G,AXIS)
txt(376,259,"LiDAR 2D",7.8,B,ha="center")
dimv(floor,z(675),395,378,378,"675 NOMINAL")
txt(252,176,"LANTAI",7.4,G)
txt(246,158,"TARGET KETINGGIAN LiDAR: 650–700",8.4,B)

# 03 Mount concept at an enlarged scale: conceptual interface only.
txt(246,137,"03  DETAIL SAMBUNGAN · ESTIMASI",10,weight="bold")
txt(250,123,"LENGAN KANAN & PLAT KONTROL",8,G)
roundbox(250,71,130,14,6,1.3,K,"white")
roundbox(259,85,54,22,9,1.1,K,"white")
ln((265,101),(307,101),.4,G)
circ(278,96,4.8,.8,K,"white")
circ(278,96,1.6,.55,K,"white")
for bx,by in ((295,96),(301,96),(298,91),(298,87)):
    roundbox(bx-1.6,by-1,3.2,2,.7,.45,K,"white")
box(314,81,14,16,1.35,B,F,DASH,z=12)
circ(321,89,2.1,.9,B,"white",DASH,z=13)
box(328,86,46,6,1.3,B,F,DASH,z=12)
poly([(373,86),(379,89),(373,92)],1.2,B,DASH,z=13)
box(338,79,9,4,.85,B,F,DASH,z=13)
ln((342,79),(358,67),.9,B,DASH,z=13)
box(358,64,9,6,1.0,B,F,DASH,z=13)
leader((321,89),(287,56),"KLEM / PENGUNCI LEPAS PASANG",B)
leader((361,67),(325,44),"KONEKTOR KABEL",B)
txt(250,27,"BIRU PUTUS PUTUS = PENEMPATAN USULAN; UKURAN MODUL & BRACKET BELUM DIUKUR",7.5,B)

ln((18,14),(35,14),1.1,K)
txt(39,14,"komponen berdasarkan foto",7.5)
ln((160,14),(177,14),1.15,B,DASH)
txt(181,14,"komponen estimasi",7.5,B)
ln((293,14),(310,14),.45,G,AXIS)
txt(314,14,"sumbu",7.5)

fig.savefig(OUT/"mysella_ky123_detail_joystick_lidar_v5.pdf")
fig.savefig(OUT/"mysella_ky123_detail_joystick_lidar_v5.svg")
fig.savefig(OUT/"mysella_ky123_detail_joystick_lidar_v5.png",dpi=180)
print("saved")
