"""Review-only KY123 geometry proposal. Does not read or modify the SDF."""

from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle, Polygon, FancyBboxPatch, Arc

OUT = Path(__file__).resolve().parents[1] / "outputs"
OUT.mkdir(exist_ok=True)
NAME = "ky123_konsep_rangka_depan_lidar_v1"
INK = "#1c2328"
TUBE = "#8c7658"
BLUE = "#1177b9"
BLUE_FILL = "#dcecf7"
SOFT = "#69777f"
PALE = "#d7dee2"

plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 8,
                     "svg.fonttype": "none", "pdf.fonttype": 42})
fig = plt.figure(figsize=(17, 10.4), facecolor="white")
fig.text(.038, .965, "MYSELLA KY123  |  KONSEP REVISI GEOMETRI", fontsize=20, weight="bold", color=INK)
fig.text(.038, .932, "Visual awal untuk ditinjau  ·  belum diterapkan pada model Gazebo", fontsize=10, color=SOFT)
fig.text(.961, .951, "SATUAN: mm", ha="right", fontsize=9, color=SOFT)
fig.add_artist(plt.Line2D([.038, .962], [.915, .915], transform=fig.transFigure, color=INK, lw=1.1))


def setup(ax, xlim, ylim):
    ax.set_xlim(*xlim); ax.set_ylim(*ylim)
    ax.set_aspect("equal", adjustable="box")
    ax.axis("off")


def ln(ax, points, color=INK, lw=1.2, ls="-", z=4):
    xx, yy = zip(*points)
    ax.plot(xx, yy, color=color, lw=lw, ls=ls, solid_capstyle="round", solid_joinstyle="round", zorder=z)


def wheel(ax, x, z, r, big=False):
    ax.add_patch(Circle((x,z), r, facecolor="white", edgecolor=INK, lw=1.6, zorder=6))
    ax.add_patch(Circle((x,z), r-12, fill=False, edgecolor=INK, lw=.65, zorder=7))
    ax.add_patch(Circle((x,z), r*.66 if big else r*.52, fill=False, edgecolor=SOFT, lw=.7, zorder=7))
    ax.add_patch(Circle((x,z), 23 if big else 13, facecolor="white", edgecolor=INK, lw=1.0, zorder=8))
    if big:
        import math
        for k in range(5):
            t = 2*math.pi*k/5
            ln(ax, [(x+24*math.cos(t),z+24*math.sin(t)),(x+99*math.cos(t),z+99*math.sin(t))], SOFT, 2.2, z=8)


def dim_h(ax, x1, x2, y, text, ext_y):
    for x in (x1,x2): ln(ax, [(x,ext_y),(x,y-5)], SOFT, .65, z=2)
    ax.annotate("", (x1,y), (x2,y), arrowprops={"arrowstyle":"<->", "color":SOFT, "lw":.8})
    ax.text((x1+x2)/2,y+10,text,ha="center",va="bottom",color=SOFT,fontsize=8,
            bbox=dict(facecolor="white",edgecolor="none",pad=1.5))


def dim_v(ax, y1, y2, x, text, ext_x):
    for y in (y1,y2): ln(ax, [(ext_x,y),(x+5,y)], SOFT, .65, z=2)
    ax.annotate("", (x,y1), (x,y2), arrowprops={"arrowstyle":"<->", "color":SOFT, "lw":.8})
    ax.text(x+10,(y1+y2)/2,text,rotation=90,va="center",ha="left",color=SOFT,fontsize=8,
            bbox=dict(facecolor="white",edgecolor="none",pad=1.5))


def pivot(ax, x, z, color=INK):
    ax.add_patch(Circle((x,z),8,facecolor="white",edgecolor=color,lw=1.2,zorder=10))
    ax.add_patch(Circle((x,z),2,facecolor=color,edgecolor="none",zorder=11))


# Side elevation: true approved pivot delta, structural attachments, split footrest.
ax = fig.add_axes([.033,.387,.595,.502])
setup(ax,(-555,670),(-155,1000))
ax.text(-510,970,"01   TAMPAK SAMPING KANAN · USULAN",fontsize=12,weight="bold",color=INK)
ln(ax,[(-500,0),(580,0)],SOFT,.8,z=1)
wheel(ax,-250,160,160,True)
wheel(ax,230,100,100)

# Rear tube, seat and crossed folding brace.
ln(ax,[(-270,400),(-270,872),(-290,900),(-465,900)],TUBE,4.0)
ln(ax,[(-455,900),(-475,900)],INK,8.0)
ln(ax,[(-365,250),(-315,230),(125,230),(210,265),(250,280)],TUBE,4.1)
ln(ax,[(-270,400),(155,400)],TUBE,3.5)
ln(ax,[(-250,400),(145,235)],INK,2.0)
ln(ax,[(-285,235),(145,400)],INK,2.0)
pivot(ax,-35,320)
ax.add_patch(Rectangle((-257,402),409,23,facecolor=BLUE_FILL,edgecolor=INK,lw=1.0,zorder=5))
ax.add_patch(Rectangle((-266,430),20,414,facecolor=BLUE_FILL,edgecolor=INK,lw=1.0,zorder=5))
ax.add_patch(Polygon([(-220,631),(139,631),(185,580),(182,550),(-210,550)],closed=True,
                     facecolor="#f4f5f5",edgecolor=INK,lw=1.1,zorder=5))
ln(ax,[(-221,650),(175,650)],INK,7.0,z=6)
ln(ax,[(155,405),(155,550)],TUBE,3.4,z=5)
ax.text(92,496,"penopang\narmrest",fontsize=7.4,color=SOFT,ha="center")

# Front chassis bearing is integral to the chassis; caster fork swivels below.
ln(ax,[(210,265),(250,280)],TUBE,4.3,z=8)
ax.add_patch(Rectangle((235,262),30,36,facecolor="#f2f2ef",edgecolor=INK,lw=1.3,zorder=9))
pivot(ax,250,280)
ln(ax,[(250,269),(248,190),(230,100)],INK,3.0,z=8)
ln(ax,[(264,263),(261,185),(241,100)],INK,1.5,z=8)
ax.annotate("dudukan caster tersambung\nke pipa rangka",xy=(250,280),xytext=(370,390),
            arrowprops=dict(arrowstyle="-",color=SOFT,lw=.75),fontsize=8,color=SOFT)

# Footrest support follows the side reference rather than rising vertically.
ln(ax,[(235,278),(315,248),(365,104)],INK,2.6,z=8)
ax.add_patch(Polygon([(356,78),(477,78),(477,101),(366,101)],closed=True,
                     facecolor="#e8eaeb",edgecolor=INK,lw=1.3,zorder=9))
ax.text(360,134,"pijakan",fontsize=7.6,color=SOFT)
ax.add_patch(Rectangle((-373,230),105,105,facecolor="none",edgecolor=SOFT,lw=.8,ls="--",zorder=3))
ax.add_patch(Rectangle((-330,125),115,64,facecolor="#c7ccce",edgecolor=INK,lw=.8,zorder=3))

# Joystick plate and contiguous detachable lidar arm.
ax.add_patch(FancyBboxPatch((147,651),94,30,boxstyle="round,pad=0,rounding_size=8",
                            facecolor=INK,edgecolor=INK,zorder=9))
ln(ax,[(182,681),(182,716)],INK,2.0,z=10)
ax.add_patch(Circle((182,723),9,facecolor=INK,zorder=10))
ax.add_patch(Rectangle((214,650),24,30,facecolor=BLUE_FILL,edgecolor=BLUE,lw=1.4,zorder=10))
ln(ax,[(226,665),(355,675)],BLUE,3.0,z=9)
ax.add_patch(Circle((355,675),18,facecolor=BLUE_FILL,edgecolor=BLUE,lw=1.5,zorder=10))
pivot(ax,226,665,BLUE)
ax.annotate("plat joystick + klem lepas-pasang",xy=(226,665),xytext=(335,810),
            arrowprops=dict(arrowstyle="-",color=BLUE,lw=.8),fontsize=8,color=BLUE)

# Geometric datum with axes made explicit.
pivot(ax,-250,340)
ln(ax,[(-250,160),(-250,340)],SOFT,.65,"--",2)
ln(ax,[(250,280),(250,100)],SOFT,.65,"--",2)
dim_h(ax,-250,250,-84,"500 horizontal antarpivot",280)
dim_v(ax,280,340,515,"60 vertikal",250)
dim_v(ax,0,675,575,"675 pusat LiDAR",355)
ax.text(360,930,"DEPAN →",fontsize=8,color=SOFT)


# Front view: no floating upper posts above the caster.
ax = fig.add_axes([.655,.40,.315,.48])
setup(ax,(-390,390),(-110,960))
ax.text(-367,930,"02   TAMPAK DEPAN",fontsize=12,weight="bold",color=INK)
ln(ax,[(-365,0),(365,0)],SOFT,.8,z=1)
for s in (-1,1):
    y=s*295
    ax.add_patch(Rectangle((y-29,0),58,320,facecolor="#26292a",edgecolor=INK,lw=1.0,zorder=3))
    cy=s*235
    ax.add_patch(Rectangle((cy-32,0),64,200,facecolor="#252a2c",edgecolor=INK,lw=1.1,zorder=7))
    ln(ax,[(s*225,245),(s*245,280)],TUBE,3.5,z=7)
    ax.add_patch(Rectangle((s*245-18,263),36,35,facecolor="#f1f2f1",edgecolor=INK,lw=1.0,zorder=8))
    ln(ax,[(s*245,280),(s*235,175)],INK,2.2,z=8)
    ln(ax,[(s*225,235),(s*225,400)],TUBE,3.5,z=6)
    ln(ax,[(s*225,405),(s*225,630)],INK,2.0,z=6)
    ln(ax,[(s*225,650),(s*285,650)],INK,6,z=7)
    ax.add_patch(Rectangle((s*155-53,74),106,20,facecolor="#e6e8e8",edgecolor=INK,lw=.9,zorder=9))
ln(ax,[(-225,240),(225,240)],TUBE,3.4,z=5)
ln(ax,[(-225,400),(225,400)],TUBE,3.4,z=5)
ln(ax,[(-220,390),(220,235)],INK,1.7,z=5)
ln(ax,[(220,390),(-220,235)],INK,1.7,z=5)
ax.add_patch(Rectangle((-225,405),450,23,facecolor=BLUE_FILL,edgecolor=INK,lw=1,zorder=6))
ax.add_patch(Rectangle((-200,430),400,420,facecolor=BLUE_FILL,edgecolor=INK,lw=1,zorder=4))
ln(ax,[(-225,430),(-225,875)],TUBE,3.3,z=5)
ln(ax,[(225,430),(225,875)],TUBE,3.3,z=5)
ln(ax,[(-225,875),(225,875)],TUBE,3.3,z=5)
ax.add_patch(Circle((0,675),18,facecolor=BLUE_FILL,edgecolor=BLUE,lw=1.5,zorder=10))
ln(ax,[(245,665),(0,675)],BLUE,2.3,z=9)
ax.add_patch(Rectangle((225,650),40,30,facecolor=INK,zorder=9))
ax.text(0,721,"LiDAR di sumbu tengah",color=BLUE,fontsize=8,ha="center")
ax.text(0,-46,"Caster ditopang rangka kiri dan kanan",fontsize=8,color=SOFT,ha="center")


# Plan view with explicit user-right side (negative Y).
ax = fig.add_axes([.04,.06,.585,.29])
setup(ax,(-500,570),(-375,380))
ax.text(-485,342,"03   TAMPAK ATAS · SAMBUNGAN KANAN KE TENGAH",fontsize=11.2,weight="bold",color=INK)
ax.add_patch(Rectangle((-250,-225),400,450,facecolor=BLUE_FILL,edgecolor=INK,lw=1.1,zorder=3))
ax.add_patch(Rectangle((-280,-200),22,400,facecolor="#d8e6ee",edgecolor=INK,lw=.9,zorder=4))
for y in (-295,295):
    ax.add_patch(Rectangle((-410,y-30),320,60,facecolor="#292c2e",edgecolor=INK,lw=1,zorder=2))
for y in (-230,230):
    ax.add_patch(Circle((230,y),38,facecolor="#252b2e",edgecolor=INK,lw=1,zorder=3))
    ln(ax,[(-200,y),(150,y),(250,y)],TUBE,3,z=4)
for y in (-155,155):
    ax.add_patch(Rectangle((355,y-55),122,110,facecolor="#e8eaeb",edgecolor=INK,lw=1,zorder=3))
ax.add_patch(FancyBboxPatch((95,-320),165,85,boxstyle="round,pad=0,rounding_size=25",
                            facecolor=INK,edgecolor=INK,zorder=6))
ax.add_patch(Rectangle((225,-273),37,52,facecolor=BLUE_FILL,edgecolor=BLUE,lw=1.3,zorder=7))
ln(ax,[(245,-245),(332,-170),(350,0)],BLUE,3,z=8)
ax.add_patch(Circle((350,0),23,facecolor=BLUE_FILL,edgecolor=BLUE,lw=1.5,zorder=9))
ln(ax,[(-470,0),(500,0)],SOFT,.65,"--",1)
ax.text(53,-348,"KANAN PENGGUNA / JOYSTICK",color=SOFT,fontsize=7.8)
ax.text(400,22,"LiDAR",color=BLUE,fontsize=8)
ax.text(337,325,"DEPAN →",color=SOFT,fontsize=8)


# Connection detail and agreed geometry summary.
ax = fig.add_axes([.655,.055,.315,.29])
setup(ax,(0,100),(0,100))
ax.text(0,97,"04   DETAIL KONSEP SAMBUNGAN",fontsize=11.2,weight="bold",color=INK)
ln(ax,[(9,25),(9,82)],TUBE,3)
ln(ax,[(9,72),(47,72)],INK,7)
ax.add_patch(FancyBboxPatch((31,70),20,9,boxstyle="round,pad=0,rounding_size=2",
                            facecolor=INK,edgecolor=INK,zorder=5))
ax.add_patch(Rectangle((44,67),8,12,facecolor=BLUE_FILL,edgecolor=BLUE,lw=1.1,zorder=6))
ln(ax,[(48,70),(72,70),(78,77)],BLUE,2.5,z=6)
ax.add_patch(Circle((79,78),4,facecolor=BLUE_FILL,edgecolor=BLUE,lw=1.2,zorder=7))
ax.text(9,16,"armrest kanan",fontsize=7.7,color=SOFT,ha="center")
ax.text(38,57,"plat joystick",fontsize=7.7,color=SOFT,ha="center")
ax.text(56,50,"klem",fontsize=7.7,color=BLUE,ha="center")
ax.text(82,61,"LiDAR",fontsize=7.7,color=BLUE,ha="center")
ax.text(5,6,"Modul dilepas-pasang setelah pengguna duduk",fontsize=7.4,color=BLUE)

fig.add_artist(plt.Line2D([.038,.962],[.035,.035],transform=fig.transFigure,color=PALE,lw=.8))
fig.text(.04,.012,"Hitam: komponen kursi    ·    Cokelat: pipa rangka    ·    Biru: modul LiDAR lepas-pasang    ·    Visual konseptual, bukan hasil ukur unit fisik",fontsize=8,color=SOFT)
for ext in ("png","svg","pdf"):
    fig.savefig(OUT/f"{NAME}.{ext}",dpi=220,facecolor="white",bbox_inches="tight",pad_inches=.14)
print(OUT/f"{NAME}.png")
