import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle, Polygon, FancyArrowPatch, Arc
import numpy as np
from pathlib import Path

OUT=Path('outputs'); OUT.mkdir(exist_ok=True)
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':7,'svg.fonttype':'none','pdf.fonttype':42})
fig=plt.figure(figsize=(16.54,11.69),facecolor='white')
ax=fig.add_axes([0,0,1,1]); ax.set_xlim(0,420); ax.set_ylim(0,297); ax.set_aspect('equal'); ax.axis('off')
K='#1b2a35'; M='#697b86'; B='#0f6382'; LIGHT='#e7eff2'; DASH=(0,(4,3))
def line(x1,y1,x2,y2,c=K,w=.7,ls='-'): ax.plot([x1,x2],[y1,y2],color=c,lw=w,ls=ls,solid_capstyle='round')
def text(x,y,s,size=7,ha='left',va='center',color=K,weight='normal',rotation=0): ax.text(x,y,s,fontsize=size,ha=ha,va=va,color=color,weight=weight,rotation=rotation)
def rect(x,y,w,h,c=K,lw=.7,fill=False,fc='white'): ax.add_patch(Rectangle((x,y),w,h,ec=c,fc=fc if fill else 'none',lw=lw))
def circ(x,y,r,c=K,lw=.8,fill=False,fc='white'): ax.add_patch(Circle((x,y),r,ec=c,fc=fc if fill else 'none',lw=lw))
def dim_h(x1,x2,y,anchor_y,label):
 line(x1,anchor_y,x1,y+3,M,.4);line(x2,anchor_y,x2,y+3,M,.4)
 line(x1,y,x2,y,M,.45)
 for x,d in [(x1,1),(x2,-1)]:
  ax.add_patch(FancyArrowPatch((x+4*d,y),(x,y),arrowstyle='-|>',mutation_scale=6,color=M,lw=.5))
 text((x1+x2)/2,y+3,label,6.5,'center',color=K)
def dim_v(y1,y2,x,anchor_x,label):
 line(anchor_x,y1,x-3,y1,M,.4);line(anchor_x,y2,x-3,y2,M,.4)
 line(x,y1,x,y2,M,.45)
 for y,d in [(y1,1),(y2,-1)]: ax.add_patch(FancyArrowPatch((x,y+4*d),(x,y),arrowstyle='-|>',mutation_scale=6,color=M,lw=.5))
 text(x-3,(y1+y2)/2,label,6.5,'center',rotation=90)
def callout(x,y,tx,ty,label): line(x,y,tx,ty,M,.4);circ(x,y,.65,M,.4,True,M);text(tx+1,ty+1,label,6.3)
def title(x,y,n,s): text(x,y,n+'  '+s,9,weight='bold');line(x,y-3,x+118,y-3,B,1)
# Sheet frame/header
rect(7,7,406,283,K,.9); line(7,278,413,278,K,.8)
text(13,287,'MYSELLA KY123  |  RANCANGAN STRUKTUR DAN DUDUKAN LIDAR',14,weight='bold')
text(407,287,'LEMBAR 01 / 01',7,ha='right')
text(13,281.5,'Draft konseptual untuk diskusi teknis - bukan gambar fabrikasi',7,color=M)
# side view x=95+x/7.5, y=140+z/7.5
S=7.5
sx=lambda x:95+x/S
sz=lambda z:140+z/S
title(20,271,'A','TAMPAK SAMPING KANAN')
# ground
line(22,140,169,140,M,.45)
# wheels
circ(sx(-280),sz(160),160/S,K,1.1);circ(sx(-280),sz(160),105/S,K,.65)
circ(sx(300),sz(102),102/S,K,1.1);circ(sx(300),sz(102),43/S,K,.6)
# fender
ax.add_patch(Arc((sx(-280),sz(160)),360/S,355/S,theta1=15,theta2=165,ec=K,lw=1.4))
# frame rails
for a,b in [((-385,245),(340,245)),((-340,470),(290,470)),((-340,245),(-340,905)),((305,245),(305,680)),((-340,730),(200,730)),((305,245),(445,115)),((-340,450),(250,260))]:
 line(sx(a[0]),sz(a[1]),sx(b[0]),sz(b[1]),K,1.3)
# seat/back fabric
rect(sx(-310),sz(490),460/S,20/S,K,.7,True,LIGHT)
line(sx(-330),sz(535),sx(-330),sz(885),K,3)
# handle and armrest
line(sx(-340),sz(905),sx(-465),sz(920),K,1.5)
line(sx(-280),sz(750),sx(180),sz(750),K,5)
# footplate
rect(sx(365),sz(85),115/S,17/S,K,.8,True,LIGHT)
# battery/motors outlines
rect(sx(-420),sz(205),180/S,150/S,K,.8,True,LIGHT)
circ(sx(-300),sz(220),45/S,M,.6)
# lidar mount from right arm in projection
line(sx(135),sz(750),sx(300),sz(675),B,1.7)
rect(sx(285),sz(662),62/S,16/S,B,.8,True,LIGHT)
rect(sx(292),sz(675),48/S,32/S,K,.8,True,LIGHT)
# cog placeholder
circ(sx(-45),sz(380),3,B,.7);line(sx(-45)-5,sz(380),sx(-45)+5,sz(380),B,.5);line(sx(-45),sz(380)-5,sx(-45),sz(380)+5,B,.5)
callout(sx(-45),sz(380),108,183,'CoG ilustratif - perlu ukur')
callout(sx(-330),sz(270),24,160,'Aki rendah, dekat gandar')
callout(sx(315),sz(700),108,253,'Lidar di tengah depan')
dim_h(sx(-470),sx(480),129,140,'950 *')
dim_h(sx(-280),sx(300),119,140,'580 REF')
dim_v(sz(0),sz(320),177,sx(-280),'Ø320 *')
dim_v(sz(0),sz(675),186,sx(320),'650-700 TARGET')
# front view centered x 236, y same
fx=lambda y:236+y/S
title(195,271,'B','TAMPAK DEPAN')
line(190,140,286,140,M,.45)
for yy in (-290,290): circ(fx(yy),sz(160),160/S,K,1.1)
for yy in (-230,230): circ(fx(yy),sz(102),102/S,K,1.0)
# upright and seat
for yy in (-225,225):line(fx(yy),sz(215),fx(yy),sz(750),K,1.25)
rect(fx(-225),sz(490),450/S,20/S,K,.8,True,LIGHT)
rect(fx(-200),sz(545),400/S,315/S,K,1,True,LIGHT)
rect(fx(-170),sz(570),340/S,260/S,B,.7,True,'#e8f3f7')
# crossbars and braces
line(fx(-225),sz(280),fx(225),sz(280),K,1)
line(fx(-210),sz(285),fx(210),sz(465),M,1)
line(fx(210),sz(285),fx(-210),sz(465),M,1)
# arm pads
for yy in (-225,225):rect(fx(yy)-3,sz(730),6,4,K,.7,True,LIGHT)
# right joystick and lidar center
rect(fx(-310)-4,sz(750),11,6,K,.7,True,LIGHT)
line(fx(-310),sz(756),fx(-310),sz(797),K,1)
line(fx(-225),sz(755),fx(0),sz(680),B,1.7)
rect(fx(0)-4,sz(667),8,4,B,.7,True,LIGHT)
rect(fx(0)-3,sz(671),6,5,K,.7,True,LIGHT)
line(fx(0),sz(675)-2,fx(0),sz(675)+10,M,.3,DASH)
# front dimensions
_dimy=125
dim_h(fx(-325),fx(325),_dimy,140,'650 *')
dim_h(fx(-225),fx(225),116,sz(490),'450 * dudukan')
dim_h(fx(-200),fx(200),259,sz(860),'400 * sandaran')
callout(fx(0),sz(682),249,243,'Sumbu lidar')
# top view x same as side, y=72+y/7.5
title(20,114,'C','TAMPAK ATAS')
ty=lambda y:65+y/S
rect(sx(-470),ty(-325),950/S,650/S,K,.8)
# wheels
for yy in (-290,290):rect(sx(-440),ty(yy)-4,320/S,8,K,.8,True,LIGHT)
for yy in (-230,230):rect(sx(200),ty(yy)-2.5,200/S,5,K,.8,True,LIGHT)
# seat/back/arms
rect(sx(-310),ty(-225),460/S,450/S,K,.8,True,LIGHT)
rect(sx(-335),ty(-200),18/S,400/S,K,.9,True,'#d4e6ef')
for yy in (-225,225): rect(sx(-280),ty(yy)-3.5,480/S,7,K,.7,True,LIGHT)
# battery and footplate
rect(sx(-430),ty(-140),150/S,280/S,M,.7,True,'#f2f4f5')
rect(sx(365),ty(-210),115/S,420/S,K,.7,True,LIGHT)
# right arm = negative y, mount to center
line(sx(130),ty(-225),sx(265),ty(-225),B,1.8)
line(sx(265),ty(-225),sx(300),ty(0),B,1.8)
circ(sx(300),ty(0),5,B,.8,True,LIGHT)
rect(sx(220),ty(-310),70/S,70/S,K,.7,True,LIGHT)
callout(sx(300),ty(0),119,92,'Lidar pusat')
callout(sx(225),ty(-225),105,39,'Mount lepas-pasang')
dim_h(sx(-470),sx(480),13,ty(-325),'950 *')
dim_v(ty(-325),ty(325),174,sx(480),'650 *')
# detail D right panel
title(300,271,'D','DETAIL DUDUKAN LIDAR - KONSEP')
rect(303,154,104,108,M,.45)
text(310,250,'Tampak depan, skematis',7,color=M)
# right arm to center diagram
line(315,178,315,226,K,2.4)
rect(306,225,20,5,K,.9,True,LIGHT)
rect(310,210,12,10,B,.8,True,'#e8f3f7')
line(322,215,368,215,B,2.1)
line(368,215,368,225,B,1.4)
rect(360,225,16,3,B,.7,True,LIGHT)
rect(363,228,10,9,K,.8,True,LIGHT)
text(316,201,'Rangka armrest kanan',6.5)
callout(316,215,325,241,'Klem + pengunci')
callout(345,215,331,189,'Batang penyangga')
callout(368,232,357,246,'Lidar 2D')
text(310,169,'Pasang setelah pengguna duduk.',7)
text(310,160,'Kabel mengikuti batang; konektor lepas.',6.5,color=M)
# notes bottom right
rect(294,35,113,109,M,.45)
text(300,136,'CATATAN PERANCANGAN',8,weight='bold')
line(300,132,401,132,B,.8)
notes=[
'1. Acuan: sketsa dan foto unit pengguna.',
'2. * ukuran dikonfirmasi; REF perkiraan.',
'3. CoG: kondisi kosong dan berpengguna',
'   harus dihitung dan diuji pada unit asli.',
'4. Massa/posisi aki dan motor, wheelbase,',
'   serta track harus diverifikasi.',
'5. Aki dan dua motor rendah di belakang.',
'6. Joystick di armrest kanan pengguna.',
'7. Lidar di tengah depan; z target 650-700.',
'8. Pasang dudukan setelah pengguna duduk.',
'9. Klem, pengunci, konektor kabel lepas.',
'10. Scan belakang mungkin terhalang.',
]
for i,s in enumerate(notes):text(300,126-i*7.6,s,6.7)
# title block
rect(294,13,113,17,K,.7)
line(362,13,362,30,K,.5);line(384,13,384,30,K,.5)
text(299,24,'GAMBAR KONSEP',7,weight='bold');text(299,18,'KY123-LDR-01 / Rev A',6.5)
text(373,24,'A3',7,ha='center',weight='bold');text(373,18,'NTS',6.5,ha='center')
text(395,24,'mm',7,ha='center',weight='bold');text(395,18,'1/1',6.5,ha='center')
fig.savefig(OUT/'mysella_ky123_blueprint_draft.pdf',format='pdf')
fig.savefig(OUT/'mysella_ky123_blueprint_draft.svg',format='svg')
fig.savefig(OUT/'mysella_ky123_blueprint_draft.png',format='png',dpi=180)
print('saved')
