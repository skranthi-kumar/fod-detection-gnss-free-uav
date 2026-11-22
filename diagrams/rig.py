import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon, FancyBboxPatch, Circle
import numpy as np
C_VEH="#9aa4ad"; C_FR="#3b4a5a"; C_POD="#1f6fb2"; C_FP="#f2b134"; C_ANT="#c0392b"
fig,(ax1,ax2)=plt.subplots(1,2,figsize=(16,6.5),gridspec_kw={'width_ratios':[1.15,1]})
# ---- SIDE VIEW ----
ax=ax1; ax.set_title("Side view (to scale, metres)",fontsize=13,weight="bold")
ax.axhline(0,color="k",lw=1.5); ax.fill_between([-6,4],-0.15,0,color="#cfcfcf")
ax.add_patch(Rectangle((-5.0,0.35),4.5,1.4,fc=C_VEH,ec="k"))          # body
ax.add_patch(Rectangle((-2.3,1.75),1.8,0.8,fc=C_VEH,ec="k"))          # cab
for x in (-4.2,-1.3): ax.add_patch(Circle((x,0.35),0.35,fc="#333"))
ax.text(-2.75,1.0,"Inspection vehicle\n(model TBD)",ha="center",fontsize=9)
ax.add_patch(Rectangle((-1.9,1.9),0.9,0.45,fc="#ffffff",ec="k")); ax.text(-1.45,2.12,"L4 + NIC\n(cab)",ha="center",va="center",fontsize=7)
ax.plot([-1.4,-1.4],[2.55,2.85],color=C_ANT,lw=2); ax.add_patch(Circle((-1.4,2.9),0.08,fc=C_ANT)); ax.text(-1.25,2.95,"RTK GNSS\nantenna",fontsize=8,color=C_ANT)
ax.plot([-0.5,-0.5,1.5],[1.2,2.55,2.55],color=C_FR,lw=4)              # boom
ax.add_patch(Rectangle((1.35,2.4),0.3,0.3,fc=C_POD,ec="k")); ax.text(1.75,2.6,"Camera pod\n(colour + mono,\nstrobe bars, IMU)",fontsize=8)
ax.add_patch(Polygon([[1.5,2.4],[1.5-1.26,0],[1.5+1.26,0]],fc=C_FP,alpha=0.35,ec=C_FP))
ax.annotate("",xy=(3.1,0),xytext=(3.1,2.4),arrowprops=dict(arrowstyle="<->")); ax.text(3.15,1.2,"2.4 m",fontsize=10)
ax.annotate("",xy=(0.24,-0.35),xytext=(2.76,-0.35),arrowprops=dict(arrowstyle="<->")); ax.text(1.5,-0.6,"footprint 2.52 m along track",ha="center",fontsize=9)
ax.text(1.5,1.0,"31° half-angle\n(38.8° corner)",ha="center",fontsize=8)
ax.annotate("travel → 30 km/h",xy=(3.8,3.3),fontsize=10,ha="right")
ax.plot([-1.4,1.5],[2.9,2.55],ls=":",color=C_ANT); ax.text(0.0,2.95,"lever arm (surveyed)",fontsize=8,color=C_ANT)
ax.text(0.24,0.08,"◀ imaged before\nthe wheels arrive",fontsize=8)
ax.set_xlim(-5.5,4); ax.set_ylim(-0.9,3.6); ax.set_aspect("equal"); ax.axis("off")
# ---- TOP VIEW ----
ax=ax2; ax.set_title("Top view (to scale, metres)",fontsize=13,weight="bold")
ax.add_patch(Rectangle((-4.0,-1.25),4.0,2.5,fc=C_VEH,ec="k")); ax.text(-2,0,"Vehicle ~2.5 m wide\n(width TBD)",ha="center",va="center",fontsize=9)
ax.add_patch(Rectangle((0,-1.55),0.1,3.1,fc=C_FR)); ax.text(0.15,1.75,"frame ~3.1 m (≤ 3.6 m)",fontsize=8)
ax.plot([-0.0,0.0],[-0.3,0.3],color=C_FR,lw=6)
for y in (-1.39,1.39):
    ax.add_patch(Rectangle((1.5-1.26,y-1.46),2.52,2.92,fc=C_FP,alpha=0.35,ec=C_FP))
    ax.add_patch(Rectangle((1.35,y-0.15),0.3,0.3,fc=C_POD,ec="k"))
    ax.plot([0.05,1.35],[y,y],color=C_FR,lw=3)
ax.annotate("",xy=(3.25,-2.85),xytext=(3.25,2.85),arrowprops=dict(arrowstyle="<->")); ax.text(3.3,0,"swath\n~5.7 m",fontsize=10,va="center")
ax.annotate("",xy=(1.5,-1.39),xytext=(1.5,1.39),arrowprops=dict(arrowstyle="<->",color=C_POD)); ax.text(1.55,0.55,"pods 2.78 m\napart",fontsize=8,color=C_POD)
ax.text(1.5,-0.02,"15 cm overlap",fontsize=7,ha="center")
ax.text(0.3,-2.75,"each footprint 2.92 × 2.52 m @ 0.548 mm/px",fontsize=8)
ax.annotate("travel →",xy=(3.6,3.2),fontsize=10,ha="right")
ax.set_xlim(-4.3,4.0); ax.set_ylim(-3.2,3.5); ax.set_aspect("equal"); ax.axis("off")
plt.tight_layout(); plt.savefig("../figures/r1_rig.png",dpi=140)

# ---- ARCHITECTURE ----
fig,ax=plt.subplots(figsize=(15,6.2)); ax.axis("off"); ax.set_xlim(0,15); ax.set_ylim(0,6.2)
def box(x,y,w,h,t,fc="#eef3f8",ec="#3b4a5a",fs=9):
    ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle="round,pad=0.05",fc=fc,ec=ec)); ax.text(x+w/2,y+h/2,t,ha="center",va="center",fontsize=fs)
def arr(x1,y1,x2,y2,t="",c="k"):
    ax.annotate("",xy=(x2,y2),xytext=(x1,y1),arrowprops=dict(arrowstyle="->",color=c,lw=1.4))
    if t: ax.text((x1+x2)/2,(y1+y2)/2+0.12,t,fontsize=8,ha="center",color=c)
ax.text(1.6,5.9,"POD ×2 (front frame)",weight="bold"); ax.text(6.4,5.9,"CAB",weight="bold"); ax.text(11.6,5.9,"OPERATIONS",weight="bold")
box(0.3,4.4,2.6,1.0,"Colour camera\nLUCID Atlas IP67\nIMX540, 24.5 MP",fc="#dce9f7")
box(0.3,3.1,2.6,1.0,"Mono camera\n(dim day, 850 nm\nnight fallback)",fc="#dce9f7")
box(0.3,1.8,2.6,1.0,"White LED strobe bars\n33 µs / frame, ~0.4 W avg",fc="#fdf0d5")
box(0.3,0.5,2.6,1.0,"MEMS IMU (flex check)\nsunshield, air knife",fc="#eeeeee")
box(4.3,4.1,2.7,1.3,"4-port 5GigE PoE+ NIC\n~3.2 Gb/s, 32 W PoE",fc="#e9f5ec")
box(4.3,1.9,2.7,1.5,"RTK GNSS-INS\n+ PTP grandmaster\n(PPS-disciplined)",fc="#fbe3e1")
box(7.7,3.0,3.2,2.4,"Compute: 1× NVIDIA L4\nTensorRT FP16\n\n0 gate → 1 tiling → 2a YOLO11n-P2\n+ 2b EfficientAD → 3 verifier\n→ 4 geolocate → 5 site memory\n→ 6 priority",fc="#e9f5ec",fs=8.5)
box(7.7,0.6,3.2,1.6,"NVMe RAID storage\ncrops + sampled frames\nair-gapped",fc="#eeeeee")
box(11.6,3.4,3.0,1.6,"7 Operator console\nconfirm RED / AMBER / LOG\ncrop + position",fc="#fdf0d5")
box(11.6,1.0,3.0,1.6,"Ground crew\nRTK rover arrow\n+ runway coordinates",fc="#fdf0d5")
arr(2.9,4.9,4.3,4.75,"image data"); arr(2.9,3.6,4.3,4.4)
arr(4.3,2.6,2.9,2.3,"hw trigger",c="#c0392b"); arr(5.65,3.4,5.65,4.1,c="#c0392b"); ax.text(5.75,3.7,"PTP",fontsize=8,color="#c0392b")
arr(7.0,4.75,7.7,4.4); arr(7.0,2.65,7.7,3.3,c="#c0392b"); ax.text(7.02,2.45,"pose",fontsize=8,color="#c0392b")
arr(9.3,3.0,9.3,2.2); arr(10.9,4.2,11.6,4.2,"alerts"); arr(13.1,3.4,13.1,2.6); ax.text(13.2,2.95,"dispatch",fontsize=8)
arr(11.6,1.5,10.9,1.4,c="#2c7a3b"); ax.text(11.25,1.75,"labels",fontsize=8,color="#2c7a3b",ha="center")
plt.savefig("../figures/r2_architecture.png",dpi=140,bbox_inches="tight")
