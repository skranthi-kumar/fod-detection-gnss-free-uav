import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon, FancyBboxPatch, Circle
import numpy as np
C_POD="#1f6fb2"; C_LED="#f2b134"; C_FR="#3b4a5a"; C_RED="#c0392b"
fig,(ax1,ax2,ax3)=plt.subplots(1,3,figsize=(18,6.4),gridspec_kw={'width_ratios':[1.25,0.8,1.0]})
fig.patch.set_facecolor("white")
# ---- A: chosen layout side view ----
ax=ax1; ax.set_title("Chosen: strobe bars overhead, beside the camera",fontsize=12,weight="bold")
ax.add_patch(Rectangle((-2.2,-0.15),4.4,0.15,fc="#555"))
ax.add_patch(Rectangle((-0.2,2.4),0.4,0.35,fc=C_POD,ec="k"))
ax.text(0,2.95,"camera pod (shrouded)",ha="center",fontsize=9)
for x in (-0.45,0.45):
    ax.add_patch(Rectangle((x-0.18,2.4),0.36,0.12,fc=C_LED,ec="k"))
ax.text(-0.95,2.55,"LED\nbar",fontsize=8,ha="right"); ax.text(0.95,2.55,"LED\nbar",fontsize=8)
ax.plot([-0.75,-0.75,-0.3],[2.4,2.15,2.15],color=C_FR,lw=1); ax.plot([0.75,0.75,0.3],[2.4,2.15,2.15],color=C_FR,lw=1)
ax.text(-2.2,1.85,"shroud: light\npoints only down",fontsize=8)
ax.add_patch(Polygon([[-0.45,2.4],[-1.26,0],[1.26,0],[0.45,2.4]],fc=C_LED,alpha=0.25,ec="none"))
ax.add_patch(Polygon([[0,2.4],[-1.26,0],[1.26,0]],fill=False,ec=C_POD,ls="--"))
ax.annotate("",xy=(1.85,0),xytext=(1.85,2.4),arrowprops=dict(arrowstyle="<->")); ax.text(1.9,1.2,"2.4 m",fontsize=10)
ax.annotate("",xy=(-1.26,-0.35),xytext=(1.26,-0.35),arrowprops=dict(arrowstyle="<->")); ax.text(0,-0.62,"lit footprint 2.52 m = camera footprint",ha="center",fontsize=9)
ax.text(0,1.05,"beam shaped to the\nlens fall-off\n→ 45% less light",ha="center",fontsize=9,weight="bold")
ax.text(0,0.12,"no shadows (light from above)",ha="center",fontsize=8)
ax.text(-2.1,3.35,"brightness spread 1.8 : 1",fontsize=10,weight="bold",color="#2c7a3b")
ax.set_xlim(-2.3,2.6); ax.set_ylim(-0.9,3.6); ax.set_aspect("equal"); ax.axis("off")
# ---- B: rejected low bars ----
ax=ax2; ax.set_title("Compared: low bars (Tracer-style)",fontsize=12,weight="bold")
ax.add_patch(Rectangle((-1.6,-0.15),3.2,0.15,fc="#555"))
ax.add_patch(Rectangle((-0.2,2.4),0.4,0.35,fc=C_POD,ec="k"))
for x in (-1.3,1.3):
    ax.add_patch(Rectangle((x-0.12,0.4),0.24,0.1,fc=C_LED,ec="k"))
    ax.add_patch(Polygon([[x,0.4],[0,0],[-x*0.05,0]],fc=C_LED,alpha=0.3,ec="none"))
ax.plot([-1.26,1.26],[0,0],color=C_LED,lw=3,alpha=0.6)
ax.text(0,0.75,"bars at 0.4 m",ha="center",fontsize=9)
ax.text(0,1.6,"spread 7.7 : 1\n~2.4× the LEDs\n8–17 mm shadows",ha="center",fontsize=10,color=C_RED)
ax.set_xlim(-1.7,1.7); ax.set_ylim(-0.9,3.6); ax.set_aspect("equal"); ax.axis("off")
# ---- C: top view of pod ----
ax=ax3; ax.set_title("Pod, seen from below",fontsize=12,weight="bold")
ax.add_patch(FancyBboxPatch((-1.1,-0.7),2.2,1.4,boxstyle="round,pad=0.05",fc="#eeeeee",ec="k"))
ax.add_patch(Circle((0,0),0.28,fc=C_POD,ec="k")); ax.text(0,0,"lens",ha="center",va="center",color="w",fontsize=9)
for x in (-0.75,0.75):
    ax.add_patch(Rectangle((x-0.18,-0.55),0.36,1.1,fc=C_LED,ec="k"))
    for y in np.linspace(-0.45,0.45,7):
        for dx in (-0.08,0.08): ax.add_patch(Circle((x+dx,y),0.035,fc="w",ec="#a87a10"))
ax.text(0,-1.05,"2 shaped bars per camera, ~175 LEDs in total [EJ split]\n~2.8 kW peak for 33 µs → ~0.4 W average",ha="center",fontsize=9)
ax.text(0,0.95,"air knife + hydrophobic window shared with day",ha="center",fontsize=8)
ax.annotate("travel →",xy=(1.3,1.35),fontsize=10,ha="right")
ax.set_xlim(-1.6,1.6); ax.set_ylim(-1.5,1.6); ax.set_aspect("equal"); ax.axis("off")
plt.tight_layout(); plt.savefig("../figures/n1_strobe_rig.png",dpi=140)

# ---- timing + power chain ----
fig,(a,b)=plt.subplots(2,1,figsize=(15,7.2),gridspec_kw={'height_ratios':[1,1.05]})
a.set_title("One hardware trigger fires shutter and strobe together",fontsize=12,weight="bold")
def pulse(y,lab,c,w=0.25):
    xs=[0];ys=[y]
    for t0 in (1,5,9):
        xs+= [t0,t0,t0+w,t0+w]; ys+=[y,y+0.6,y+0.6,y]
    xs.append(12); ys.append(y); a.plot(xs,ys,color=c,lw=2); a.text(-0.2,y+0.25,lab,ha="right",va="center",fontsize=10)
pulse(2.4,"trigger (PTP-timed)",C_RED,0.08); pulse(1.2,"camera exposure 33 µs",C_POD); pulse(0,"LED strobe 33 µs",C_LED)
a.annotate("",xy=(1,-0.35),xytext=(5,-0.35),arrowprops=dict(arrowstyle="<->")); a.text(3,-0.7,"244 ms between frames (one frame every 2.03 m at 30 km/h)",ha="center",fontsize=9)
a.text(9.4,1.55,"light is on only while the shutter is open:\nduty 0.0135% → 7,400× less energy than a floodlight",fontsize=9)
a.text(5.35,3.1,"pulse widths drawn enlarged",fontsize=8,style="italic")
a.set_xlim(-3.2,12.3); a.set_ylim(-1.0,3.4); a.axis("off")
b.axis("off"); b.set_xlim(0,15); b.set_ylim(0,4)
def box(x,y,w,h,t,fc):
    b.add_patch(FancyBboxPatch((x,y),w,h,boxstyle="round,pad=0.05",fc=fc,ec=C_FR)); b.text(x+w/2,y+h/2,t,ha="center",va="center",fontsize=9)
def arr(x1,y1,x2,y2,t="",c="k"):
    b.annotate("",xy=(x2,y2),xytext=(x1,y1),arrowprops=dict(arrowstyle="->",color=c,lw=1.4))
    if t: b.text((x1+x2)/2,(y1+y2)/2+0.15,t,fontsize=8,ha="center",color=c)
b.text(0.2,3.75,"Night power and timing chain (per camera)",fontsize=12,weight="bold")
box(0.2,1.6,2.4,1.3,"RTK GNSS-INS\nPTP grandmaster\n(same as day)","#fbe3e1")
box(3.4,1.6,2.4,1.3,"Light sensor\n→ night mode\n(hysteresis)","#eeeeee")
box(6.6,2.4,2.6,1.1,"Camera\n33 µs exposure","#dce9f7")
box(6.6,0.4,2.6,1.4,"Strobe driver\ncapacitor bank 0.5–1 mF\n48 → 44 V, 0.09 J/flash","#fdf0d5")
box(10.0,0.4,2.3,1.4,"Shaped LED bars\n~2.8 kW peak\n~0.4 W average","#fdf0d5")
box(10.0,2.4,2.3,1.1,"Same day model\n+ night engine\non 1× L4","#e9f5ec")
box(13.0,1.5,1.8,1.3,"Operator\n+ crew\n(same as day)","#fdf0d5")
arr(2.6,2.25,3.4,2.25,"time",C_RED); arr(5.8,2.5,6.6,2.95,"trigger",C_RED); arr(5.8,2.0,6.6,1.1,"trigger",C_RED)
arr(9.2,1.1,10.0,1.1); arr(9.2,2.95,10.0,2.95,"image"); arr(12.3,2.95,13.0,2.3,"alerts")
b.text(3.0,0.2,"Vehicle DC → DC-DC → capacitor recharge between flashes",fontsize=8,color="#555")
plt.tight_layout(); plt.savefig("../figures/n2_night_timing.png",dpi=140,bbox_inches="tight")
