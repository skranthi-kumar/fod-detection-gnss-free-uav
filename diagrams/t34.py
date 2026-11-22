import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon, FancyBboxPatch, Circle, Ellipse
import numpy as np
C_POD="#1f6fb2"; C_FR="#3b4a5a"; C_RED="#c0392b"; C_OR="#f2b134"; C_GR="#2c7a3b"
def mkbox(ax):
    def box(x,y,w,h,t,fc,fs=9):
        ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle="round,pad=0.05",fc=fc,ec=C_FR)); ax.text(x+w/2,y+h/2,t,ha="center",va="center",fontsize=fs)
    def arr(x1,y1,x2,y2,t="",c="k",dy=0.15):
        ax.annotate("",xy=(x2,y2),xytext=(x1,y1),arrowprops=dict(arrowstyle="->",color=c,lw=1.4))
        if t: ax.text((x1+x2)/2,(y1+y2)/2+dy,t,fontsize=8,ha="center",color=c)
    return box,arr
# ================= TASK 4 fig 1: UAV + mission =================
fig,(ax1,ax2)=plt.subplots(1,2,figsize=(17,6.6),gridspec_kw={'width_ratios':[1,1.25]})
ax=ax1; ax.set_title("UAV payload (~0.4 kg, 20–30 W)",fontsize=13,weight="bold")
ax.add_patch(FancyBboxPatch((-1.2,-0.3),2.4,0.6,boxstyle="round,pad=0.05",fc="#9aa4ad",ec="k"))
for x in (-2.3,2.3):
    ax.plot([np.sign(x)*1.2,x],[0.15,0.35],color="k",lw=3); ax.add_patch(Ellipse((x,0.5),1.6,0.14,fc="#cccccc",ec="k"))
ax.text(0,0.0,"5 kg multirotor",ha="center",va="center",fontsize=9)
items=[(-0.9,-0.75,"Jetson Orin NX\n(companion)","#e9f5ec"),(0.25,-0.75,"Epson M-G370\ntactical IMU","#fbe3e1")]
for x,y,t,c in items:
    ax.add_patch(FancyBboxPatch((x-0.45,y-0.25),0.9,0.45,boxstyle="round,pad=0.03",fc=c,ec=C_FR)); ax.text(x,y,t,ha="center",va="center",fontsize=7.5)
ax.add_patch(Rectangle((1.0,-1.0),0.3,0.3,fc=C_POD,ec="k")); ax.text(1.45,-0.85,"nadir global-shutter\ncamera (pre-tilted\nto cruise pitch)",fontsize=8)
ax.add_patch(Rectangle((-1.6,-0.6),0.22,0.22,fc="#6a9fd4",ec="k")); ax.text(-2.75,-0.55,"level backup\ncamera",fontsize=8)
ax.add_patch(Rectangle((0.7,-1.0),0.15,0.2,fc=C_RED,ec="k")); ax.text(0.45,-1.35,"LightWare GRF-500\nlaser rangefinder",fontsize=8,ha="right",color=C_RED)
ax.plot([0.78,0.78],[-1.0,-4.2],color=C_RED,ls=":")
ax.add_patch(Polygon([[1.15,-1.0],[-1.0,-4.2],[3.3,-4.2]],fc=C_POD,alpha=0.15,ec=C_POD))
ax.plot([-2.8,3.6],[-4.2,-4.2],color="#6b8e23",lw=4)
ax.text(1.15,-3.0,"60° view",ha="center",fontsize=9)
ax.text(1.15,-4.55,"346 m footprint at 300 m, 0.24 m/px",ha="center",fontsize=9,weight="bold")
ax.text(-2.7,-2.2,"flies at 200–500 m\n(drawing not to scale)",fontsize=8,style="italic")
ax.text(-2.7,0.9,"barometer + magnetometer in the FC",fontsize=8)
ax.set_xlim(-3.0,3.8); ax.set_ylim(-4.9,1.2); ax.set_aspect("equal"); ax.axis("off")
ax=ax2; ax.set_title("Mission: 10 km out and back, no GNSS",fontsize=13,weight="bold")
x=np.linspace(0,10,200); y=0.35*np.sin(x/1.6)
ax.plot(x,y,color=C_FR,lw=2); ax.plot(x,y-0.12,color=C_FR,lw=1,ls="--")
for xf in np.arange(2,10.1,2):
    yf=0.35*np.sin(xf/1.6); ax.add_patch(Rectangle((xf-0.17,yf-0.17),0.34,0.34,fc=C_OR,ec="k",alpha=0.8))
ax.text(5,1.05,"map fix every ~2 km: camera image matched to a preloaded\nmulti-season orthophoto → absolute x, y and heading (~20 m)",ha="center",fontsize=9)
ax.add_patch(Circle((0,0),0.18,fc=C_GR)); ax.text(0,-0.5,"home\n(surveyed pad)",ha="center",fontsize=9)
ax.add_patch(Circle((10,0.35*np.sin(10/1.6)),0.18,fc=C_RED)); ax.text(10,-0.75,"far waypoint\n10 km",ha="center",fontsize=9)
ax.text(5,-1.05,"between fixes: IMU 200 Hz + visual odometry 20 Hz",ha="center",fontsize=9,color=C_POD)
ax.add_patch(FancyBboxPatch((1.2,-2.4),7.6,0.95,boxstyle="round,pad=0.08",fc="#e9f5ec",ec=C_GR))
ax.text(5,-1.92,"Error budget: 33–58 m at the 10 km waypoint and at home\nagainst a 100 m (1%) target",ha="center",va="center",fontsize=11,weight="bold",color=C_GR)
ax.set_xlim(-0.8,10.8); ax.set_ylim(-2.7,1.6); ax.axis("off")
plt.tight_layout(); plt.savefig("../figures/t4_uav_mission.png",dpi=140)
# ================= TASK 4 fig 2: architecture =================
fig,ax=plt.subplots(figsize=(15,5.6)); ax.axis("off"); ax.set_xlim(0,15); ax.set_ylim(0,5.6)
box,arr=mkbox(ax)
ax.text(0.9,5.3,"SENSORS",weight="bold"); ax.text(5.4,5.3,"COMPANION: Jetson Orin NX",weight="bold"); ax.text(11.6,5.3,"FLIGHT CONTROLLER",weight="bold")
box(0.2,4.0,2.6,0.9,"Tactical IMU 200 Hz","#fbe3e1")
box(0.2,2.8,2.6,0.9,"Nadir camera\n(+ level backup)","#dce9f7")
box(0.2,1.6,2.6,0.9,"Laser rangefinder","#fdf0d5")
box(0.2,0.4,2.6,0.9,"Preloaded orthophoto\n+ DEM (on board)","#eeeeee")
box(3.9,2.95,2.8,1.15,"Visual odometry 20 Hz\nhomography, scaled\nby the rangefinder","#e9f5ec")
box(3.9,1.0,2.8,1.6,"DL map matcher 0.1–1 Hz\nretrieval + LightGlue\n+ calibrated covariance\n+ p_wrong flag","#e9f5ec")
box(7.5,1.8,3.0,2.6,"Error-state Kalman filter\n28 error states\n\n15 integrity tests\n→ protection level PL95\n→ response ladder","#dce9f7")
box(11.4,2.6,3.3,1.6,"ArduPilot 4.7 EKF3\nflies AUTO mission\nnever sees GNSS in flight","#fdf0d5")
box(11.4,0.6,3.3,1.3,"GNSS (if present)\nspoof monitor only","#eeeeee")
arr(2.8,3.25,3.9,3.6); arr(2.8,2.05,3.9,3.2); arr(2.8,3.1,3.9,2.1); arr(2.8,0.85,3.9,1.5)
ax.plot([2.8,8.0],[4.6,4.6],color=C_RED,lw=1.4); arr(8.0,4.6,8.0,4.4,"",C_RED); ax.text(5.3,4.72,"IMU (used once, in the filter)",fontsize=8,ha="center",color=C_RED)
arr(6.7,3.5,7.5,3.5,"Δpos, Δyaw",dy=0.12); arr(6.7,1.8,7.5,2.3); ax.text(6.75,1.45,"x, y, ψ + Σ",fontsize=8)
arr(10.5,3.4,11.4,3.4); ax.text(10.95,4.4,"ODOMETRY\n30 Hz",fontsize=8,ha="center",color=C_GR)
arr(13.0,1.9,13.0,2.6,"",c="#777"); ax.text(13.1,2.2,"monitor",fontsize=8,color="#777")
plt.savefig("../figures/t4_architecture.png",dpi=140,bbox_inches="tight")
# ================= TASK 3 fig 1: geometry =================
fig,(ax1,ax2)=plt.subplots(1,2,figsize=(17,6.4),gridspec_kw={'width_ratios':[1.15,1]})
ax=ax1; ax.set_title("From one pixel to latitude / longitude",fontsize=13,weight="bold")
ax.axhline(0,color="k",lw=1.5); ax.fill_between([-5.2,4],-0.15,0,color="#cfcfcf")
ax.add_patch(Rectangle((-4.6,0.35),4.0,1.4,fc="#9aa4ad",ec="k")); ax.add_patch(Rectangle((-2.3,1.75),1.6,0.8,fc="#9aa4ad",ec="k"))
for xx in (-3.9,-1.3): ax.add_patch(Circle((xx,0.35),0.35,fc="#333"))
ax.plot([-1.5,-1.5],[2.55,2.85],color=C_RED,lw=2); ax.add_patch(Circle((-1.5,2.9),0.09,fc=C_RED)); ax.text(-1.4,3.05,"① RTK GNSS-INS antenna\n   position + roll, pitch, heading",fontsize=8.5,color=C_RED)
ax.plot([-0.6,-0.6,1.0],[1.2,2.55,2.55],color=C_FR,lw=4)
ax.add_patch(Rectangle((0.85,2.4),0.3,0.3,fc=C_POD,ec="k"))
ax.plot([-1.5,1.0],[2.9,2.55],color=C_RED,ls=":",lw=2); ax.text(-0.45,1.65,"② lever arm,\nrotated by attitude",fontsize=8.5,color=C_RED)
ax.add_patch(Polygon([[1.0,2.4],[-0.26,0],[2.26,0]],fc=C_OR,alpha=0.2,ec="none"))
ax.annotate("",xy=(1.9,0.02),xytext=(1.0,2.4),arrowprops=dict(arrowstyle="->",color=C_POD,lw=2))
ax.text(1.55,1.4,"③ pixel → ray\n(K + distortion,\nmounting R)",fontsize=8.5,color=C_POD)
ax.add_patch(Circle((1.9,0.03),0.07,fc="k")); ax.text(1.9,-0.45,"④ ray ∩ runway plane\n⑤ → WGS84 lat/lon",ha="center",fontsize=8.5)
ax.text(-4.5,-0.75,"roll and pitch tilt the ray; heading turns it on the ground",fontsize=8.5,style="italic")
ax.set_xlim(-5.0,4.0); ax.set_ylim(-1.0,3.6); ax.set_aspect("equal"); ax.axis("off")
ax=ax2; ax.set_title("Accuracy vs the 1 m target (95th percentile)",fontsize=13,weight="bold")
labs=["1 m target","Task 1 rig\nRTK + INS","Brief's camera\nRTK + INS"]; vals=[100,6.9,5.4]; cols=["#cccccc",C_GR,C_GR]
ax.barh(labs,vals,color=cols); 
for i,v in enumerate(vals): ax.text(v+1.5,i,("100 cm" if i==0 else f"{v} cm"),va="center",fontsize=11,weight="bold")
ax.set_xlim(0,118); ax.set_xlabel("horizontal error, cm")
ax.text(40,1.5,"~15× inside the target\n(RMS 3.9 cm on the rig, 3.1 cm on the brief's camera)",fontsize=10,color=C_GR)
for s in ("top","right"): ax.spines[s].set_visible(False)
plt.tight_layout(); plt.savefig("../figures/t3_geometry.png",dpi=140)
# ================= TASK 3 fig 2: chain + crew =================
fig,ax=plt.subplots(figsize=(15,4.2)); ax.axis("off"); ax.set_xlim(0,15); ax.set_ylim(0,4.2)
box,arr=mkbox(ax)
st=[("Detector\npixel (u, v)","#dce9f7"),("Undistort\n+ ray in camera\n(K, k1–k3, p1–p2)","#dce9f7"),("Rotate to world\nR_bc then roll,\npitch, heading","#e9f5ec"),("Camera position\n= antenna +\nR·lever arm","#fbe3e1"),("Intersect runway\nplane → ENU\n→ lat / lon","#e9f5ec"),("Crew: RTK rover\narrow + 95% radius\n+ runway coords","#fdf0d5")]
for i,(t,c) in enumerate(st):
    box(0.2+i*2.48,1.6,2.1,1.6,t,c)
    if i: arr(0.2+i*2.48-0.38,2.4,0.2+i*2.48,2.4)
ax.text(7.5,3.75,"Every step implemented in pixel_to_latlon.py (numpy only); timing from PTP + PPS + hardware trigger, so the image matches the pose",ha="center",fontsize=9.5,weight="bold")
ax.text(7.5,0.9,"Worked example on the brief's figure: pixel (1500, 400), heading 260°, roll 1.0°, pitch −0.5°  →  15.384523552° N, 73.832856025° E  (61 mm N, 19 mm W of the camera)",ha="center",fontsize=9.5)
ax.text(7.5,0.4,"Night: nothing changes. GNSS, RTK and the INS need no light; the strobe fixes the exposure at 33 µs.",ha="center",fontsize=9.5,color=C_GR)
plt.savefig("../figures/t3_chain.png",dpi=140,bbox_inches="tight")
