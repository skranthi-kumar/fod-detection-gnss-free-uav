import math
d2r=math.pi/180
print("== Epson M-G370PDS0 noise -> SI (brief sheet) ==")
arw=0.03*d2r/60          # deg/sqrt(h) -> rad/sqrt(s)
vrw=0.025/60             # (m/s)/sqrt(h) -> (m/s)/sqrt(s)
bi_g=0.8*d2r/3600        # deg/h -> rad/s
bi_a=12e-6*9.80665       # uG -> m/s^2
rep_g=36*d2r/3600
print(f"ARW {arw:.3e} rad/sqrt(s); VRW {vrw:.3e} m/s/sqrt(s); gyro BI {bi_g:.3e} rad/s; accel BI {bi_a:.3e} m/s^2; turn-on rep {rep_g:.3e} rad/s")
for Tc in (300,1200):
    print(f"bias random-walk density so that drift over {Tc}s ~ BI: gyro {bi_g/math.sqrt(Tc):.2e} rad/s/sqrt(s), accel {bi_a/math.sqrt(Tc):.2e} m/s^2/sqrt(s)")
dt=1/200
print("discrete per-step sigma at 200 Hz: gyro",arw/math.sqrt(dt),"rad/s ; accel",vrw/math.sqrt(dt),"m/s^2")
print("== error-state dimension ==")
dims=dict(dp=3,dv=3,dth=3,dbg=3,dba=3,dkg=3,dw=2,dm=2*2,clone=4)
print(dims, "total", sum(dims.values()))
print("== worked trace ==")
P=31.8**2; R=12**2; Pm=10**2
S=P+R+Pm; nu=(26,-6)
d2=(nu[0]**2+nu[1]**2)/S
K=P/S; dx=K*nu[0]; dy=K*nu[1]
post=math.sqrt(P*(1-K)); sh=math.sqrt(2)*post
print(f"S per axis {S:.0f} m^2 (sigma {math.sqrt(S):.1f}); d2 (2D) {d2:.2f}; K {K:.3f}; correction ({dx:.1f},{dy:.1f}) |{math.hypot(dx,dy):.1f}| m")
print(f"posterior per-axis sigma {post:.1f} m, sigma_h {sh:.1f} m")
pe=1.5*sh; print(f"pose_cov[0]=[6]={pe**2/2:.0f} m^2; posErr {pe:.1f} m; quality {round(100*(1-sh/100))}")
sp=0.5*d2r; print(f"yaw sigma 0.5 deg -> [20]=(1.5*{sp:.5f})^2={(1.5*sp)**2:.2e} rad^2")
print("prior pos at t_img (5200,300); posterior", (5200+dx, 300+dy), "; after 1.0 s at 18 m/s north", (5200+dx+18, 300+dy))
print("== covariance prop cost ==")
n=28; print("F P F^T flops ~", 2*2*n**3, "per step; x200 Hz =", 4*n**3*200/1e6, "MFLOP/s; 1 s re-propagation burst", 4*n**3*200/1e6, "MFLOP")
