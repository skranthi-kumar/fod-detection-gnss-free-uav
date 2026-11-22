import math
try:
    from scipy.stats import chi2; have=True
except Exception: have=False
print("scipy",have)
def chi2ppf(p,k):
    if have: return chi2.ppf(p,k)
    # Wilson-Hilferty
    from statistics import NormalDist
    z=NormalDist().inv_cdf(p); return k*(1-2/(9*k)+z*math.sqrt(2/(9*k)))**3
print("== chi2 gates ==")
for k in (2,3):
    for p in (0.95,0.99,0.999): print(f"chi2 k={k} p={p}: {chi2ppf(p,k):.2f}")
print("== windowed NIS mean, N fixes x 3 dof, 95% two-sided bounds on mean NIS ==")
for N in (5,10):
    k=3*N; print(f"N={N}: [{chi2ppf(0.025,k)/N:.2f}, {chi2ppf(0.975,k)/N:.2f}] (expected 3)")
print("== protection level, circular 2D Gaussian r = sigma*sqrt(-2 ln P) ==")
for P in (0.05,0.01,1e-3,1e-5): print(f"P={P}: k={math.sqrt(-2*math.log(P)):.2f}")
print("== sigma_h thresholds from PL95=2.45 sigma ==")
for s in (35,40,60,120): print(f"sigma {s}: PL95 {2.45*s:.0f} m, PL99.9 {3.72*s:.0f} m, 3sigma window radius {3*s} m")
print("footprint 300 m (60 deg HFOV):",round(2*300*math.tan(math.radians(30))),"m; 400 m:",round(2*400*math.tan(math.radians(30))),"; 500 m:",round(2*500*math.tan(math.radians(30))))
for h in (400,500):
    w0=2*300*math.tan(math.radians(30)); w=2*h*math.tan(math.radians(30))
    print(f"climb 300->{h}: width x{w/w0:.2f}, area x{(w/w0)**2:.2f}; GSD x{w/w0:.2f}; climb time at 3 m/s {(h-300)/3:.0f} s")
print("== sigma growth since last fix: sigma(L)=sqrt(sfix^2+(kL)^2) ==")
for r in (0.01,0.02,0.03):
    k=math.sqrt(r**2+math.sin(math.radians(0.5))**2+0.0017**2)
    for s in (40,60,120):
        L=math.sqrt(max(s**2-20**2,0))/k
        print(f"r={r*100:.0f}%: k={k*1000:.1f} m/km; sigma {s} m reached after {L/1000:.1f} km ({L/18:.0f} s)")
print("== water gap: sigma after 2 km, e_v 0.5 ==")
print(math.hypot(33,0.5*2000/18))
print("== scenario b NIS ==")
nu=60; S=math.hypot(30,15); print("wrong fix 60 m, S sigma",round(S,1),"d2 (1-axis)",round((nu/S)**2,2))
S2=math.hypot(15,10); print("after wrongly accepting, true fix 60 m off, S sigma",round(S2,1),"d2",round((nu/S2)**2,1))
print("== frozen output divergence ==")
for t in (1,2,5): print(f"frozen {t} s at 18 m/s -> {18*t} m")
print("== timing / energy ==")
cruise=20000/19; climb=300/4; desc=300/3
T_mis=cruise+climb+desc; print("mission time (19 m/s cruise, 4 m/s climb, 3 m/s descent):",round(T_mis),"s")
for end_min in (25,30):
    T_end=end_min*60; land_res=0.10*T_end
    print(f"endurance {end_min} min: contingency budget {T_end-T_mis-land_res:.0f} s (10% landing reserve)")
print("climb energy 100 m, 5 kg, 50% eff:",5*9.81*100/0.5/3600,"Wh")
print("== camera-failure return: r=3%, fixes every 3 km, sfix 30 ==")
print(math.sqrt(30**2+(0.03*3000)**2+(3000*math.sin(math.radians(0.5)))**2))
print("== LRF1 vs LRF2 ==")
print("sigma diff",math.hypot(0.5,1.0),"3 sigma",3*math.hypot(0.5,1.0))
print("== baro-LRF-DEM residual sigma (baro .5, LRF .5, DEM 2.4; +canopy 10 m bias) ==")
print(math.sqrt(0.5**2+0.5**2+2.4**2), math.sqrt(0.5**2+0.5**2+2.4**2+10**2))
print("== gyro bias detectability from map yaw: sigma 0.66 deg/fix ==")
for N,T in ((5,600),(10,1200)):
    sm=0.66/math.sqrt(N); print(f"N={N} over {T}s: sigma_mean {sm:.2f} deg -> bias detectable (3 sigma) if drift > {3*sm/(T/3600):.1f} deg/h")
print("== Review fixes ==")
print("stereo f=1247:",300**2*0.25/(1247.08*0.3),"m")
g=9.80665;e=0.8*math.pi/180/3600;t=1200;ws=2*math.pi/(84.4*60)
print("gyro tilt",g*e*t**3/6,"schuler",g*e/ws**3*(ws*t-math.sin(ws*t)))
b=1e-3*g;print("accel 1 mg",0.5*b*t*t,"schuler",b/ws**2*(1-math.cos(ws*t)))
