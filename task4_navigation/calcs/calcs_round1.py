import math
def rss(*a): return math.sqrt(sum(x*x for x in a))
s_=lambda d,L: L*math.sin(math.radians(d))
def e(sfix,s,dpsi,r,L,m=0): return rss(sfix,s*L,s_(dpsi,L),r*L,m)
print("== Map georeference offset m (constant over the area) ==")
for m in (0,10,25):
    lo=e(20,0.0017,0.5,0.01,2000,m); hi=e(20,0.0017,0.8,0.02,2000,m)
    print(f"m={m}: B nominal {lo:.1f}-{hi:.1f} m")
print("== Residual drift r sensitivity (B nominal L=2 km, dpsi .5; no-fix L=10 km, psi0 .5 + ramp 35) ==")
ramp=35.0
for r in (0.005,0.01,0.02,0.03,0.05):
    nom=e(20,0.0017,0.5,r,2000)
    head=rss(s_(0.5,10000),ramp); nofix=rss(0.0017*10000,head,r*10000)
    # max fix spacing to keep <=100 m (sfix 20, s .17%, dpsi .5)
    k=math.sqrt(0.0017**2+math.sin(math.radians(0.5))**2+r**2)
    Lmax=math.sqrt(100**2-20**2)/k
    print(f"r={r*100:.1f}%: nominal {nom:.1f} m, no-fix {nofix:.0f} m, max fix spacing for 100 m: {Lmax/1000:.1f} km")
print("== Calibration-heading link ==")
for lat in (17.4,28.6):
    Oh=15.041*math.cos(math.radians(lat)); Ov=15.041*math.sin(math.radians(lat))
    db=Oh*math.sin(math.radians(0.5))
    print(f"lat {lat}: Omega_h {Oh:.2f} deg/h, Omega_v {Ov:.2f} deg/h; 0.5 deg heading error -> horizontal-axis bias error {db:.3f} deg/h -> over 20 min {db/3:.3f} deg")
print("== Fix latency ==")
for dt in (0.2,0.5,1.0): print(dt,"s at 18 m/s =",18*dt,"m")
