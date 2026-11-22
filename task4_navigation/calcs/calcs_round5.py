import math
from scipy.stats import binom, beta
print("== A1: attitude coupling in rectification ==")
for h in (200,300,500):
    print(f"h {h}: 0.1 deg attitude error -> ground offset {h*math.tan(math.radians(0.1)):.2f} m (common to consecutive frames; cancels in delta)")
# frame-to-frame attitude error change: ARW over 0.05 s
arw=0.03/60  # deg/sqrt(s)
print("ARW-driven attitude change over 0.5 s:",arw*math.sqrt(0.5),"deg ->", 300*math.tan(math.radians(arw*math.sqrt(0.5))),"m at 300 m")
print("== A1: front-end noise model, keyframe every 0.5 s (9 m at 18 m/s) ==")
for h in (200,300,500):
    gsd=2*h*math.tan(math.radians(30))/1440
    for Nin in (50,200):
        dp=9.0
        e_geom=2*0.3*gsd/math.sqrt(Nin)   # 0.3 px matching noise, factor 2 for homography conditioning [E]
        e_scale=dp*(0.5/h)                # LRF 0.5 m 1-sigma
        e_res=0.02*dp
        tot=math.sqrt(e_geom**2+e_scale**2+e_res**2)
        print(f"h {h} gsd {gsd:.2f} Nin {Nin}: geom {e_geom:.3f} scale {e_scale:.3f} r-term {e_res:.3f} -> sigma_dp {tot:.3f} m")
print("== A3: provisional origin example ==")
d_OP=(-300.0,0.0)   # true pad is 300 m south of declared origin
p_rel_P=(0.0,50.0)
print("local sent =",(p_rel_P[0]+d_OP[0], p_rel_P[1]+d_OP[1]))
print("== A4: error-state dim 28; cost ==")
n=28; print("4n^3*200 =",4*n**3*200/1e6,"MFLOP/s")
print("== B2 sample sizes ==")
for p0,C in ((0.95,0.90),(0.95,0.95),(0.90,0.90)):
    n0=math.ceil(math.log(1-C)/math.log(p0)); print(f"zero-failure: show P(success)>={p0} at {C*100:.0f}% conf -> n={n0}")
def n_allow(p0,C,f):
    n=f+1
    while True:
        if binom.cdf(f,n,1-p0) <= 1-C: return n
        n+=1
for f in (1,2): print(f"allow {f} failures, p0 .95, C .90 -> n={n_allow(0.95,0.90,f)}")
for N in (10,20,30):
    print(f"{N} flights, 0 failures -> 90% lower bound on success prob {0.1**(1/N):.3f}")
# PL coverage estimate precision
for N in (500,1000,3000):
    print(f"coverage 0.95 from {N} independent epochs: +-{1.96*math.sqrt(.95*.05/N)*100:.1f} pct")
print("HMI <=1% per run at 95% conf, zero events:", math.ceil(math.log(0.05)/math.log(0.99)))
print("== B1 derived bench thresholds ==")
print("time sync 1 ms -> 0.02 m, 0.03 deg ; delay error 5 ms ->", 18*0.005,"m")
print("LRF for scale 0.3% at 500 m ->", 0.003*500,"m 1-sigma ; at 300 m 0.17% ->", 0.0017*300)
