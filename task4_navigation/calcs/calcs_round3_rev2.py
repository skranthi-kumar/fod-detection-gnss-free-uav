import math, random
T_mis=1228
print("== Endurance: hover-rated vs cruise ==")
for hover_min in (25,30):
    for f in (1.0,1.1,1.2,1.3):
        T_cr=hover_min*60/f; res=0.10*T_cr; cont=T_cr-T_mis-res
        print(f"hover {hover_min} min, cruise/hover power {f}: cruise endurance {T_cr/60:.1f} min, contingency {cont:.0f} s, after 60 s gate extension {cont-60:.0f} s")
print("== Scenario b revised: true distinctive fix vs wrongly accepted estimate ==")
# 60 m offset on one axis; S sigma per axis = sqrt(15^2+10^2)=18; yaw dof noise; simulate d2
random.seed(1); S=math.hypot(15,10); N=200000; rej=0
for _ in range(N):
    ex=60+random.gauss(0,S); ey=random.gauss(0,S); ez=random.gauss(0,1)
    d2=(ex/S)**2+(ey/S)**2+ez**2
    rej+= d2>11.34
print(f"S sigma {S:.1f} m; deterministic part (60/S)^2 = {(60/S)**2:.1f}; P(true fix rejected at 11.34) = {rej/N:.2f}")
print("== Mission prep: retrieval index build time ==")
tiles=8000*4; print("tiles",tiles,"at 20 ms each (desktop GPU, NV):",tiles*0.02/60,"min")
