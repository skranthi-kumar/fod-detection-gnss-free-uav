"""Round 6: sensitivity of the 10 km waypoint error to each assumption behind 33-58 m.
Model (same as report §4.1): e = RSS(sfix, s*L, L*sin(dpsi), r*L, m)."""
import math
def rss(*a): return math.sqrt(sum(x*x for x in a))
sd=lambda deg: math.sin(math.radians(deg))
def e(sfix=20,s=0.0017,dpsi=0.5,r=0.01,L=2000,m=0): return rss(sfix,s*L,L*sd(dpsi),r*L,m)
LO=dict(dpsi=0.5,r=0.01); HI=dict(dpsi=0.8,r=0.02)
print("baseline lo/hi:",round(e(**LO)),round(e(**HI)))
def bisect(f,a,b):
    for _ in range(100):
        c=(a+b)/2
        if f(c)>100: b=c
        else: a=c
    return c
print("== 1. map georeference offset m ==")
for m in (0,10,25,40,60,80):
    print(f"m={m}: {e(**LO,m=m):.0f}-{e(**HI,m=m):.0f}")
print("break-even m:",round(bisect(lambda m:e(**LO,m=m),0,200)),round(bisect(lambda m:e(**HI,m=m),0,200)))
print("== 2. fix spacing L (availability) ==")
for L in (1000,2000,3000,4000,5000,7000):
    print(f"L={L}: {e(**LO,L=L):.0f}-{e(**HI,L=L):.0f}  (m=25: {e(**LO,L=L,m=25):.0f}-{e(**HI,L=L,m=25):.0f})")
print("break-even L km:",round(bisect(lambda L:e(**LO,L=L),0,20000)/1000,2),round(bisect(lambda L:e(**HI,L=L),0,20000)/1000,2),
      "with m=25:",round(bisect(lambda L:e(**LO,L=L,m=25),0,20000)/1000,2),round(bisect(lambda L:e(**HI,L=L,m=25),0,20000)/1000,2))
print("P(no fix in last N km), independent 1-km segments, per-km availability a:")
for a in (0.5,0.7,0.8,0.9,0.95):
    print(f" a={a}: last 3 km {(1-a)**3*100:.2f}%  last 4 km {(1-a)**4*100:.3f}%")
print("a needed for P(no fix in last 4 km)<=1%:",round(1-0.01**0.25,3))
print("== 3. heading error dpsi ==")
for d in (0.3,0.5,0.8,1.0,1.5,2.0,3.0):
    print(f"dpsi={d}: L=2km r=1-2%: {e(dpsi=d,r=0.01):.0f}-{e(dpsi=d,r=0.02):.0f}; L=4km: {e(dpsi=d,r=0.01,L=4000):.0f}-{e(dpsi=d,r=0.02,L=4000):.0f}")
print("break-even dpsi, L=2km r=2%:",round(bisect(lambda d:e(dpsi=d,r=0.02),0,20),2),"; L=4km r=1%:",round(bisect(lambda d:e(dpsi=d,r=0.01,L=4000),0,20),2),"; L=4km r=2%:",round(bisect(lambda d:e(dpsi=d,r=0.02,L=4000),0,20),2))
print("== 4. VO drift r ==")
for r in (0.005,0.01,0.02,0.03,0.04,0.05):
    print(f"r={r*100}%: L=2km dpsi .5-.8: {e(r=r,dpsi=0.5):.0f}-{e(r=r,dpsi=0.8):.0f}; L=3km: {e(r=r,dpsi=0.5,L=3000):.0f}-{e(r=r,dpsi=0.8,L=3000):.0f}")
print("break-even r L=2km:",round(bisect(lambda r:e(r=r,dpsi=0.5),0,1)*100,2),round(bisect(lambda r:e(r=r,dpsi=0.8),0,1)*100,2),
      "; L=3km:",round(bisect(lambda r:e(r=r,dpsi=0.5,L=3000),0,1)*100,2),round(bisect(lambda r:e(r=r,dpsi=0.8,L=3000),0,1)*100,2))
print("== 5. water crossing G, velocity error ev, dpsi 0.5/0.8 (fix just before water) ==")
w=lambda G,ev,d: rss(20,ev*G/18,G*sd(d))
for ev in (0.3,0.5,1.0):
    print(f"ev={ev}:",", ".join(f"G={G/1000:g}km {w(G,ev,0.5):.0f}-{w(G,ev,0.8):.0f}" for G in (500,1000,2000,3000,5000)),
          f"| break-even G km {bisect(lambda G:w(G,ev,0.5),0,50000)/1000:.2f}-{bisect(lambda G:w(G,ev,0.8),0,50000)/1000:.2f}")
print("water then land with no fix for further X km (ev .5, dpsi .5, r 1%):")
for X in (0,1,2):
    print(f" X={X}: {rss(20,0.5*2000/18,(2000+X*1000)*sd(0.5),0.01*X*1000):.0f}")
print("== 6. false acceptance ==")
print("P(>=1 gross-wrong accepted fix per mission) = 1-(1-p)^N")
for p in (1e-2,1e-3,1e-4):
    print(f" p={p:g}: "+", ".join(f"N={N} {100*(1-(1-p)**N):.1f}%" for N in (20,100,300)))
for N in (20,100,300):
    print(f"p needed for 1% mission risk, N={N}: {1-(0.99)**(1/N):.1e}; zero-failure test fixes for 95% conf (3/p): {3/(1-(0.99)**(1/N)):.0f}")
print("== 7. coverage validation sample size ==")
for n in (100,300,500,1000):
    hw=1.96*math.sqrt(0.95*0.05/n); print(f" n={n}: 95% CI on 95% coverage = +/-{hw*100:.1f} pts")
print("n for +/-2 pts:",math.ceil((1.96/0.02)**2*0.95*0.05))
print("== 8. combined cases ==")
print("all moderately pessimistic (m40, L3km, dpsi1.0, r2%):",round(e(m=40,L=3000,dpsi=1.0,r=0.02)))
print("m25, L3km, dpsi0.8, r2%:",round(e(m=25,L=3000,dpsi=0.8,r=0.02)))
print("m25, L4km, dpsi0.8, r3%:",round(e(m=25,L=4000,dpsi=0.8,r=0.03)))
print("accepted gross-wrong fix capped by T4 at 150 m on top of nominal 33-53:",round(rss(150,33)),round(rss(150,53)))
