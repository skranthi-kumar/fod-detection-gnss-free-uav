import math
d=math.degrees
print("== Magnetometer: heading error = atan(dB_perp/H), H(HYB 2017)=39561 nT ==")
H=39561
for dB in [21.4,100,200,574.2]:
    print(dB,"nT ->",round(d(math.atan(dB/H)),3),"deg")
print("== Gyrocompass at Hyderabad 17.4N ==")
wh=15.041*math.cos(math.radians(17.4)); print("Omega_h deg/h",round(wh,2))
for b,name in [(0.05,"FOG P-1750"),(0.8,"Epson G370"),(2.3,"ADIS16505"),(5,"VN-200 typ")]:
    print(name,b,"deg/h -> heading err",round(d(math.atan(b/wh)),2),"deg")
print("== Heading hold after take-off with initial heading known, bias=BI, t=1200 s ==")
v=16.7
for b,name in [(0.05,"FOG"),(0.8,"G370"),(2.3,"ADIS16505"),(5,"VN-200"),(180,"consumer temp drift 5mdps/C x10C")]:
    w=math.radians(b/3600)
    print(name,"psi@600s",round(d(w*600),3),"psi@1200s",round(d(w*1200),3),"xtrack@10km",round(0.5*v*w*600**2,1),"m")
print("consumer temp-coef: 5 mdps/C x 10 C =",5e-3*10*3600,"deg/h")
print("== Heading from map registration ==")
for sig,base in [(2,173),(5,173),(20,2000),(20,5000)]:
    print("sigma",sig,"m over",base,"m -> ",round(d(math.atan(math.sqrt(2)*sig/base if base>1000 else sig/base)),2),"deg")
print("== Waypoint error = sqrt(sfix^2+(k*L)^2) ==")
for k in [0.01,0.02]:
    for L in [1000,2000,3000,4000,5000]:
        for s in [10,20,30]:
            print(f"k={k} L={L} sfix={s}: {math.hypot(s,k*L):.0f} m")
print("max L for 100 m with sfix 20, k=2%:",math.sqrt(100**2-20**2)/0.02)
print("max L for 100 m with sfix 20, k=1%:",math.sqrt(100**2-20**2)/0.01)
print("== Water / VIO-out gap with IMU+drag (vel err e) + heading ==")
for e in [0.3,0.5,1.0]:
    for G in [500,1000,2000]:
        t=G/18
        print(f"e={e} gap={G}: {e*t:.0f} m")
print("== AGL scale budget ==")
for name,sig,h in [("GRF-500 1sigma 0.5 m",0.5,300),("GRF-500",0.5,500),("LRF0305C +-1 m",1,500),("baro rel 0.5 m + DEM 4m LE90(=2.4m 1sig)",math.hypot(0.5,4/1.645),300),("baro+DEM, plus 10 m crop/tree canopy (DSM)",math.hypot(0.5,4/1.645,10),300)]:
    print(name,": sigma",round(sig,2),"m at",h,"m -> scale",round(sig/h*100,3),"%")
print("terrain slope: LRF tilt cosine error at 5 deg tilt uncorrected:",(1-math.cos(math.radians(5)))*100,"%")
print("== Payload power share ==")
for P in [20,30,45]:
    print(P,"W x 1/3 h =",P/3,"Wh; share of 900 W hover est:",round(P/900*100,1),"%")
print("== LRF footprint ==")
for h in [300,500]:
    print("GRF-500 0.5deg beam at",h,"m:",round(h*math.radians(0.5),2),"m; LRF0305C 0.6 mrad:",round(h*0.6e-3,2),"m")
print("== Sun-based heading: VIO yaw drift alt ==")
print("Nadir SLAM drift (Spagnolo 2026) 0.53%..18% -> over 10 km:",53,"..",1800,"m")
print("== Suite budgets (report §7.5) ==")
def rss(*a): return math.sqrt(sum(x*x for x in a))
s=lambda deg,L: L*math.sin(math.radians(deg))
print('A nominal', round(rss(25,0.02*2000,s(1,2000),0.0017*2000),1))
print('A water2km', round(rss(25,1.0*2000/18,s(1.5,2000)),1))
print('A nofix 10km', round(rss(200,s(1,10000)),1), round(rss(200,s(2,10000)),1))
print('B nominal', round(rss(20,0.02*2000,s(0.5,2000),0.0017*2000),1))
print('B water2km', round(rss(20,0.5*2000/18,s(0.3,2000)),1))
print('B nofix 10km', round(rss(100,s(0.3,10000)),1), round(rss(100,s(0.5,10000)),1))
print('C night', round(rss(30,0.03*2000,s(0.3,2000),0.0017*2000),1))
print("== Revised consistent budget model (v2): e = RSS(sfix, s*L, L*sin(dpsi), r*L) ==")
# s = scale error (LRF), dpsi = heading error, r = residual translational drift not explained by s or dpsi
def e2(sfix,s,dpsi,r,L): return rss(sfix, s*L, s_(dpsi,L), r*L)
s_=lambda deg,L: L*math.sin(math.radians(deg))
for name,sfix,s,dpsi,L in [("A nominal",25,0.0017,1.0,2000),("B nominal",20,0.0017,0.5,2000),("B nominal, heading 0.8",20,0.0017,0.8,2000)]:
    print(name, "r=1%:",round(e2(sfix,s,dpsi,0.01,L),1),"r=2%:",round(e2(sfix,s,dpsi,0.02,L),1))
print("B no-fix 10km, dpsi 0.3/0.5/0.8, r=1%:",[round(e2(0,0.0017,d,0.01,10000),1) for d in (0.3,0.5,0.8)])
print("A no-fix 10km, dpsi 1/2, r=1%:",[round(e2(0,0.0017,d,0.01,10000),1) for d in (1,2)])
print("C night, sfix 30/50, dpsi 0.5, r=2%/3%:",[round(e2(sf,0.0017,0.5,r,2000),1) for sf in (30,50) for r in (0.02,0.03)])
print("water gap B (no VIO): e_v 0.5, dpsi 0.5/0.8:",[round(rss(20,0.5*2000/18,s_(d,2000)),1) for d in (0.5,0.8)])
print("== Realistic gyro residual bias (3x BI) ==")
for b,name in [(2.4,"G370 3xBI"),(6.9,"ADIS 3xBI")]:
    w=math.radians(b/3600); print(name,"psi@1200s",round(math.degrees(w*1200),2),"xtrack@10km",round(0.5*16.7*w*600**2,1))
print("== Time sync ==")
for dt in (0.001,0.01):
    print("dt",dt,"-> travel",20*dt,"m; attitude at 30 deg/s",30*dt,"deg")
print("== Tilt cosine error (uncorrected) ==")
for t in (5,15,20,25):
    print(t,"deg ->",round((1-math.cos(math.radians(t)))*100,2),"%")
print("== Rev3: no-fix heading split: initial heading psi0 (full share) + bias ramp (half share) ==")
# ramp cross-track at 10 km (t=600 s) with residual bias b: 0.5*v*b*t^2
ramp=lambda bdph: 0.5*16.7*math.radians(bdph/3600)*600**2
for b in (0.8,2.4):
    print("bias",b,"deg/h ramp xtrack @10km:",round(ramp(b),1),"m (heading at 600 s:",round(b*600/3600,2),"deg)")
for psi0 in (0.3,0.5,0.66):
    for b in (0.8,2.4):
        head=rss(s_(psi0,10000),ramp(b))
        tot=rss(0.0017*10000,0.01*10000,head)
        print(f"B no-fix: psi0 {psi0} deg, bias {b} deg/h: heading term {head:.0f} m, total {tot:.0f} m")
print("reviewer's half-share of 0.8 deg over full 10 km:",round(0.5*s_(0.8,10000),1))
print("== Rev3: wind effect on cruise pitch (quadratic-drag model, tan(theta) ~ V_air^2) ==")
th0=20; V0=18
for Va in (8,18,28):
    print("airspeed",Va,"m/s -> pitch",round(math.degrees(math.atan(math.tan(math.radians(th0))*(Va/V0)**2)),1),"deg (anchored 20 deg @18 m/s)")
print("LRF tilt-correction residual with attitude known to 0.1 deg at 20 deg tilt:",round(math.sin(math.radians(20))*math.radians(0.1)*100,3),"%")
print("== Rev3: camera-out return on IMU+drag ==")
for ev in (0.5,1.0):
    for L in (2000,5000,10000):
        print(f"e_v {ev} m/s over {L} m: {ev*L/18:.0f} m")
print("== Rev5: Epson G370PDS0 verified figures (brief sheet rev20230630) ==")
print("power 16 mA x 3.3 V =",16e-3*3.3,"W")
print("uncalibrated turn-on repeatability 36 deg/h over 1200 s ->",36*1200/3600,"deg heading")
for T in (60,300,600):
    print("static bias cal, ARW 0.03 deg/rt-h, T",T,"s -> sigma",round(0.03/math.sqrt(T/3600),3),"deg/h")
for th in (20,30,40):
    dG=1/math.cos(math.radians(th))-1
    print(f"g-sensitivity 18 (deg/h)/G at pitch {th}: extra {dG:.3f} G -> {18*dG:.2f} deg/h uncompensated; 30% residual {0.3*18*dG:.2f}")
print("== Rev5: pitch from Theys & De Schutter 2020, tan(theta)=(V/V45)^2 (constant Aeq 5-45 deg) ==")
for V45,name in ((27,"2.50 kg, 25 cm body"),(20,"2.13 kg, 40 cm body")):
    print(name,[ (V,round(math.degrees(math.atan((V/V45)**2)),1)) for V in (8,18,20,28)])
print("tilt cosine uncorrected 30/40 deg:",[round((1-math.cos(math.radians(t)))*100,1) for t in (30,40)],"%; correction residual @40 deg, 0.1 deg att:",round(math.sin(math.radians(40))*math.radians(0.1)*100,3),"%")
