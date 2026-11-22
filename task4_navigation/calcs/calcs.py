import math
g = 9.80665
T = 1200.0
D_out = 10000.0
print("== Mission ==")
print("avg speed m/s", 20000/T)
print("heading tol deg for 100m@10km", math.degrees(math.atan(100/10000)))
print("1 deg cross-track @10km m", 10000*math.sin(math.radians(1)))
print("0.5 deg cross-track @10km m", 10000*math.sin(math.radians(0.5)))
print("2 deg cross-track @10km m", 10000*math.sin(math.radians(2)))

print("== Accel bias drift 0.5 b t^2 ==")
for ug in [1000, 100, 50, 28, 10]:
    b = ug*1e-6*g
    print(ug, "ug ->", 0.5*b*T**2, "m")
print("bias for 200 m:", 2*200/T**2/g*1e6, "ug")
print("bias for 100 m @600s:", 2*100/600**2/g*1e6, "ug")

print("== Gyro bias -> heading drift & cross-track (linear heading growth, d=v t) ==")
v = 16.7
for dph in [10, 5, 1, 0.5, 0.1, 0.01]:
    w = math.radians(dph/3600)
    # heading err at 600 s
    psi600 = math.degrees(w*600)
    # cross-track from linear heading ramp: integral v * w t dt = 0.5 v w t^2
    xt600 = 0.5*v*w*600**2
    print(dph, "deg/h: psi@600s=", round(psi600,3), "deg, xtrack@10km=", round(xt600,1), "m")

print("== Tilt from accel bias ==")
for ug in [1000, 100, 50]:
    print(ug, "ug tilt err deg", math.degrees(ug*1e-6))

print("== Gyrocompassing: Earth rate horizontal at lat ==")
we = 15.041  # deg/h
for lat in [8, 20, 28, 34]:
    wh = we*math.cos(math.radians(lat))
    print(lat, "deg lat: horizontal Earth rate", round(wh,2), "deg/h; bias for 1 deg heading:", round(wh*math.radians(1),3), "deg/h; for 0.5 deg:", round(wh*math.radians(0.5),4))

print("== Stereo ==")
f=866; B=0.3; Z=300; dd=0.25
print("depth err m", Z**2*dd/(f*B), "pct", Z*dd/(f*B)*100)

print("== Camera footprint/GSD ==")
for hfov in [60, 40, 90]:
    for h in [200, 300, 500]:
        w = 2*h*math.tan(math.radians(hfov/2))
        print(f"HFOV {hfov} h {h}: footprint {w:.0f} m; GSD@1440px {w/1440:.3f} m; @1920px {w/1920:.3f}; @640px {w/640:.3f}")
print("f px for 60deg HFOV 1440px:", 720/math.tan(math.radians(30)))
print("f px for 60deg HFOV 1500px:", 750/math.tan(math.radians(30)))

print("== Motion blur / rolling shutter at 20 m/s ==")
for h in [200, 300, 500]:
    gsd = 2*h*math.tan(math.radians(30))/1440
    for texp in [0.0005, 0.001, 0.002, 0.005]:
        print(f"h {h} GSD {gsd:.3f} texp {texp*1e3}ms blur {20*texp/gsd:.2f} px")
for tro in [0.01, 0.02, 0.03]:
    print("rolling readout", tro, "s -> ground shift", 20*tro, "m; at GSD 0.24 m:", 20*tro/0.24, "px")
# rotation induced blur: body rate 30 deg/s
for rate in [10, 30, 60]:
    print("angular blur", rate, "deg/s, 1 ms, f=1247 px:", math.radians(rate)*0.001*1247, "px")

print("== Flow / angular rate ==")
for h in [200, 300, 500]:
    print("h", h, "v/h rad/s at 20 m/s:", 20/h)
print("== Scale ==")
for h in [200, 300, 500]:
    print("1% of", h, "=", 0.01*h, "m")
# LRF example accuracy 0.1 m -> scale
print("LRF 0.1 m @300m scale err %", 0.1/300*100)
print("baro 1 m + DEM 4 m (RSS) @300 m scale err %", math.hypot(1,4)/300*100)
print("baro+DEM 10 m @300 %", 10/300*100)

print("== Sun compass / polarization ==")
for e in [0.1, 0.2, 0.5, 1.0, 2.0]:
    print("heading err", e, "deg -> xtrack @10km", round(10000*math.sin(math.radians(e)),1), "m")

print("== Error budget roll-up example (balanced) ==")
# VIO drift 2% between fixes; fixes every L meters with sigma_fix
for L in [1000, 2000, 3000, 5000]:
    for sfix in [10, 20, 30]:
        tot = math.hypot(sfix, 0.02*L)
        print(f"fix every {L} m, sigma_fix {sfix}: worst-case before next fix {tot:.1f} m")
# no fixes: VIO drift 2% + heading
for vio in [0.01, 0.02]:
    for hd in [0.3, 0.5, 1.0]:
        far = math.hypot(vio*10000, 10000*math.sin(math.radians(hd)))
        print(f"VIO {vio*100}% , heading {hd} deg: far waypoint err {far:.0f} m")
# water gap dead-reckoning
for gap in [500, 1000, 2000]:
    for drift in [0.02, 0.05, 0.10]:
        print("water gap", gap, "m, drift", drift, "->", gap*drift, "m")
# Mass budget
print("== Accel bias on drag-model velocity: drag model error 0.5 m/s over gap ==")
for ev in [0.3, 0.5, 1.0]:
    for gap in [500, 1000]:
        t = gap/18
        print(f"vel err {ev} m/s, gap {gap} m ({t:.0f}s) -> {ev*t:.0f} m")
