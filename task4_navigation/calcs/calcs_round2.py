import math
print("== Corridor map storage ==")
L=10e3                      # route length (outbound; return retraces)
for W,gsd,seasons,bpp in ((2000,0.5,4,1.0),(2000,0.3,4,1.0),(1000,0.5,4,1.0),(2000,0.5,4,3.0)):
    px=(L/gsd)*(W/gsd)
    raw=px*bpp*seasons
    print(f"W={W} m gsd={gsd} m seasons={seasons} bytes/px={bpp}: {px/1e6:.0f} Mpx/season, raw {raw/1e9:.2f} GB, JPEG~10:1 {raw/10/1e9:.2f} GB")
# DEM 30 m float32
dem=(L/30)*(4000/30)*4; print("COP-DEM 30 m over 10x4 km float32:",round(dem/1e6,2),"MB")
# retrieval index: tiles of footprint ~350 m at stride 50 m, DINOv2 descriptor
for stride,dim,bytes_ in ((50,768,2),(25,768,2),(50,8192,2)):
    ntiles=(L/stride)*(2000/stride)
    print(f"index stride {stride} m, dim {dim}, fp16: tiles/season {ntiles:.0f}, x4 seasons {4*ntiles*dim*bytes_/1e6:.1f} MB")
# local features precomputed: 2048 kpts x 256 dim fp16 per tile 
nt=(L/100)*(2000/100); print("precomputed SuperPoint-like feats, tile every 100 m, 2048x(256*2+8) B:",round(4*nt*2048*(512+8)/1e9,2),"GB (4 seasons)")
# outbound keyframes: 1 keyframe per 50 m, 1.6 MP mono JPEG ~0.3 MB
print("outbound keyframes: 10 km/50 m =",int(10e3/50),"x0.3 MB =",10e3/50*0.3,"MB")
print("== Jump handling ==")
for J in (20,40,60):
    for T in (2,5,10):
        print(f"jump {J} m spread over {T} s -> extra velocity {J/T:.0f} m/s ({J/T/18*100:.0f}% of 18 m/s)")
for J in (20,40,60):
    print(f"jump {J} m as instant reset at 18 m/s: equivalent time {J/18:.1f} s of flight")
print("== Covariance inflation for time-correlated output ==")
# EKF3 fuses ODOMETRY at f_o; companion error correlation time tau. Effective independent samples per tau = f_o*tau
for fo in (10,30):
    for tau in (5,30,110):
        n=fo*tau; print(f"ODOMETRY {fo} Hz, error corr time {tau} s -> {n:.0f} correlated samples; variance inflation ~N to be honest -> sigma x {math.sqrt(n):.0f}")
print("== Latency ==")
for dt in (0.05,0.1,0.2,1.0): print("delay",dt,"s at 18 m/s ->",18*dt,"m; at 30 deg/s ->",30*dt,"deg")
print("== Orin schedule (budget per second) ==")
print("VIO 20 Hz @ ~15 ms =",20*15,"ms/s CPU; matcher 1 Hz @ ~300 ms GPU = 300 ms/s; retrieval on demand ~200 ms [E/NV]")
