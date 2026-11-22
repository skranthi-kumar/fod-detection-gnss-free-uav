import math
print("== ViT-S/14 rough MACs ==")
def vit_macs(img,d=384,L=12,p=14):
    N=(img//p)**2+1
    per=L*(12*N*d*d + 2*N*N*d)   # qkv+proj+mlp(4x) ~12Nd^2 ; attention 2N^2 d
    return N,per
for img in (224,448):
    N,m=vit_macs(img); print(f"{img}px: tokens {N}, ~{m/1e9:.1f} GMAC (~{2*m/1e9:.0f} GFLOP)")
for eff in (2e12,5e12):
    N,m=vit_macs(448); print(f"448px at {eff/1e12:.0f} TFLOPS effective: {2*m/eff*1e3:.0f} ms")
print("== per-fix latency budget (Orin NX, ms; LightGlue proxy from Orin Nano TRT FP16) ==")
items={"rectify":5,"DINOv2 ViT-S 448 (retrieval only)":20,"local features query":15,"local features 5 tiles":5*15,"LightGlue 5 pairs @1024 kpts":5*21.6,"RANSAC 5":5,"cov head x5 ensemble":2}
tot=sum(items.values())
for k,v in items.items(): print(f"  {k}: {v} ms")
print("total ~",round(tot),"ms -> max rate",round(1000/tot,1),"Hz; local-window mode (no retrieval, 3 tiles):",round(5+15+3*15+3*21.6+3+2),"ms")
print("== covariance head params ==")
d=64; enc=2*(4*d*d+2*d*4*d)+ 16*d; mlp=(d+32)*128+128*64+64*7
print("approx params",enc+mlp)
print("== test set size for coverage ==")
for n in (1000,2000): print(n,"fixes -> 95% coverage +-",round(1.96*math.sqrt(.95*.05/n)*100,1),"pct")
print("false-fix rate <=1% at 95% conf, zero events:",math.ceil(math.log(0.05)/math.log(0.99)),"accepted fixes; with rate 0.5% observed need ~", "use Clopper-Pearson")
from scipy.stats import beta
for k,n in ((5,1000),(10,2000)):
    print(f"{k} false fixes in {n}: 95% upper bound {beta.ppf(0.95,k+1,n-k)*100:.2f}%")
