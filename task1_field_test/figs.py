import cv2, numpy as np, json
from PIL import Image, ImageDraw, ImageFont
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from common import photo
S=json.load(open("scale.json")); R=json.load(open("results.json"))
try: F=ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",22)
except: F=None
def load(lab): return cv2.imread(photo(S[lab]['n']))
# F1 overview sheet with group labels
grp={**{k:"1.5 m" for k in ["A12","A13","A14","A15","A16","A17","A18","A19","A20","B1","B2","B3","B4","B5","B6","B9","C3","C4"]},
     **{k:"1.0 m" for k in [f"B{i}" for i in range(10,19)]},**{k:"0.5 m" for k in ["B19","B20","C5","C6","C7"]},
     **{k:"angled" for k in ["B7","B8","C1","C2"]},**{f"A{i}":"concrete" for i in range(1,12)}}
labs=list(S.keys()); T=240; cols=10; rows=(len(labs)+cols-1)//cols
sheet=Image.new("RGB",(cols*T,rows*T),"white")
for i,l in enumerate(labs):
    im=Image.open(photo(S[l]['n'])); im.thumbnail((T-6,T-6))
    x,y=(i%cols)*T,(i//cols)*T; sheet.paste(im,(x+3,y+3)); d=ImageDraw.Draw(sheet)
    d.rectangle((x+3,y+3,x+150,y+30),fill="white"); d.text((x+6,y+5),f"{l} {grp.get(l,'')}",fill="red",font=F)
sheet.save("../figures/f1_overview.jpg",quality=82)
# F2 candidate overlay on clean asphalt B4
def zmap(g):
    g=g.astype(np.float32); bg=cv2.medianBlur(g.astype(np.uint8),31).astype(np.float32); r=g-bg
    return r/(np.sqrt(cv2.blur(r*r,(61,61)))+1e-3)
im=load("B4"); g=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY); H,W=g.shape
y0,y1,x0,x1=int(.05*H),int(.70*H),int(.10*W),int(.85*W)
zs=cv2.blur(zmap(g[y0:y1,x0:x1]),(5,5))*5
ov=im[y0:y1,x0:x1].copy()
for sign,t,col in ((-1,12,(0,0,255)),(1,8,(0,200,0))):
    n,l,st,c=cv2.connectedComponentsWithStats(((sign*zs)>t).astype(np.uint8))
    for cx,cy in c[1:]: cv2.circle(ov,(int(cx),int(cy)),14,col,3)
crop=ov[:900,:900]; cv2.imwrite("../figures/f2_candidates.jpg",crop,[cv2.IMWRITE_JPEG_QUALITY,85])
# F3 top candidates (relabel)
Image.open("top.jpg").save("../figures/f3_top_candidates.jpg",quality=90)
# F4 washer at 0.548 vs 2x2 binned 1.096
zs5=None; im5=load("B5"); g5=cv2.cvtColor(im5,cv2.COLOR_BGR2GRAY); H,W=g5.shape
c5=g5[int(.05*H):int(.70*H),int(.10*W):int(.85*W)]; z5=cv2.blur(zmap(c5),(5,5))*5
yy,xx=np.unravel_index(np.argmax(z5),z5.shape); a=c5[yy-40:yy+40,xx-40:xx+40]
b=cv2.resize(cv2.resize(a,(40,40),interpolation=cv2.INTER_AREA),(80,80),interpolation=cv2.INTER_NEAREST)
pa=Image.fromarray(cv2.resize(a,(320,320),interpolation=cv2.INTER_NEAREST)); pb=Image.fromarray(cv2.resize(b,(320,320),interpolation=cv2.INTER_NEAREST))
f4=Image.new("L",(660,350),255); f4.paste(pa,(0,30)); f4.paste(pb,(340,30)); d=ImageDraw.Draw(f4)
d.text((5,3),"0.548 mm/px (rig)",fill=0,font=F); d.text((345,3),"1.096 mm/px (2x2 binned)",fill=0,font=F); f4.save("../figures/f4_washer_binning.png")
# F5 chart: candidates per m2 by height group
groups={"1.5 m":["B3","B4","B5","B6","C3"],"1.0 m":["B12","B13","B14","B15","B17"],"0.5 m":["B19","B20","C6","C7"],"angled":["B7","B8"]}
ks=["dark>8","dark>12","bright>8","bright>12"]; fig,ax=plt.subplots(figsize=(8,4))
x=np.arange(len(groups)); w=0.2
for i,k in enumerate(ks):
    v=[np.median([R[l][k] for l in ls]) for ls in groups.values()]
    ax.bar(x+(i-1.5)*w,[max(t,0.5) for t in v],w,label=k.replace(">"," score > "))
ax.set_yscale("log"); ax.set_xticks(x); ax.set_xticklabels([f"{g}\n(n={len(v)})" for g,v in groups.items()])
ax.set_ylabel("FOD-like spots per m² (median)"); ax.set_title("Clean asphalt at 0.548 mm/px: false candidates by capture height")
ax.legend(fontsize=8); plt.tight_layout(); plt.savefig("../figures/f5_candidates_chart.png",dpi=130)
for k,ls in groups.items(): print(k,{kk:float(np.median([R[l][kk] for l in ls])) for kk in ks+['max_dark','max_bright']})
