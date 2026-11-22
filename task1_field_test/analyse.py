import cv2, numpy as np, json
from common import photo
S=json.load(open("scale.json"))
H15=0.548  # mm/px at ~1.5 m, from tape in A17 [measured 0.51-0.58]
groups={}
for k in ["A12","A13","A14","A15","A16","A17","A18","A19","A20"]+[f"B{i}" for i in range(1,10)]+["C3","C4"]: groups[k]=(1.5,'straight' if k not in('B7','B8') else 'angled')
for k in [f"B{i}" for i in range(10,19)]: groups[k]=(1.0,'straight')
for k in ["B19","B20","C5","C6","C7"]: groups[k]=(0.5,'straight')
for k in ["B7","B8"]: groups[k]=(1.5,'angled')
def zmap(g):
    g=g.astype(np.float32)
    bg=cv2.medianBlur(g.astype(np.uint8),31).astype(np.float32)
    r=g-bg
    sd=np.sqrt(cv2.blur(r*r,(61,61)))+1e-3
    return r/sd
res={}
for lab,(h,ang) in groups.items():
    d=S[lab]; im=cv2.imread(photo(d['n']),0)
    gsd=H15*h/1.5
    k=0.548/gsd
    img=cv2.resize(im,None,fx=1/k,fy=1/k,interpolation=cv2.INTER_AREA) if k>1.01 else im
    H,W=img.shape
    # analyse central region away from feet: crop middle 60% width, top 70% height
    c=img[int(.05*H):int(.70*H), int(.10*W):int(.85*W)]
    z=zmap(c)
    # 3mm object ~5.5px -> mean z over 5x5 window (object-scale filter)
    zs=cv2.blur(z,(5,5))*5   # sum/sqrt(n) approx CNR for 25px if independent
    area_m2=c.size*(0.548e-3)**2
    out={}
    for t in (5,8,12):
        for sign,name in ((1,'bright'),(-1,'dark')):
            m=((sign*zs)>t).astype(np.uint8)
            n,_,st,_=cv2.connectedComponentsWithStats(m)
            out[f'{name}>{t}']=round((n-1)/area_m2,1)
    # strongest blobs = likely seeded objects
    out['max_bright']=round(float(zs.max()),1); out['max_dark']=round(float(-zs.min()),1)
    out['texture_sd_grey']=round(float(np.std(c - cv2.GaussianBlur(c,(0,0),15))),1)
    out['gsd_native']=round(gsd,3); out['area_m2']=round(area_m2,2)
    res[lab]=dict(h=h,ang=ang,**out); print(lab,h,ang,out)
json.dump(res,open("results.json","w"))
