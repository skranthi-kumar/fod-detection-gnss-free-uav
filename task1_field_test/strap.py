import cv2, numpy as np, json
from common import photo
S=json.load(open("scale.json")); out={}
for lab,d in S.items():
    im=cv2.imread(photo(d['n'])); hsv=cv2.cvtColor(im,cv2.COLOR_BGR2HSV)
    m=((hsv[...,0]>95)&(hsv[...,0]<135)&(hsv[...,1]>50)&(hsv[...,2]<150)&(hsv[...,2]>15)).astype(np.uint8)
    m=cv2.morphologyEx(m,cv2.MORPH_OPEN,np.ones((5,5),np.uint8))
    n,l,st,c=cv2.connectedComponentsWithStats(m)
    if n<2: out[lab]=None; print(lab,'no strap'); continue
    i=1+np.argmax(st[1:,4]); area=st[i,4]
    if area<1500: out[lab]=None; print(lab,'small',area); continue
    # strap width = 2*max distance transform (thickness)
    dt=cv2.distanceTransform((l==i).astype(np.uint8),cv2.DIST_L2,5)
    th=2*np.percentile(dt[l==i],95)
    out[lab]=dict(area=int(area),thick=float(th),cy=float(c[i][1]/d['H']))
    print(lab,area,round(th,1),round(c[i][1]/d['H'],2))
json.dump(out,open("strap.json","w"))
