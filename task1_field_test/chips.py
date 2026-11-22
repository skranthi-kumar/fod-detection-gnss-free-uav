import cv2, numpy as np, json
from skimage.feature import blob_log
from common import photo
S=json.load(open("scale.json"))
def chip(g):
    g=cv2.GaussianBlur(g,(0,0),0.8).astype(float)/255
    b=blob_log(g, min_sigma=2, max_sigma=30, num_sigma=29, threshold=0.12)
    if len(b)<20: return np.nan,len(b)
    return float(np.median(b[:,2])*np.sqrt(2)),len(b)
res={}
for lab,d in S.items():
    im=cv2.imread(photo(d['n']),0); H,W=im.shape; s=int(min(W,H)*0.22)
    r=[]
    for yf in (0.08,0.45):   # top and middle bands, centre-left to avoid feet
        y=int(yf*H); x=int(W*0.30); r.append(chip(im[y:y+s,x:x+s]))
    res[lab]=r; print(lab,[ (round(a,1),n) for a,n in r])
json.dump(res,open("chips.json","w"))
