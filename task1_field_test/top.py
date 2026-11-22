import cv2, numpy as np, json
from PIL import Image, ImageDraw
from common import photo
S=json.load(open("scale.json")); R=json.load(open("results.json"))
def zmap(g):
    g=g.astype(np.float32); bg=cv2.medianBlur(g.astype(np.uint8),31).astype(np.float32); r=g-bg
    return r/(np.sqrt(cv2.blur(r*r,(61,61)))+1e-3)
tiles=[]; rec={}
for lab in ["B3","B5","B6","B9","C4","B10","B12","B16","B18","B20","C5","C6"]:
    r=R[lab]; d=S[lab]; im=cv2.imread(photo(d['n']),0)
    k=0.548/r['gsd_native']; img=cv2.resize(im,None,fx=1/k,fy=1/k,interpolation=cv2.INTER_AREA) if k>1.01 else im
    H,W=img.shape; y0,x0=int(.05*H),int(.10*W); c=img[y0:int(.70*H), x0:int(.85*W)]
    zs=cv2.blur(zmap(c),(5,5))*5
    for sign,nm in ((1,'b'),(-1,'d')):
        yy,xx=np.unravel_index(np.argmax(sign*zs),zs.shape)
        crop=c[max(0,yy-25):yy+25, max(0,xx-25):xx+25]
        t=Image.fromarray(crop).resize((150,150),Image.NEAREST).convert("RGB")
        ImageDraw.Draw(t).text((3,3),f"{lab}{nm} {sign*zs[yy,xx]:.0f}",fill="red"); tiles.append(t)
sheet=Image.new("RGB",(150*8,150*3),"white")
for i,t in enumerate(tiles): sheet.paste(t,((i%8)*150,(i//8)*150))
sheet.save("top.jpg")
