import cv2, numpy as np, glob, json
from common import photo
n1="1b7244da 563c27e5 04040bac 21d2944f c4926b52 ed751600 af50a5c5 0cb5eee8 7b87665b 2387596e 88075932 8f9d9188 f84ce8d1 e2a372ab a8681a15 b2332cb3 b36e466e 46918955 e1cba5d7 742062d4".split()
n2="315438be 43af3f3a f22ca1f3 91a4f6a0 d7c7808f 98a9be08 2f5253f1 8e907e3d addaca74 97237a74 db7c6737 66fe99cb 4296d08a 3ea3714b fade0e51 6e98b9b8 471f8054 8fd36fd6 778b77eb b247b0bf".split()
n3="8b21ef8a de0a95e3 cbc16675 04efdaa4 8dbd1f3c bc282f18 3627cf3a".split()
frames=[(f"A{i+1}",n) for i,n in enumerate(n1)]+[(f"B{i+1}",n) for i,n in enumerate(n2)]+[(f"C{i+1}",n) for i,n in enumerate(n3)]
def grain(g):
    # texture scale: radius where radial autocorrelation of high-passed patch drops to 0.5
    g=g.astype(np.float32); g=g-cv2.GaussianBlur(g,(0,0),25)
    F=np.fft.fft2(g); ac=np.real(np.fft.ifft2(F*np.conj(F))); ac=np.fft.fftshift(ac); ac/=ac.max()
    c=np.array(ac.shape)//2; prof=[]
    for r in range(1,40):
        t=np.linspace(0,2*np.pi,64,endpoint=False)
        prof.append(np.mean(ac[(c[0]+r*np.sin(t)).astype(int),(c[1]+r*np.cos(t)).astype(int)]))
    prof=np.array(prof); i=np.argmax(prof<0.5)
    return (i)+ (prof[i-1]-0.5)/(prof[i-1]-prof[i]) if i>0 else np.nan
out={}
for lab,n in frames:
    im=cv2.imread(photo(n),0); H,W=im.shape
    bands=[]
    for y0 in (0.05,0.35,0.65):
        y=int(y0*H); s=int(min(W,H)*0.28); x=int(W*0.36)
        bands.append(grain(im[y:y+s, x:x+s]))
    out[lab]=dict(n=n,W=W,H=H,top=bands[0],mid=bands[1],bot=bands[2])
    print(lab,W,H,[round(b,2) for b in bands])
json.dump(out,open("scale.json","w"),default=float)
