import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
labs=["Baseline\n(YOLOv8s-P2,\n2 camera sets)","Lighting choice:\none colour set\nat night","Detector:\nYOLO11n-P2","Motion-aware\ntiling"]
v=[49.5,24.8,7.0,5.6]; cut=["","−50%","−86%","−89%"]
fig,ax=plt.subplots(figsize=(11,5))
cols=["#9aa4ad","#f2b134","#e08e0b","#2c7a3b"]
b=ax.bar(labs,v,color=cols,width=0.6)
for i,x in enumerate(v):
    ax.text(i,x+1,f"{x} TFLOP/s",ha="center",fontsize=11,weight="bold")
    if cut[i]: ax.text(i,x+5,cut[i],ha="center",fontsize=12,color="#2c7a3b",weight="bold")
for i in range(3): ax.annotate("",xy=(i+0.7,v[i+1]+0.5),xytext=(i+0.3,v[i]-0.5),arrowprops=dict(arrowstyle="->",color="#555",lw=1.2))
ax.axhline(36,ls="--",color="#1f6fb2"); ax.text(3.35,37,"one NVIDIA L4 at a realistic 30% efficiency ≈ 36 TFLOP/s",ha="right",color="#1f6fb2",fontsize=9.5)
ax.set_ylabel("detector load, TFLOP/s"); ax.set_ylim(0,58)
ax.set_title("Task 2 — where the real compute savings come from (night detector load)",fontsize=13,weight="bold")
for s in ("top","right"): ax.spines[s].set_visible(False)
ax.text(1.5,52,"night runs at ~15% of one L4 → no extra hardware, power or cooling",ha="center",fontsize=10.5,style="italic")
plt.tight_layout(); plt.savefig("t2_compute.png",dpi=140)
