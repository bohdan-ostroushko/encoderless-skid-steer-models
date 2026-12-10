import pickle, numpy as np
from scipy.stats import wilcoxon
def multipletests(p,method='holm'):
    import numpy as np
    p=np.asarray(p); o=np.argsort(p); m=len(p); adj=np.empty(m); run=0
    for i,j in enumerate(o):
        run=max(run,(m-i)*p[j]); adj[j]=min(1,run)
    return None,adj
D = pickle.load(open("paired2.pkl", "rb")); V = pickle.load(open("v3a.pkl", "rb"))
rng = np.random.default_rng(7)
def wm(v): v=np.array(v); return (v[:,0]*v[:,2]).sum()/v[:,2].sum(), (v[:,1]*v[:,2]).sum()/v[:,2].sum()
def cb(v):
    v=np.array(v); o=[]
    for _ in range(2000):
        s=v[rng.integers(0,len(v),len(v))]; o.append((s[:,0]*s[:,2]).sum()/s[:,2].sum())
    return np.percentile(o,[2.5,97.5])
ph="Фізична (сіра скринька)"
names={"mlp":"Нейромережа (MLP)","hyb":"Гібридна (фізична + MLP)","arx":"Лінійна ARX","gbt":"Градієнтний бустинг","none":"Без моделі (стан не змінюється)"}
for sf in ("Паркет","Плитка"):
    print("==",sf)
    P = {k:[(m,h,c) for (m,c),(h,_) in zip(*D[(sf,n,20)])] for k,n in names.items()}
    P["phys"]=[(m,h,c) for (m,c),(h,_) in zip(*D[(sf,ph,20)])]
    P["kin"]=V[(sf,"kin",20)]
    for H in (5,10,20,50):
        print("  kin H",H,"%.2f cm %.1f deg"%(100*wm(V[(sf,'kin',H)])[0],wm(V[(sf,'kin',H)])[1]), [round(100*wm([(m,h,c) for (m,c),(h,_) in zip(*D[(sf,n,H)])])[0],2) for n in (ph,names['none'])])
    m,h=wm(P["kin"]); ci=cb(P["kin"]); print("  kin 2s pos %.2f [%.2f-%.2f] head %.1f"%(100*m,100*ci[0],100*ci[1],h))
    m,h=wm(P["none"]); print("  none head %.1f"%h)
    pv={}; pvh={}
    for k in ("kin","mlp","hyb","arx","gbt"):
        a=np.array([x[0] for x in P["phys"]]); b=np.array([x[0] for x in P[k]])
        ah=np.array([x[1] for x in P["phys"]]); bh=np.array([x[1] for x in P[k]])
        pv[k]=wilcoxon(a,b).pvalue; pvh[k]=wilcoxon(ah,bh).pvalue
        print("   phys-%s pos %.2f p=%.4f wins(other better) %d/%d | head %.2f p=%.4f"%(k,100*(a-b).mean(),pv[k],((a-b)>0).sum(),len(a),(ah-bh).mean(),pvh[k]))
    for lab,d in (("pos",pv),("head",pvh)):
        ks=list(d); adj=multipletests([d[k] for k in ks],method="holm")[1]
        print("  Holm",lab,{k:round(x,4) for k,x in zip(ks,adj)})
    for s in (1,2,3):
        for k in ("mlp_v","hyb_v"):
            m,h=wm(V[(sf,k,s)]); print("  valsens",k,s,"%.2f cm %.1f deg"%(100*m,h))
    print("  orig mlp %.2f hyb %.2f phys %.2f"%(100*wm(P['mlp'])[0],100*wm(P['hyb'])[0],100*wm(P['phys'])[0]))
