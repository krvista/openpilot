"""How far is the model's lane centre from the factory camera's, by the model's own line uncertainty - beyond what probability and width already filter.
  python line_uncertainty.py FOLDER_OF_ARCHIVES"""
import numpy as np,glob,os,sys
from scipy.ndimage import maximum_filter1d as mx
R=[]
for f in sorted(glob.glob(os.path.join(sys.argv[1], '*.npz'))):
    d=np.load(f)
    if 'fcam_l' not in d.files or len(d['T'])<30000: continue
    g=lambda k:np.asarray(d[k],float)
    v=g('v'); s=slice(None,None,5)
    yl,yr,sl,sr,pl,pr,fl,fr,ql,qr=(g(k) for k in ('ll_y_l','ll_y_r','ll_std_l','ll_std_r','ll_p_l','ll_p_r','fcam_l','fcam_r','fcam_ql','fcam_qr'))
    w=yr-yl; hand=mx((abs(g('tq_s'))>=120).astype(float),200)>0
    turn=mx(((g('lb')>0)|(g('rb')>0)|(g('lcs')>0)).astype(float),600)>0
    base=(v>=45)&(g('lat')>0)&~hand&~turn&(w>2.5)&(w<4.6)&np.isfinite(yl+yr+sl+sr)
    rain=(g('rain_act')>0)|(g('wiper')>0)
    ok=(ql==3)&(qr==3)&(abs(fl)<2.0)&(abs(fr)<2.0)
    e=(yl+yr)/2-(fl+fr)/2
    k=base&ok&(np.minimum(pl,pr)>.8)
    if k.sum()<3000: continue
    off=np.median(e[k])
    R.append(np.c_[np.full(len(v),int(os.path.basename(f)[:-4],16)),v,np.maximum(sl,sr),np.minimum(pl,pr),e-off,(yl-fl),(yr-fr),w,rain,ok,abs(g('k_model')),base,d['T']][s][base[s]])
A=np.vstack(R)
print('drives',len(R),'hours hands-off >=45 km/h',round(len(A)*.05/3600,2))
S,P,E,OK,RN=A[:,2],A[:,3],abs(A[:,4])*100,A[:,9]>0,A[:,8]>0
wt=np.clip((P-.5)/.3,0,1)
print('today weight: full %.1f %%, partly %.1f, zero %.1f'%tuple(100*np.mean(x) for x in (wt>=1,(wt>0)&(wt<1),wt<=0)))
print('\nsigma bin  | share of time at FULL weight | factory camera usable | centre error cm: median 90% 95% 99% | >20 cm %')
F=wt>=1; b=[0,.05,.07,.1,.15,.2,.3,.5,9]
for a,c in zip(b,b[1:]):
    m=F&(S>=a)&(S<c); u=m&OK
    if u.sum()<100: print('%.2f-%.2f'%(a,c),'%.2f %% n too small (%d usable)'%(100*m.sum()/F.sum(),u.sum())); continue
    print('%.2f-%.2f | %.2f %% | %.0f %% | %5.1f %5.1f %5.1f %5.1f | %.2f'%(a,c,100*m.sum()/F.sum(),100*u.sum()/m.sum(),*np.percentile(E[u],[50,90,95,99]),100*np.mean(E[u]>20)))
