"""20 Hz (50 ms) fusion cycle: inputs processed asynchronously in time order; at each 50 ms tick the
fused PMOI is predicted to the tick time and emitted (ISO 23150 'Time stamp – prediction')."""
import sys, os, json, time, pickle, copy, numpy as np
sys.path.insert(0,os.path.dirname(__file__))
from nusc import *; from sensors import *; from fusion import Fusion, Track; from mapprior import MapPrior
OUT=os.environ.get('FUSION_OUT','out'); CYC=0.05
s=Scene(); mp=MapPrior()
cache=OUT+'/sensor_cache20.pkl'
if os.path.exists(cache): C=pickle.load(open(cache,'rb'))
else:
    y=Yolo(); C=[]; t0=time.time()
    for ch,v in s.ch.items():
        for d in v:
            if ch.startswith('RADAR'): ents,meas=radar_scan(d); C.append((d['timestamp']*1e-6,ch,d,ents,meas))
            elif ch=='LIDAR_TOP': objs,pts=lidar_scan(d); C.append((d['timestamp']*1e-6,ch,d,objs,pts))
            elif ch=='CAM_FRONT': dets=cam_scan(d,y); C.append((d['timestamp']*1e-6,ch,d,dets,None))
    C.sort(key=lambda r:r[0]); pickle.dump(C,open(cache,'wb')); print('sensor stage',round(time.time()-t0,1),'s')
T0=np.ceil(C[0][0]/CYC)*CYC   # first tick
def pose_at(t):
    L=[r for r in C if r[1]=='LIDAR_TOP']; ts=np.array([r[0] for r in L]); i=np.searchsorted(ts,t)
    i=min(max(i,1),len(L)-1); a,b=L[i-1][2]['T_e2g'],L[i][2]['T_e2g']; w=np.clip((t-ts[i-1])/(ts[i]-ts[i-1]),0,1.5)
    M=a.copy(); M[:3,3]=a[:3,3]+w*(b[:3,3]-a[:3,3])
    ya=np.arctan2(a[1,0],a[0,0]); yb=np.arctan2(b[1,0],b[0,0]); yw=ya+w*((yb-ya+np.pi)%(2*np.pi)-np.pi)
    M[:2,:2]=[[np.cos(yw),-np.sin(yw)],[np.sin(yw),np.cos(yw)]]; return M
def run(use,tag):
    Track._next=1; F=Fusion(use,mp); msgs=[]; k=0; tlast=None; arrivals=[]; refs={}
    tick=T0
    for t,ch,d,a,b in C+[(1e18,None,None,None,None)]:
        while tick<t and tick<=C[-1][0]+CYC+1e-9:
            k+=1; Te=pose_at(tick)
            saved=[(tr.x.copy(),tr.P.copy(),tr.t) for tr in F.tracks]
            F._predict(tick); m=F.pmoi(tick,k,Te,tlast if tlast else tick)
            for tr,(x,P,tt) in zip(F.tracks,saved): tr.x,tr.P,tr.t=x,P,tt   # emission must not alter filter state
            m['_arrivals']=arrivals; arrivals=[]; m['_T_e2g']=Te.tolist(); msgs.append(m); tick=round(tick+CYC,6)
        if ch is None: break
        Te=d['T_e2g']; arrivals.append((ch,d['token']))
        if ch.startswith('RADAR'): F.radar(t,b,Te,d['T_s2e'])
        elif ch.startswith('CAM_'): F.camera(t,a,Te,d['T_s2e'])
        else: F.lidar(t,a,Te); F.manage(t,Te[:2,3]); tlast=t
        refs[d['token']]=list(F.last_ref)
    json.dump(msgs,open(f'{OUT}/pmoi20_{tag}.json','w')); json.dump(refs,open(f'{OUT}/refs20_{tag}.json','w'))
    return msgs
if __name__=='__main__':
    for use,tag in [(('lidar',),'L'),(('lidar','radar'),'LR'),(('lidar','radar','camera'),'LRC')]:
        t=time.time(); m=run(use,tag); print(tag,len(m),'cycles',round(time.time()-t,1),'s objs/cycle',round(np.mean([len(x['objects']) for x in m]),1))
