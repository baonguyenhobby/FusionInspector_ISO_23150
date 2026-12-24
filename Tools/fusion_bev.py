"""Tracker mode 'BEV': BEVFusion objects (6 cameras + LiDAR, smart-sensor PMOI at 2 Hz keyframes) fused with
radar RDI detections (~13 Hz x 5) in the same EKF/GNN tracker, emitted every 50 ms as ISO 23150 PMOI."""
import numpy as np
from scipy.stats import chi2
from fusion import Fusion, Track, maha

BEV2PMOCT={'car':'PMOCT_Car','truck':'PMOCT_Truck','bus':'PMOCT_Bus','trailer':'PMOCT_OtherVehicle',
           'construction_vehicle':'PMOCT_OtherVehicle','pedestrian':'PMOCT_Pedestrian','motorcycle':'PMOCT_Motorbike','bicycle':'PMOCT_Bicycle'}
PED={'pedestrian'}

def yaw_q(q):
    w,x,y,z=q; return float(np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z)))

def bev_to_ego(dets,Te):
    """results_nusc boxes (global) -> ego-frame object hypotheses."""
    Ti=np.linalg.inv(Te); R2=Ti[:2,:2]; ego_yaw=np.arctan2(Te[1,0],Te[0,0]); out=[]
    for i,b in enumerate(dets):
        p=Ti@np.r_[b['translation'],1]; v=R2@np.array(b['velocity'][:2])
        w,l,h=b['size']
        out.append({'idx':i,'cls':b['detection_name'],'score':float(b['detection_score']),'x':float(p[0]),'y':float(p[1]),'z':float(p[2]),
                    'yaw':float((yaw_q(b['rotation'])-ego_yaw+np.pi)%(2*np.pi)-np.pi),'l':float(l),'w':float(w),'h':float(h),
                    'vx':float(v[0]),'vy':float(v[1]),'g':np.array(b['translation'][:2]),'gv':np.array(b['velocity'][:2]),'gyaw':yaw_q(b['rotation'])})
    return out

class FusionBEV(Fusion):
    def __init__(s,mapprior=None,assoc_thr=0.15,birth_thr=0.3,radar=True):
        super().__init__(('radar',) if radar else (),mapprior)
        s.assoc_thr=assoc_thr; s.birth_thr=birth_thr; s.last_bev=None
        s.rad_margin=0.3; s.rad_gate=1.5; s.rad_sigma=0.8
    # Radar = velocity sensor only: points inside a track's (enlarged) box update the velocity along the line of
    # sight (Doppler, ego-compensated). Positions come from BEVFusion; radar reflection points are not box centres.
    def radar(s,t,meas,Te,Ts):
        s.last_ref=[None]*len(meas['p_e'])
        if 'radar' not in s.use or len(meas['p_e'])==0: return
        s._predict(t)
        pg=(meas['p_e']@Te[:2,:2].T)+Te[:2,3]; sg=(Te@Ts[:,3])[:2]; vr=meas['vr_gnd']
        for tr in s.tracks:
            if not tr.confirmed: continue
            yaw=getattr(tr,'yaw_meas',0.0); c,sn=np.cos(yaw),np.sin(yaw)
            d=pg-tr.x[:2]; lon=d@np.array([c,sn]); lat=d@np.array([-sn,c])
            inside=(np.abs(lon)<tr.dim[0]/2+s.rad_margin)&(np.abs(lat)<tr.dim[1]/2+s.rad_margin)
            if inside.sum()==0: continue
            u=pg[inside]-sg; u/=np.linalg.norm(u,axis=1,keepdims=True); um=u.mean(0); um/=np.linalg.norm(um)
            z=float(np.median(vr[inside])); h=float(um@tr.x[2:])
            if abs(z-h)>s.rad_gate: continue                     # Doppler disagrees: different reflector
            Hm=np.zeros((1,4)); Hm[0,2:]=um
            tr.update(np.array([z]),np.array([h]),Hm,np.array([[s.rad_sigma**2]]),'radar')
            tr.hits-=1                                           # radar does not count towards existence/confirmation
            for q in np.where(inside)[0]: s.last_ref[int(q)]=tr.id
    def bev(s,t,objs,Te):
        s._predict(t); s.last_bev=t; s.last_ref=[None]*len(objs)
        use=[o for o in objs if o['cls'] in BEV2PMOCT and o['score']>=s.assoc_thr]
        H=np.eye(4)
        def R(o):
            sp=0.25+0.01*np.hypot(o['x'],o['y']); return np.diag([sp*sp,sp*sp,0.6**2,0.6**2])
        C=np.full((len(s.tracks),len(use)),1e6)
        for i,tr in enumerate(s.tracks):
            for j,o in enumerate(use):
                if (o['cls'] in PED)!=(tr.kind=='ped'): continue
                if np.hypot(*(tr.x[:2]-o['g']))>6: continue
                H2=H[:2]; C[i,j]=maha(tr,o['g'],tr.x[:2],H2,R(o)[:2,:2])   # gate on position only
        used=set()
        for i,j in s._assign(C,chi2.ppf(0.995,2)):
            tr=s.tracks[i]; o=use[j]; tr.update(np.r_[o['g'],o['gv']],tr.x,H,R(o),'bev'); used.add(j)
            s._absorb(tr,o); s.last_ref[o['idx']]=tr.id
        for j,o in enumerate(use):
            if j in used or o['score']<s.birth_thr: continue
            sp=0.25+0.01*np.hypot(o['x'],o['y'])
            tr=Track(t,o['g'],'bev',cls='ped' if o['cls'] in PED else 'veh',v=o['gv'],P=np.diag([sp*sp,sp*sp,1.0,1.0]))
            tr.exist=o['score']; tr.nbev=0; s._absorb(tr,o); s.tracks.append(tr); s.last_ref[o['idx']]=tr.id
        # missed tracks
        for tr in s.tracks:
            if tr.last.get('bev',-1)!=t: tr.exist*=0.55
    def _absorb(s,tr,o):
        tr.nbev=getattr(tr,'nbev',0)+1
        tr.exist=0.5*tr.exist+0.5*o['score'] if tr.nbev>1 else o['score']
        c=BEV2PMOCT[o['cls']]; tr.cls[c]=tr.cls.get(c,0)+o['score']
        a=0.5 if tr.nbev>1 else 1.0
        tr.dim=[tr.dim[0]*(1-a)+o['l']*a,tr.dim[1]*(1-a)+o['w']*a,tr.dim[2]*(1-a)+o['h']*a]
        tr.yaw_meas=o['gyaw']; tr.kind='ped' if o['cls'] in PED else 'veh'
        if tr.nbev>=2 or o['score']>=0.5: tr.confirmed=True
    def manage(s,t,ego_xy):
        keep=[]
        for tr in s.tracks:
            since_bev=t-tr.last.get('bev',-1e9); since_any=t-max(tr.last.values())
            dead=since_bev>1.2 or tr.exist<0.05 or np.hypot(*(tr.x[:2]-ego_xy))>70
            if not dead: keep.append(tr)
        keep.sort(key=lambda tr:(-tr.confirmed,-tr.exist)); out=[]
        for tr in keep:
            if any(o.kind==tr.kind and np.hypot(*(o.x[:2]-tr.x[:2]))<(0.5 if tr.kind=='ped' else 1.2) for o in out): continue
            out.append(tr)
        s.tracks=out
        for tr in s.tracks:
            tr.ms='MS_Measured' if 'bev' in tr.upd_cycle else ('MS_PartlyMeasured' if tr.upd_cycle else 'MS_Predicted')
            if tr.speed>1.5 and t-tr.t0>1.0: tr.moved=True
    def moving(s,tr,t):
        sv=np.sqrt(max(np.trace(tr.P[2:,2:])/2,1e-6)); return tr.speed>(0.7 if tr.kind=='ped' else 1.0) and tr.speed>3*sv
    def reportable(s,tr,t): return tr.confirmed and tr.exist>=0.2
