"""Central asynchronous object-level fusion (EKF + GNN) of LiDAR clusters, radar detections and camera bearings.
State per track (global ENU frame): [x, y, vx, vy], CV model (ISO 23150 A.2.10 TMM_ConstantVelocity).
Output: one ISO 23150 PMOI message per LiDAR cycle, objects in ego vehicle frame (ISO 8855), MT_Absolute velocities."""
import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.stats import chi2

CLS_PRIOR={'veh':'PMOCT_Car','ped':'PMOCT_Pedestrian'}

class Track:
    _next=1
    def __init__(s,t,xy,src,cls=None,v=None,P=None):
        s.id=Track._next; Track._next+=1
        s.x=np.r_[xy,(v if v is not None else [0,0])].astype(float)
        s.P=np.diag([0.5**2,0.5**2,5.0**2,5.0**2]) if P is None else P
        s.t=t; s.t0=t; s.hits=1; s.nh={src:1}; s.born=src; s.last={src:t}; s.src_hist={src}; s.confirmed=False
        s.dim=[4.5,1.9,1.6] if cls!='ped' else [0.7,0.7,1.7]; s.yaw=0.0
        s.cls={}; s.kind=cls or 'veh'; s.moved=False; s.ms='MS_New'; s.upd_cycle=set()
        s.exist=0.3
    def predict(s,t,qa):
        dt=t-s.t
        if dt<=0: return
        F=np.eye(4); F[0,2]=F[1,3]=dt
        G=np.array([[dt*dt/2,0],[0,dt*dt/2],[dt,0],[0,dt]]); Q=G@G.T*qa**2
        s.x=F@s.x; s.P=F@s.P@F.T+Q; s.t=t
    def update(s,z,h,H,R,src):
        y=z-h; S=H@s.P@H.T+R; K=s.P@H.T@np.linalg.inv(S)
        s.x=s.x+K@y; s.P=(np.eye(4)-K@H)@s.P; s.P=(s.P+s.P.T)/2
        s.hits+=1; s.nh[src]=s.nh.get(src,0)+1; s.last[src]=s.t; s.src_hist.add(src); s.upd_cycle.add(src)
        s.exist=min(0.999,s.exist+(1-s.exist)*0.35)
    @property
    def speed(s): return float(np.hypot(s.x[2],s.x[3]))

def maha(tr,z,h,H,R):
    S=H@tr.P@H.T+R; y=z-h; return float(y@np.linalg.solve(S,y))

class Fusion:
    def __init__(s,use=('lidar','radar','camera'),mapprior=None):
        s.use=set(use); s.tracks=[]; s.map=mapprior
        s.qa={'veh':2.0,'ped':1.0}
    # ---------- helpers
    def _predict(s,t):
        for tr in s.tracks: tr.predict(t,s.qa[tr.kind])
    def _assign(s,C,gate):
        if C.size==0: return []
        C=np.where(C>gate,1e6,C); r,c=linear_sum_assignment(C)
        return [(i,j) for i,j in zip(r,c) if C[i,j]<1e6]
    # ---------- LiDAR clusters (positions in ego frame) -> global
    def lidar(s,t,objs,Te):
        s.last_ref=[None]*len(objs)
        if 'lidar' not in s.use: return
        s._predict(t)
        Z=[];K=[];M=[];OI=[]
        for oi,q in enumerate(objs):
            g=(Te@np.r_[q['pos'],0,1])[:2]
            if s.map is not None:
                if q['ped'] and not s.map.near_road(g)[0]: continue
                if not q['ped'] and not s.map.on_road(g)[0]: continue
            Z.append(g); K.append('ped' if q['ped'] else 'veh'); M.append(q); OI.append(oi)
        H=np.array([[1,0,0,0],[0,1,0,0.]])
        Rv=lambda q: np.eye(2)*(0.35+0.25*min(q['L'],6)/2)**2
        C=np.array([[maha(tr,z,tr.x[:2],H,Rv(m)) for z,m in zip(Z,M)] for tr in s.tracks]).reshape(len(s.tracks),len(Z))
        # kind compatibility
        for i,tr in enumerate(s.tracks):
            for j,k in enumerate(K):
                if tr.confirmed and tr.kind!=k and not (tr.kind=='veh' and M[j]['L']<1.3): C[i,j]=1e6
        used=set()
        for i,j in s._assign(C,chi2.ppf(0.995,2)):
            tr=s.tracks[i]; tr.update(Z[j],tr.x[:2],H,Rv(M[j]),'lidar'); used.add(j); s.last_ref[OI[j]]=tr.id
            a=0.3; m=M[j]
            if tr.kind=='veh':
                tr.dim=[float(np.clip(tr.dim[0]*(1-a)+max(m['L'],3.8 if m['range']>20 else m['L'])*a,1.0,14)),float(np.clip(tr.dim[1]*(1-a)+max(m['W'],1.6 if m['range']>20 else m['W'])*a,0.6,3.2)),tr.dim[2]*(1-a)+m['H']*a]
            else: tr.dim=[0.7,0.7,tr.dim[2]*(1-a)+m['H']*a]
            ego_yaw=np.arctan2(Te[1,0],Te[0,0]); tr.yaw_meas=m['yaw']+ego_yaw
            tr.Lraw=0.7*getattr(tr,'Lraw',m['L'])+0.3*m['L']; tr.Hraw=0.7*getattr(tr,'Hraw',m['H'])+0.3*m['H']
            tr.road=s.map.raw_on(Z[j]) if s.map is not None else True
        for j,z in enumerate(Z):
            if j in used: continue
            if any(np.hypot(*(tr.x[:2]-z))<(1.0 if K[j]=='ped' else 2.5) for tr in s.tracks): continue  # fragment of an existing object
            s.tracks.append(Track(t,z,'lidar',cls=K[j]))
    # ---------- radar detections (clustered per scan)
    def radar(s,t,meas,Te,Ts):
        s.last_ref=[None]*len(meas['p_e'])   # ISO 23150 A.4.3 Object ID reference – detection level
        if 'radar' not in s.use or len(meas['p_e'])==0: return
        s._predict(t)
        pg=(meas['p_e']@Te[:2,:2].T)+Te[:2,3]; sg=(Te@Ts[:,3])[:2]
        Rsg=Te[:3,:3]@Ts[:3,:3]
        vr=meas['vr_gnd']
        # cluster points of the same reflector group (distance <1.8 m and |dvr|<1 m/s)
        n=len(pg); lab=-np.ones(n,int); k=0
        for i in range(n):
            if lab[i]>=0: continue
            st=[i]; lab[i]=k
            while st:
                a=st.pop(); dd=np.hypot(*(pg-pg[a]).T)
                for b in np.where((lab<0)&(dd<2.5)&(np.abs(vr-vr[a])<1.5))[0]: lab[b]=k; st.append(b)
            k+=1
        Z=[]
        for c in range(k):
            idx=lab==c; p=pg[idx].mean(0); v=float(np.median(vr[idx]))
            sx=float(np.mean(meas['sx'][idx])); sy=float(np.mean(meas['sy'][idx]))
            Rp=Rsg[:2,:2]@np.diag([max(sx,0.4)**2,max(sy,0.4)**2])@Rsg[:2,:2].T + np.eye(2)*0.5**2
            Z.append((p,v,Rp,idx.sum()))
        def hH(tr,p):
            d=p-sg; r=np.hypot(*d); u=d/r if r>0.1 else np.array([1.,0])
            hv=u@tr.x[2:]
            Hm=np.zeros((3,4)); Hm[0,0]=Hm[1,1]=1; Hm[2,2:]=u
            return np.r_[tr.x[:2],hv],Hm
        Rfull=lambda Rp: np.block([[Rp,np.zeros((2,1))],[np.zeros((1,2)),np.array([[0.4**2]])]])
        C=np.full((len(s.tracks),len(Z)),1e6)
        for i,tr in enumerate(s.tracks):
            for j,(p,v,Rp,_) in enumerate(Z):
                if np.hypot(*(tr.x[:2]-p))>8: continue
                h,Hm=hH(tr,p); C[i,j]=maha(tr,np.r_[p,v],h,Hm,Rfull(Rp))
        used=set()
        for i,j in s._assign(C,chi2.ppf(0.995,3)):
            tr=s.tracks[i]; p,v,Rp,_=Z[j]; h,Hm=hH(tr,p); tr.update(np.r_[p,v],h,Hm,Rfull(Rp),'radar'); used.add(j)
            for q in np.where(lab==j)[0]: s.last_ref[int(q)]=tr.id
            tr.nrm=getattr(tr,'nrm',0)+(abs(v)>1.0); tr.nrs=getattr(tr,'nrs',0)+(abs(v)<=0.5)
        # radar-only birth for clearly moving reflectors on the road (beyond dense lidar coverage)
        for j,(p,v,Rp,npts) in enumerate(Z):
            if j in used or abs(v)<2.0: continue
            rng=np.hypot(*(p-Te[:2,3]))
            if rng<35: continue
            if s.map is not None and not s.map.on_road(p)[0]: continue
            if any(np.hypot(*(tr.x[:2]-p))<6 for tr in s.tracks): continue
            u=(p-sg)/np.hypot(*(p-sg))
            P=np.diag([1.0,1.0,4.0**2,4.0**2]); s.tracks.append(Track(t,p,'radar',cls='veh',v=u*v,P=P))
    # ---------- camera (bearing + flat-ground range, class)
    def camera(s,t,dets,Te,Ts):
        s.last_ref=[None]*len(dets)
        if 'camera' not in s.use or not dets: return
        s._predict(t)
        cg=(Te@Ts[:,3])[:2]; base=np.arctan2(Te[1,0],Te[0,0])
        Z=[]
        for d in dets:
            r,az,el=d['Position {radial distance, azimuth, elevation}']
            # azimuth here is measured in the ego frame about the camera position
            Z.append((az+base,r,d))
        def hH(tr):
            dx,dy=tr.x[0]-cg[0],tr.x[1]-cg[1]; r2=dx*dx+dy*dy; r=np.sqrt(r2)
            h=np.array([np.arctan2(dy,dx),r]); Hm=np.array([[-dy/r2,dx/r2,0,0],[dx/r,dy/r,0,0]]); return h,Hm
        def R(r): return np.diag([0.012**2,(0.15*r+1.0)**2 if r else 1e4])
        C=np.full((len(s.tracks),len(Z)),1e6)
        for i,tr in enumerate(s.tracks):
            h,Hm=hH(tr)
            if h[1]>70: continue
            for j,(az,r,d) in enumerate(Z):
                y=np.r_[(az-h[0]+np.pi)%(2*np.pi)-np.pi, (r-h[1]) if r else 0]
                kind_ok=(d['Detection classification type']=='PMOCT_Pedestrian')==(tr.kind=='ped') or not tr.confirmed
                if not kind_ok: continue
                S=Hm@tr.P@Hm.T+R(r if r else h[1]); C[i,j]=float(y@np.linalg.solve(S,y))+0.02*h[1]  # prefer nearer (unoccluded) track
        pairs=s._assign(C,chi2.ppf(0.99,2)); usedc={j for _,j in pairs}
        for i,j in pairs:
            s.last_ref[j]=s.tracks[i].id
            tr=s.tracks[i]; az,r,d=Z[j]; h,Hm=hH(tr)
            z=np.r_[h[0]+((az-h[0]+np.pi)%(2*np.pi)-np.pi), r if r else h[1]]
            Rm=R(r) if r else np.diag([0.012**2,1e4])
            tr.update(z,h,Hm,Rm,'camera')
            c=d['Detection classification type']; tr.cls[c]=tr.cls.get(c,0)+d['Detection classification type – confidence']/100
    # ---------- track management, called once per output cycle
    def manage(s,t,ego_xy):
        keep=[]
        for tr in s.tracks:
            age=t-tr.t0; since=t-max(tr.last.values())
            in_lidar=np.hypot(*(tr.x[:2]-ego_xy))<50
            if 'lidar' not in tr.upd_cycle and in_lidar and 'lidar' in s.use: tr.exist*=0.92
            if not tr.confirmed:
                nl=tr.nh.get('lidar',0); nr=tr.nh.get('radar',0); nc=tr.nh.get('camera',0)
                if tr.born=='lidar' and age>=0.3 and nl>=3 and (nl+nr+nc)>=5:
                    if tr.kind=='veh' or nc>=2 or nl>=10: tr.confirmed=True
                if tr.born=='camera' and age>=0.4 and nc>=3 and (nl>=2 or nr>=3): tr.confirmed=True
                if tr.born=='radar' and age>=0.6 and (nr>=8 and tr.speed>2.0 or nl>=2): tr.confirmed=True
            tr.mv_cnt=min(getattr(tr,'mv_cnt',0)+1,40) if s._moving_now(tr,t) else max(getattr(tr,'mv_cnt',0)-2,0)
            if tr.speed>1.5 and age>1.0: tr.moved=True
            if tr.kind=='ped' and tr.speed>3.5 and age>0.8: tr.kind='veh'; tr.dim=[4.0,1.8,tr.dim[2]]   # fast 'pedestrian' = partial vehicle view
            if tr.kind=='veh' and getattr(tr,'Lraw',2)<0.9 and tr.speed<2.0 and tr.nh.get('lidar',0)>5 and age>1: tr.kind='ped'; tr.dim=[0.7,0.7,tr.dim[2]]
            tr.ms='MS_New' if tr.hits<=1 else ('MS_Measured' if len(tr.upd_cycle)>1 or 'lidar' in tr.upd_cycle else ('MS_PartlyMeasured' if tr.upd_cycle else 'MS_Predicted'))
            dead=(since>(1.2 if tr.confirmed else 0.35)) or tr.exist<0.08 or np.trace(tr.P[:2,:2])>40
            if np.hypot(*(tr.x[:2]-ego_xy))>75: dead=True
            if not dead: keep.append(tr)
        # merge duplicates
        keep.sort(key=lambda tr:(-tr.confirmed,-tr.nh.get('lidar',0),-tr.hits)); out=[]
        def dup(o,tr):
            if o.kind!=tr.kind: return False
            d=tr.x[:2]-o.x[:2]
            if tr.kind=='ped': return np.hypot(*d)<0.8
            if np.hypot(*d)<1.8: return True
            if o.speed>2 and np.hypot(*(tr.x[2:]-o.x[2:]))<2.5:      # same moving vehicle seen as several reflectors
                h=o.x[2:]/o.speed; return abs(d@h)<5.5 and abs(d[0]*h[1]-d[1]*h[0])<1.8
            return False
        for tr in keep:
            if any(dup(o,tr) for o in out): continue
            out.append(tr)
        s.tracks=out
    def moving(s,tr,t): return getattr(tr,'mv_cnt',0)>=14
    def _moving_now(s,tr,t):
        sv=np.sqrt(max(np.trace(tr.P[2:,2:])/2,1e-6))
        if tr.kind=='ped': return tr.speed>0.9 and tr.speed>2.0*sv and t-tr.t0>0.8
        ok=tr.speed>1.5 and tr.speed>2.5*sv and t-tr.t0>0.8
        if 'radar' in s.use: ok=ok and getattr(tr,'nrm',0)>=3 and getattr(tr,'nrm',0)>getattr(tr,'nrs',0)
        return ok
    def reportable(s,tr,t):
        # report gate (ProFusion2-style 'situation refinement'): suppress static clutter that survived tracking
        if s.moving(tr,t): return True
        cam=any(v>=3.0 for v in tr.cls.values()) and ((tr.nh.get('lidar',0)>=4 and (tr.kind=='ped' or getattr(tr,'Lraw',0)>=2.0)) or (tr.born=='camera' and tr.nh.get('radar',0)+tr.nh.get('lidar',0)>=4))
        if cam: return True
        if tr.kind=='veh':
            return getattr(tr,'road',False) and getattr(tr,'Lraw',0)>=3.0 and 1.2<=getattr(tr,'Hraw',0)<=2.6 and tr.nh.get('lidar',0)>=14
        return False
    # ---------- ISO 23150 PMOI message (ego frame)
    def pmoi(s,t,cycle,Te,t_meas):
        Ti=np.linalg.inv(Te); R2=Ti[:2,:2]; ego_yaw=np.arctan2(Te[1,0],Te[0,0])
        objs=[]
        for tr in s.tracks:
            if not tr.confirmed or not s.reportable(tr,t): continue
            p=(Ti@np.r_[tr.x[:2],0,1])[:2]; v=R2@tr.x[2:]
            Pp=R2@tr.P[:2,:2]@R2.T; Pv=R2@tr.P[2:,2:]@R2.T
            if tr.cls: c=max(tr.cls,key=tr.cls.get); conf=100*tr.cls[c]/sum(tr.cls.values())
            else: c=CLS_PRIOR[tr.kind] if tr.kind=='ped' else ('PMOCT_Truck' if tr.dim[0]>7 else 'PMOCT_OtherVehicle'); conf=40.0
            yaw=np.arctan2(tr.x[3],tr.x[2]) if tr.speed>1.0 else getattr(tr,'yaw_meas',ego_yaw)
            if tr.speed<=1.0 and hasattr(tr,'yaw_meas') and tr.kind=='veh':
                yaw=getattr(tr,'yaw_meas')
            yaw_e=(yaw-ego_yaw+np.pi)%(2*np.pi)-np.pi
            sv_=np.sqrt(max(np.trace(tr.P[2:,2:])/2,1e-6)); ms='MS_Moving' if (s.moving(tr,t) or (tr.speed>3.0 and tr.speed>4*sv_)) else ('MS_StoppedMoving' if tr.moved else 'MS_Stationary')
            objs.append({
              'Object ID':tr.id,'Existence probability – object level':round(100*tr.exist,1),
              'Age':round(t-tr.t0,2),'Number of valid observations – object level':tr.hits,
              'Measurement status – object level':tr.ms,'Tracking motion model':'TMM_ConstantVelocity',
              'Number of valid potentially moving object classifications':1,
              'Potentially moving object classification type':c,
              'Potentially moving object classification type – confidence':round(conf,1),
              'Reference point':'RP_MidsideMidwidthMidheight',
              'Position – object level {x, y, z}':[round(float(p[0]),3),round(float(p[1]),3),round(tr.dim[2]/2,2)],
              'Position – object level {x, y, z} – error':[round(float(np.sqrt(Pp[0,0])),3),round(float(np.sqrt(Pp[1,1])),3),None],
              'Orientation {yaw, pitch, roll}':[round(float(yaw_e),4),None,None],
              'Bounding box extent {length, width, height}':[round(tr.dim[0],2),round(tr.dim[1],2),round(tr.dim[2],2)],
              'Velocity {x, y, z} – object level':[round(float(v[0]),3),round(float(v[1]),3),None],
              'Velocity {x, y, z} – object level – error':[round(float(np.sqrt(Pv[0,0])),3),round(float(np.sqrt(Pv[1,1])),3),None],
              'Movement status':ms,
              '_contributing_sensors':sorted(k for k,tt in tr.last.items() if t-tt<0.5)})
        hdr={'Interface version ID {major, minor, patch}':[1,0,0],'Interface ID':'PMOI','Sensor ID':'FUSION_ECU',
             'Number of valid serving sensors':len(s.use) if s.use!={'radar','lidar','camera'} else 7,
             'Time stamp – measurement':round(t_meas,6),'Time stamp – prediction':round(t,6),
             'Cycle counter':cycle,'Interface cycle time':0.05,'Data qualifier':'DQ_Normal',
             'Motion type':'MT_Absolute','Vehicle coordinate system type – header':'ISO 8855 (rear-axle ground origin)',
             'Recognised potentially moving objects – status':'enabled',
             'Number of valid potentially moving objects':len(objs)}
        for tr in s.tracks: tr.upd_cycle=set()
        return {'header':hdr,'objects':objs}
