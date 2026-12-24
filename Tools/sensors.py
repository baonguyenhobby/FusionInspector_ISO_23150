"""Per-sensor processing -> ISO 23150 sensor-level outputs + measurement records for fusion.
Radar  -> RDI (radar detection interface) entities, ISO 23150 9.3 / Annex A.4
LiDAR  -> sensor-level PMOI (cluster objects, single-shot, no tracking), 9.? / Annex A.2
Camera -> CDI-style detections (azimuth/elevation extent + estimated range), 9.5 / Annex A.4
All positions in the ego vehicle frame (ISO 8855: x fwd, y left, z up; origin = rear-axle ground point)."""
import numpy as np, cv2, json, sys
from scipy import ndimage
from nusc import *
from cam import Yolo

RMS=np.array([0.005,0.006,0.008,0.011,0.014,0.018,0.023,0.029,0.038,0.049,0.063,0.081,0.105,0.135,0.174,0.224,
              0.288,0.371,0.478,0.616,0.794,1.023,1.317,1.697,2.187,2.817,3.630,4.676,6.025,7.762,10.0,15.0])  # ARS408 rms code table
PDH0_EXIST={0:0.0,1:87.5,2:62.5,3:37.5,4:17.5,5:5.0,6:0.5,7:0.0}   # 1 - mid false-alarm probability, %
RADAR_DIM=7.0  # nuScenes radar: no elevation

def ego_xyz(pts_s,Ts2e): return pts_s@Ts2e[:3,:3].T+Ts2e[:3,3]

def radar_scan(d):
    r=read_radar(d['filename']); Ts=d['T_s2e']
    ok=(r['invalid_state']==0)&(r['ambig_state']==3)
    r=r[ok]
    p_s=np.c_[r['x'],r['y'],r['z']].astype(float)
    rng=np.hypot(p_s[:,0],p_s[:,1]); az=np.arctan2(p_s[:,1],p_s[:,0])
    u=np.c_[np.cos(az),np.sin(az)]
    vr_rel=(u*np.c_[r['vx'],r['vy']]).sum(1)          # relative radial velocity (sensor frame)
    vr_gnd=(u*np.c_[r['vx_comp'],r['vy_comp']]).sum(1) # ego-motion compensated (over ground)
    p_e=ego_xyz(p_s,Ts)
    sx=RMS[np.clip(r['x_rms'],0,31)]; sy=RMS[np.clip(r['y_rms'],0,31)]; sv=RMS[np.clip(r['vx_rms'],0,31)]
    ents=[]
    for i in range(len(r)):
        sr=float(np.hypot(sx[i]*np.cos(az[i]),sy[i]*np.sin(az[i]))); saz=float(np.hypot(sx[i]*np.sin(az[i]),sy[i]*np.cos(az[i]))/max(rng[i],1))
        ents.append({'Detection ID':int(i),
            'Existence probability – detection level':PDH0_EXIST[int(r['pdh0'][i])],
            'Time stamp difference – detection level':0.0,
            'Position {radial distance, azimuth, elevation}':[round(float(rng[i]),3),round(float(az[i]),5),0.0],
            'Position {radial distance, azimuth, elevation} – error':[round(sr,3),round(saz,5),None],
            'Relative velocity {radial distance}':round(float(vr_rel[i]),3),
            'Relative velocity {radial distance} – error':round(float(sv[i]),3),
            'Radar cross section':round(float(r['rcs'][i]),1),
            'Detection ambiguity probability':0.0,
            'Object ID reference – detection level':None})
    meas={'p_e':p_e[:,:2],'vr_gnd':vr_gnd,'u_s':u,'sx':sx,'sy':sy,'rcs':r['rcs'].astype(float),'dyn':r['dyn_prop'].astype(int)}
    return ents,meas

def lidar_scan(d):
    P=read_lidar(d['filename']); pe=ego_xyz(P[:,:3].astype(float),d['T_s2e'])
    m=(np.abs(pe[:,0])<60)&(np.abs(pe[:,1])<60)&~((np.abs(pe[:,0]-1.0)<3.2)&(np.abs(pe[:,1])<1.3))
    pe=pe[m]
    # local ground: min z over 1 m cells, then min over 5x5 cell neighbourhood
    gi=((pe[:,:2]+60)//1.0).astype(int); G=np.full((120,120),9.0)
    np.minimum.at(G,(gi[:,0],gi[:,1]),pe[:,2]); G=ndimage.minimum_filter(G,5); G[G>8]=0
    h=pe[:,2]-G[gi[:,0],gi[:,1]]
    ob=(h>0.3)&(h<3.0); po=pe[ob]; ho=h[ob]
    C=0.25; ci=((po[:,:2]+60)//C).astype(int); occ=np.zeros((480,480),bool); occ[ci[:,0],ci[:,1]]=True
    far=np.zeros_like(occ); fm=np.hypot(po[:,0],po[:,1])>25; far[ci[fm,0],ci[fm,1]]=True
    dil=ndimage.binary_dilation(occ,iterations=1)|ndimage.binary_dilation(far,iterations=3)  # range-adaptive gap tolerance
    lab,n=ndimage.label(dil,structure=np.ones((3,3)))
    pl=lab[ci[:,0],ci[:,1]]
    objs=[]
    order=np.argsort(pl); pl_s=pl[order]; starts=np.searchsorted(pl_s,np.arange(1,n+2))
    for k in range(n):
        idx=order[starts[k]:starts[k+1]]
        q=po[idx]; hh=ho[idx].max(); far_c=np.hypot(*q[:,:2].mean(0))>25
        if len(idx)<(3 if far_c else 5): continue
        (cx,cy),(a,b),ang=cv2.minAreaRect(q[:,:2].astype(np.float32))
        L,W=max(a,b),min(a,b); yaw=np.deg2rad(ang)+(0 if a>=b else np.pi/2)
        yaw=(yaw+np.pi/2)%np.pi-np.pi/2
        ped=(L<1.3 and W<1.0 and 0.9<hh<2.1)
        veh=(1.0<L<13 and W<3.6 and 0.9<hh<2.9 and not (L>4 and W<0.6)) or (L>5 and W>1.8 and hh>=2.9 and L<14)
        if far_c and not (ped or veh):   # sparse far returns: partial views, accept unless pole-like
            veh=(hh>0.5 and L<13 and W<3.6 and not (hh>2.2 and L<0.8))
        if not (ped or veh): continue
        rng=float(np.hypot(cx,cy))
        if abs(cx-1.0)<3.6 and abs(cy)<1.7: continue   # ego body / sensor mounts
        objs.append({'pos':[float(cx),float(cy)],'L':float(L),'W':float(W),'H':float(hh),'yaw':float(yaw),'n':int(len(idx)),'ped':bool(ped),'range':rng})
    return objs,pe[::8]  # decimated points for plotting

def cam_scan(d,yolo):
    img=cv2.imread(DATA+d['filename']); dets=yolo(img)
    K=np.array(d['calib']['camera_intrinsic']); Ki=np.linalg.inv(K); Ts=d['T_s2e']; R=Ts[:3,:3]; t=Ts[:3,3]
    out=[]
    for i,(b,cls,cf) in enumerate(dets):
        u0,v0,u1,v1=b; uc=(u0+u1)/2
        def ray(u,v): return R@(Ki@np.array([u,v,1.0]))
        rc=ray(uc,(v0+v1)/2); az=float(np.arctan2(rc[1],rc[0])); el=float(np.arctan2(rc[2],np.hypot(rc[0],rc[1])))
        rb=ray(uc,v1)  # bottom-centre ray -> flat ground (z=0 in ego frame)
        rng=None
        if rb[2]<-1e-3:
            s=-t[2]/rb[2]; g=t+s*rb; rng=float(np.hypot(g[0]-t[0],g[1]-t[1]))
            if rng>80: rng=None
        a0=np.arctan2(ray(u1,v0)[1],ray(u1,v0)[0]); a1=np.arctan2(ray(u0,v0)[1],ray(u0,v0)[0])
        e0=np.arctan2(ray(uc,v1)[2],1); e1=np.arctan2(ray(uc,v0)[2],1)
        out.append({'Detection ID':i,'Existence probability – detection level':round(cf*100,1),
            'Time stamp difference – detection level':0.0,
            'Position {radial distance, azimuth, elevation}':[None if rng is None else round(rng,2),round(az,5),round(el,5)],
            'Position {radial distance, azimuth, elevation} – error':[None if rng is None else round(0.12*rng+0.8,2),0.006,0.006],
            'Extent {azimuth, elevation}':[round(float(a1-a0),5),round(float(e1-e0),5)],
            'Number of valid detection classifications':1,
            'Detection classification type':cls,'Detection classification type – confidence':round(cf*100,1),
            '_bbox_px':[round(float(x),1) for x in b],'_cam_xy':[float(t[0]),float(t[1])]})
    return out
