"""All 6 nuScenes cameras -> ISO 23150 CDI. YOLOv8n boxes come from cam6_yolo.json (Tools/yolo6.py, OpenCV DNN);
the box -> CDI conversion is the same as for CAM_FRONT (sensors.cam_scan): bearing about the camera, flat-ground range."""
import os, json, pickle, collections, numpy as np
from nusc import META, SCENE, T
OUT=os.environ.get('FUSION_OUT','out'); YOLO=os.environ.get('CAM6_YOLO','cam6_yolo.json')
CAMS=['CAM_FRONT_LEFT','CAM_FRONT','CAM_FRONT_RIGHT','CAM_BACK_LEFT','CAM_BACK','CAM_BACK_RIGHT']
def cam_records():
    L=lambda n: json.load(open(META+n+'.json'))
    sc=[s for s in L('scene') if s['name']==SCENE][0]; st={s['token'] for s in L('sample') if s['scene_token']==sc['token']}
    cs={c['token']:c for c in L('calibrated_sensor')}; sen={s['token']:s for s in L('sensor')}; ep={e['token']:e for e in L('ego_pose')}
    out=[]
    for d in L('sample_data'):
        if d['sample_token'] not in st: continue
        c=cs[d['calibrated_sensor_token']]; ch=sen[c['sensor_token']]['channel']
        if ch not in CAMS: continue
        d['channel']=ch; d['calib']=c; d['ego']=ep[d['ego_pose_token']]
        d['T_s2e']=T(c['translation'],c['rotation']); d['T_e2g']=T(d['ego']['translation'],d['ego']['rotation']); out.append(d)
    return out
def to_cdi(d,boxes):
    K=np.array(d['calib']['camera_intrinsic']); Ki=np.linalg.inv(K); Ts=d['T_s2e']; R=Ts[:3,:3]; t=Ts[:3,3]
    ray=lambda u,v: R@(Ki@np.array([u,v,1.0])); out=[]
    for i,(cls,cf,u0,v0,u1,v1) in enumerate(boxes):
        uc=(u0+u1)/2; rc=ray(uc,(v0+v1)/2); az=float(np.arctan2(rc[1],rc[0])); el=float(np.arctan2(rc[2],np.hypot(rc[0],rc[1])))
        rb=ray(uc,v1); rng=None
        if rb[2]<-1e-3:
            s=-t[2]/rb[2]; g=t+s*rb; rng=float(np.hypot(g[0]-t[0],g[1]-t[1]))
            if rng>80: rng=None
        a0=np.arctan2(ray(u1,v0)[1],ray(u1,v0)[0]); a1=np.arctan2(ray(u0,v0)[1],ray(u0,v0)[0])
        e0=np.arctan2(ray(uc,v1)[2],1); e1=np.arctan2(ray(uc,v0)[2],1)
        out.append({'Detection ID':i,'Existence probability – detection level':round(cf*100,1),'Time stamp difference – detection level':0.0,
            'Position {radial distance, azimuth, elevation}':[None if rng is None else round(rng,2),round(az,5),round(el,5)],
            'Position {radial distance, azimuth, elevation} – error':[None if rng is None else round(0.12*rng+0.8,2),0.006,0.006],
            'Extent {azimuth, elevation}':[round(float((a1-a0+np.pi)%(2*np.pi)-np.pi),5),round(float(e1-e0),5)],
            'Number of valid detection classifications':1,'Detection classification type':cls,'Detection classification type – confidence':round(cf*100,1),
            '_bbox_px':[u0,v0,u1,v1],'_cam_xy':[float(t[0]),float(t[1])]})
    return out
if __name__=='__main__':
    Y=json.load(open(YOLO)); C=pickle.load(open(OUT+'/sensor_cache20.pkl','rb'))
    C=[r for r in C if not r[1].startswith('CAM_')]
    n=collections.Counter()
    for d in cam_records():
        if d['token'] in Y:
            dets=to_cdi(d,Y[d['token']]); C.append((d['timestamp']*1e-6,d['channel'],d,dets,None)); n[d['channel']]+=len(dets)
    C.sort(key=lambda r:r[0]); pickle.dump(C,open(OUT+'/sensor_cache20.pkl','wb'))
    print('CDI detections per camera',dict(n),'total',sum(n.values()))
