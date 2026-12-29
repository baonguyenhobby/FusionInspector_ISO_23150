"""20 FPS BEV + camera video where video frame k-1 == fusion cycle k (50 ms).
Camera panel: the 360 deg surround of the 6 cameras from Tools/render_pano.py (PANO_DIR, default OUT/pano),
or CAM_FRONT alone if that is missing.
Also writes pick data: per frame, the pixel polygon of every fused object and the pixel position of
every radar point / camera box shown, so a viewer can map mouse clicks back to ISO 23150 rows."""
import sys, os, json, pickle, subprocess, numpy as np, cv2
sys.path.insert(0,os.path.dirname(__file__))
from nusc import *
from render import S, BW, CX, CY, grid
# Fused-object colours by ISO 23150 classification (BGR). Ground truth is green, so no class uses green.
COL={'PMOCT_Car':(0,165,255),'PMOCT_Truck':(0,90,255),'PMOCT_Bus':(40,40,230),'PMOCT_OtherVehicle':(225,225,225),
     'PMOCT_Pedestrian':(255,170,80),'PMOCT_Bicycle':(255,110,190),'PMOCT_Motorbike':(255,110,190)}
def legend(img):
    x0,y0,w,h=668,8,226,268
    roi=img[y0:y0+h,x0:x0+w]; img[y0:y0+h,x0:x0+w]=(roi*0.25).astype(np.uint8)
    cv2.rectangle(img,(x0,y0),(x0+w,y0+h),(90,90,90),1)
    T(img,'Legend',(x0+8,y0+18),0.48,(255,255,255))
    y=y0+40
    T(img,'Fused objects (PMOI), by class:',(x0+8,y),0.38,(200,200,200)); y+=18
    for name,key in [('Car','PMOCT_Car'),('Truck','PMOCT_Truck'),('Bus','PMOCT_Bus'),('Pedestrian','PMOCT_Pedestrian'),
                     ('Bicycle / motorbike','PMOCT_Bicycle'),('Other vehicle (trailer, constr.)' if BEVMODE else 'Vehicle, class unknown*','PMOCT_OtherVehicle')]:
        cv2.rectangle(img,(x0+12,y-9),(x0+32,y+1),COL[key],2,cv2.LINE_AA); T(img,name,(x0+42,y),0.4,COL[key]); y+=17
    cv2.rectangle(img,(x0+12,y-9),(x0+32,y+1),(0,200,0),1,cv2.LINE_AA); T(img,'Ground truth (nuScenes)',(x0+42,y),0.4,(0,200,0)); y+=17
    cv2.arrowedLine(img,(x0+12,y-4),(x0+32,y-4),(200,200,200),1,cv2.LINE_AA,tipLength=0.35); T(img,'Velocity (x 0.7 s)',(x0+42,y),0.4,(200,200,200)); y+=17
    cv2.circle(img,(x0+22,y-4),2,(110,110,110),-1); T(img,'LiDAR points',(x0+42,y),0.4,(170,170,170)); y+=17
    cv2.circle(img,(x0+18,y-4),2,(255,80,255),-1,cv2.LINE_AA); cv2.circle(img,(x0+27,y-4),2,(150,60,150),-1,cv2.LINE_AA)
    T(img,'Radar RDI (bright = moving)',(x0+42,y),0.4,(255,80,255)); y+=17
    if BEVMODE:
        cv2.rectangle(img,(x0+12,y-9),(x0+32,y+1),BEVCOL,1,cv2.LINE_AA); T(img,'BEVFusion detection (2 Hz)',(x0+42,y),0.4,BEVCOL); y+=17
    else:
        cv2.line(img,(x0+12,y-4),(x0+32,y-4),(0,170,255),1,cv2.LINE_AA); T(img,'Camera CDI bearing',(x0+42,y),0.4,(0,170,255)); y+=17
    cv2.rectangle(img,(x0+19,y-10),(x0+25,y+2),(255,255,255),1); T(img,'Ego vehicle',(x0+42,y),0.4,(255,255,255)); y+=17
    T(img,'BEVFusion: 6 cameras + LiDAR' if BEVMODE else '* no camera classification yet',(x0+8,y),0.34,(150,150,150))
OUT=os.environ.get('FUSION_OUT','out'); TAG=sys.argv[1] if len(sys.argv)>1 else 'LRC'
W,H=1700,900
CAMX,CAMY,CAMS=900,0,0.5   # camera panel position; CAM_FRONT tile scale when no panorama is available
# 360 deg surround panel (6 cameras, Tools/render_pano.py): frame k-1 = cycle k, plus pick rectangles of all CDI boxes
PANO_DIR=os.environ.get('PANO_DIR',OUT+'/pano')
PANO=cv2.VideoCapture(PANO_DIR+'/pano_panel_20fps.mp4') if os.path.exists(PANO_DIR+'/pano_panel_20fps.mp4') else None
PANO_VIS={v['cycle']:v['cdi_vis'] for v in json.load(open(PANO_DIR+'/pano_vis.json'))} if PANO is not None else {}
print('camera panel:','360 deg surround from '+PANO_DIR if PANO is not None else 'CAM_FRONT only')
C=pickle.load(open(OUT+'/sensor_cache20.pkl','rb')); M=json.load(open(f'{OUT}/pmoi20_{TAG}.json'))
BEVMODE=(TAG=='BEV')
BEVE=pickle.load(open(OUT+'/bev_events.pkl','rb')) if BEVMODE else []
BEV_SHOW_S=0.1          # a 2 Hz BEVFusion detection set is drawn for 0.1 s after its keyframe
BEVCOL=(200,200,0)      # teal (BGR)
MET=json.load(open(OUT+'/metrics20.json'))[TAG] if os.path.exists(OUT+'/metrics20.json') else None
s=Scene(); G0=grid(); keys=[(smp['timestamp']*1e-6,smp['token']) for smp in s.samples]
def px(x,y): return (CX-y*S, CY-x*S)
def ipx(x,y): a,b=px(x,y); return int(round(a)),int(round(b))
def corners(x,y,yaw,l,w):
    c=np.array([[l/2,w/2],[l/2,-w/2],[-l/2,-w/2],[-l/2,w/2]]); R=np.array([[np.cos(yaw),-np.sin(yaw)],[np.sin(yaw),np.cos(yaw)]])
    return (c@R.T)+[x,y]
T=lambda im,t,xy,sc=0.5,c=(220,220,220),th=1: cv2.putText(im,t,xy,cv2.FONT_HERSHEY_SIMPLEX,sc,c,th,cv2.LINE_AA)
ff=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r','20','-i','-',
   '-c:v','libx264','-preset','slow','-crf',os.environ.get('CRF','26'),'-tune','animation','-g','1','-pix_fmt','yuv420p','-movflags','+faststart',f'{OUT}/fusion_bev_{TAG}_20fps.mp4'],stdin=subprocess.PIPE)
t_ref=M[0]['header']['Time stamp – prediction']-0.05
ci=0; last_lidar=None; last_radar={}; last_cam={}; tileimg={}; tiletok={}; bi=0; last_bev=None
pick=[]
for m in M:
    tick=m['header']['Time stamp – prediction']; k=m['header']['Cycle counter']
    while ci<len(C) and C[ci][0]<=tick+1e-9:
        t,ch,d,a,b=C[ci]; ci+=1
        if ch=='LIDAR_TOP': last_lidar=(d,b)
        elif ch.startswith('RADAR'): last_radar[ch]=(d,a,b)
        elif ch.startswith('CAM_'): last_cam[ch]=(d,a)
    while bi<len(BEVE) and BEVE[bi][0]<=tick+1e-9: last_bev=BEVE[bi]; bi+=1
    Te=np.array(m['_T_e2g']); Ti=np.linalg.inv(Te); img=G0.copy()
    if last_lidar:                                    # LiDAR points of latest sweep (re-expressed in tick pose)
        d,P=last_lidar; Pg=P[:,:3]@d['T_e2g'][:3,:3].T+d['T_e2g'][:3,3]; Pe=(Pg-Te[:3,3])@Te[:3,:3]
        u=(CX-Pe[:,1]*S).astype(int); v=(CY-Pe[:,0]*S).astype(int); ok=(u>=0)&(u<BW)&(v>=0)&(v<H); img[v[ok],u[ok]]=(110,110,110)
    rvis=[]
    for ch,(d,ents,mr) in last_radar.items():
        pg=(mr['p_e']@d['T_e2g'][:2,:2].T)+d['T_e2g'][:2,3]; pe=(pg-Te[:2,3])@Te[:2,:2]
        for i,((x,y),vr) in enumerate(zip(pe,mr['vr_gnd'])):
            q=px(x,y)
            if 0<=q[0]<BW and 0<=q[1]<H:
                cv2.circle(img,ipx(x,y),2,(255,80,255) if abs(vr)>1 else (150,60,150),-1,cv2.LINE_AA); rvis.append([d['token'],i,round(q[0],1),round(q[1],1)])
    cvis=[]; bvis=[]
    if BEVMODE and last_bev is not None and tick-last_bev[0]<=BEV_SHOW_S:
        for o in last_bev[3]:
            if o['score']<0.3: continue
            g=Ti@np.r_[o['g'],0,1]; q=corners(g[0],g[1],o['gyaw']-np.arctan2(Te[1,0],Te[0,0]),o['l'],o['w'])
            pp=[px(*p) for p in q]; cv2.polylines(img,[np.array([[int(round(a)),int(round(b))] for a,b in pp])],True,BEVCOL,1,cv2.LINE_AA)
            bvis.append([last_bev[2]['token'],o['idx'],[round(c,1) for p in pp for c in p]])
    for ch_,(d,dets) in last_cam.items():
        Tc=d['T_s2e']
        Tcg=d['T_e2g']@Tc; cpos=(Ti@Tcg[:,3])[:2]; dyaw=np.arctan2(Te[1,0],Te[0,0])-np.arctan2(d['T_e2g'][1,0],d['T_e2g'][0,0])
        for i,dd in enumerate(dets):
            r,az,el=dd['Position {radial distance, azimuth, elevation}']; rr=r or 40; a2=az-dyaw
            if not BEVMODE: cv2.line(img,ipx(*cpos),ipx(cpos[0]+rr*np.cos(a2),cpos[1]+rr*np.sin(a2)),(0,170,255),1,cv2.LINE_AA)
            if PANO is None and ch_=='CAM_FRONT':
                u0,v0,u1,v1=dd['_bbox_px']; cvis.append([d['token'],i,round(CAMX+u0*CAMS,1),round(CAMY+v0*CAMS,1),round(CAMX+u1*CAMS,1),round(CAMY+v1*CAMS,1)])
    kb=[kk for kk in keys if kk[0]<=tick+1e-3]; ka=[kk for kk in keys if kk[0]>tick+1e-3]   # interpolated GT, display only
    if kb:
        k0=kb[-1]; k1=ka[0] if ka else k0; w=0 if k1==k0 else (tick-k0[0])/(k1[0]-k0[0]); A1={a2['instance_token']:a2 for a2 in s.ann[k1[1]]}
        for a2 in s.ann[k0[1]]:
            if a2['category'].startswith(('movable','static')): continue
            b2=A1.get(a2['instance_token'])
            if b2 is None and w>0.05: continue
            b2=b2 or a2; tr_=(1-w)*np.array(a2['translation'])+w*np.array(b2['translation'])
            y0_,y1_=yaw_of(a2['rotation']),yaw_of(b2['rotation']); yw=y0_+w*((y1_-y0_+np.pi)%(2*np.pi)-np.pi)
            g=Ti@np.r_[tr_,1]; q=corners(g[0],g[1],yw-np.arctan2(Te[1,0],Te[0,0]),a2['size'][1],a2['size'][0])
            cv2.polylines(img,[np.array([ipx(*p) for p in q])],True,(0,200,0),1,cv2.LINE_AA)
    polys=[]
    for o in m['objects']:
        x,y,_=o['Position – object level {x, y, z}']; l,w_,h=o['Bounding box extent {length, width, height}']; yaw=o['Orientation {yaw, pitch, roll}'][0]
        col=COL.get(o['Potentially moving object classification type'],(200,200,200)); q=corners(x,y,yaw,max(l,1.0),max(w_,1.0))
        pp=[px(*p) for p in q]; cv2.polylines(img,[np.array([[int(round(a)),int(round(b))] for a,b in pp])],True,col,2,cv2.LINE_AA)
        vx,vy,_=o['Velocity {x, y, z} – object level']
        if np.hypot(vx,vy)>0.5: cv2.arrowedLine(img,ipx(x,y),ipx(x+vx*0.7,y+vy*0.7),col,1,cv2.LINE_AA,tipLength=0.25)
        T(img,str(o['Object ID']),(ipx(x,y)[0]+6,ipx(x,y)[1]-6),0.38,col)
        polys.append([o['Object ID'],[round(c,1) for p in pp for c in p]])
    cv2.rectangle(img,(CX-5,CY-11),(CX+5,CY+11),(255,255,255),1)
    legend(img)
    fr=np.full((H,W,3),12,np.uint8); fr[:,:900]=img
    T(fr,f'Cycle {k:3d}   t = {tick-t_ref:6.2f} s   (50 ms cycles)',(12,24),0.6,(255,255,255),1)
    T(fr,'BEV ego frame (ISO 8855): x fwd / y left',(12,48),0.45,(170,170,170))
    panel_h=450
    if PANO is not None:
        ok,panel=PANO.read()
        if not ok: raise SystemExit(f'panorama video ended before cycle {k}')
        fr[CAMY:CAMY+panel.shape[0],CAMX:CAMX+panel.shape[1]]=panel; panel_h=panel.shape[0]
        cvis=[[tok,i,round(CAMX+x0,1),round(CAMY+y0,1),round(CAMX+x1,1),round(CAMY+y1,1)] for tok,i,x0,y0,x1,y1 in PANO_VIS.get(k,[])]
    elif 'CAM_FRONT' in last_cam:
        d,dets=last_cam['CAM_FRONT']
        if tiletok.get('F')!=d['token']:
            im=cv2.imread(DATA+d['filename'])
            for dd in dets:   # YOLO CDI boxes (BEV mode: reference only, not a tracker input)
                u0,v0,u1,v1=map(int,dd['_bbox_px']); c=COL.get(dd['Detection classification type'],(200,200,200)); cv2.rectangle(im,(u0,v0),(u1,v1),c,3,cv2.LINE_AA)
                T(im,f"{dd['Detection classification type'][6:]} {dd['Detection classification type – confidence']:.0f}%",(u0,max(v0-8,20)),0.8,c,2)
            tileimg['F']=cv2.resize(im,(800,450),interpolation=cv2.INTER_AREA); tiletok['F']=d['token']
        fr[0:450,900:1700]=tileimg['F']
    if PANO is not None:
        T(fr,'360 deg surround (6 cameras) + YOLOv8n CDI boxes (reference, not fused)' if BEVMODE else '360 deg surround (6 cameras)  YOLOv8n -> ISO 23150 CDI boxes',(910,CAMY+panel_h+24),0.5,(0,170,255))
    else:
        T(fr,'CAM_FRONT + YOLOv8n CDI boxes (reference, not fused). CDI tab: all 6 cameras' if BEVMODE else 'CAM_FRONT  YOLOv8n -> ISO 23150 CDI   (CDI tab: all 6 cameras)',(910,474),0.5,(0,170,255))
    y0=CAMY+panel_h+55; h_=m['header']
    T(fr,f"Fused PMOI   cycle {k}   objects {h_['Number of valid potentially moving objects']}   (pause + click an object to inspect)",(910,y0),0.5,(255,255,255))
    T(fr,"ID   class         x[m]    y[m]   vx[m/s]  vy[m/s]  status      sensors",(910,y0+28),0.45,(160,160,160))
    for i,o in enumerate(sorted(m['objects'],key=lambda o:np.hypot(*o['Position – object level {x, y, z}'][:2]))[:10]):
        x,y,_=o['Position – object level {x, y, z}']; vx,vy,_=o['Velocity {x, y, z} – object level']; c=COL.get(o['Potentially moving object classification type'],(200,200,200))
        sens=''.join(q[0].upper() for q in o['_contributing_sensors'])
        T(fr,f"{o['Object ID']:<4d} {o['Potentially moving object classification type'][6:]:<12s} {x:7.1f} {y:7.1f} {vx:8.1f} {vy:8.1f}   {o['Movement status'][3:]:<11s} {sens}",(910,y0+52+i*22),0.45,c)
    yl=y0+52+10*22+14
    T(fr,"Fusion: BEVFusion objects (B, 2 Hz) + radar Doppler velocity (R) in an EKF/GNN tracker" if BEVMODE else "Camera boxes are coloured by YOLO class (same colours as the BEV legend)",(910,yl),0.4,(150,150,150))
    if MET: T(fr,f"Keyframe metrics <=50 m: recall {MET['recall']:.2f} precision {MET['precision']:.2f} pos err {MET['pos_err_mean_m']:.2f} m vel err {MET['vel_err_mean_mps']:.2f} m/s",(910,yl+22),0.42,(150,150,150))
    ff.stdin.write(cv2.cvtColor(fr,cv2.COLOR_BGR2RGB).tobytes())
    pick.append({'cycle':k,'t':round(tick-t_ref,4),'objects':polys,'rdi_vis':rvis,'cdi_vis':cvis,'bev_vis':bvis})
    if k==150: cv2.imwrite(f'{OUT}/frame150.png',fr)
ff.stdin.close(); ff.wait()
json.dump(pick,open(f'{OUT}/pick20_{TAG}.json','w')); print('frames',len(pick))
