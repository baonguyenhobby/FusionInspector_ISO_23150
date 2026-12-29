"""FusionInspector data format v2: any number of detection tables + per-frame pick geometry.
python export_inspector2.py LRC  -> classic   (RDI radar + CDI camera tables)
python export_inspector2.py BEV  -> BEVFusion (RDI radar + BEVFusion object table)"""
import sys, os, json, pickle, numpy as np
sys.path.insert(0,os.path.dirname(__file__))
from nusc import quat_to_R
from fusion_bev import BEV2PMOCT
OUT=os.environ.get('FUSION_OUT','out'); TAG=sys.argv[1] if len(sys.argv)>1 else 'BEV'; CYC=0.05; BEVMODE=(TAG=='BEV')
C=pickle.load(open(OUT+'/sensor_cache20.pkl','rb')); M=json.load(open(f'{OUT}/pmoi20_{TAG}.json'))
REF=json.load(open(f'{OUT}/refs20_{TAG}.json')); PICK=json.load(open(f'{OUT}/pick20_{TAG}.json'))
MET=json.load(open(OUT+'/metrics20.json'))[TAG]
byTok={r[2]['token']:r for r in C}
if BEVMODE:
    for e in pickle.load(open(OUT+'/bev_events.pkl','rb')): byTok[e[2]['token']]=e
T_REF=M[0]['header']['Time stamp – prediction']-CYC; rel=lambda t: round(t-T_REF,4)
r3=lambda v: None if v is None else round(float(v),3)
def axis_orient(d):
    R=quat_to_R(d['calib']['rotation']); ax=R[:,2] if d['channel'].startswith('CAM') else R[:,0]
    return float(np.arctan2(ax[1],ax[0])), float(np.arcsin(-ax[2]))
PMOI_COLS=[('A.2.2','Object ID',''),('A.2.1','Existence probability – object level','%'),('A.2.4','Age','s'),('A.2.5','Number of valid observations',''),
 ('A.2.9','Measurement status – object level',''),('A.2.10','Tracking motion model',''),('A.2.12','Potentially moving object classification type',''),
 ('A.2.13','Classification type – confidence','%'),('A.2.14','Reference point',''),('A.2.15[0]','Position x','m'),('A.2.15[1]','Position y','m'),('A.2.15[2]','Position z','m'),
 ('A.2.16[0]','Position x – error σ','m'),('A.2.16[1]','Position y – error σ','m'),('A.2.17[0]','Orientation yaw','rad'),('A.2.20[0]','Bounding box length','m'),
 ('A.2.20[1]','Bounding box width','m'),('A.2.20[2]','Bounding box height','m'),('A.2.24[0]','Velocity x (over ground)','m/s'),('A.2.24[1]','Velocity y (over ground)','m/s'),
 ('A.2.25[0]','Velocity x – error σ','m/s'),('A.2.25[1]','Velocity y – error σ','m/s'),('A.2.32','Movement status',''),('A.1.5.2','Time stamp – measurement','s'),
 ('A.1.5.1','Time stamp – prediction','s'),('debug','Contributing sensors (last 0.5 s)','')]
RDI_COLS=[('A.1.6.1','Cycle (50 ms)',''),('A.1.4','Sensor ID',''),('A.1.6.1','Sensor cycle counter',''),('A.1.5.2','Time stamp – measurement','s'),('A.4.2','Detection ID',''),
 ('A.4.3','Object ID reference – detection level',''),('A.4.1','Existence probability – detection level','%'),('A.4.17[0]','Radial distance','m'),('A.4.17[1]','Azimuth','rad'),
 ('A.4.17[2]','Elevation','rad'),('A.4.18[0]','Radial distance – error σ','m'),('A.4.18[1]','Azimuth – error σ','rad'),('A.4.19','Relative velocity {radial distance}','m/s'),
 ('A.4.20','Relative velocity – error σ','m/s'),('A.4.6','Radar cross section','dB m²'),('A.4.12','Detection ambiguity probability','%'),
 ('derived','x vehicle','m'),('derived','y vehicle','m'),('nuScenes','Radial velocity over ground','m/s')]
CDI_COLS=[('A.1.6.1','Cycle (50 ms)',''),('A.1.4','Sensor ID',''),('A.1.6.1','Sensor cycle counter',''),('A.1.5.2','Time stamp – measurement','s'),('A.4.2','Detection ID',''),
 ('A.4.3','Object ID reference – detection level',''),('A.4.1','Existence probability – detection level','%'),('A.4.17[0]','Radial distance (flat-ground estimate)','m'),
 ('A.4.17[1]','Azimuth','rad'),('A.4.17[2]','Elevation','rad'),('A.4.18[0]','Radial distance – error σ','m'),('A.4.18[1]','Azimuth – error σ','rad'),('A.4.18[2]','Elevation – error σ','rad'),
 ('A.4.36[0]','Extent azimuth','rad'),('A.4.36[1]','Extent elevation','rad'),('A.4.14','Number of valid detection classifications',''),('A.4.15','Detection classification type',''),
 ('A.4.16','Detection classification type – confidence','%'),('debug','bbox u0','px'),('debug','bbox v0','px'),('debug','bbox u1','px'),('debug','bbox v1','px')]
BEV_COLS=[('A.1.6.1','Cycle (50 ms)',''),('A.1.4','Sensor ID',''),('A.1.6.1','Sensor cycle counter',''),('A.1.5.2','Time stamp – measurement','s'),('A.2.2','Object ID (single-shot)',''),
 ('debug','Fused object reference (tracker association)',''),('A.2.1','Existence probability – object level (detector score)','%'),
 ('A.2.12','Potentially moving object classification type',''),('A.2.13','Classification type – confidence','%'),('debug','nuScenes detection class',''),
 ('A.2.14','Reference point',''),('A.2.15[0]','Position x','m'),('A.2.15[1]','Position y','m'),('A.2.15[2]','Position z','m'),('A.2.17[0]','Orientation yaw','rad'),
 ('A.2.20[0]','Bounding box length','m'),('A.2.20[1]','Bounding box width','m'),('A.2.20[2]','Bounding box height','m'),
 ('A.2.24[0]','Velocity x (over ground)','m/s'),('A.2.24[1]','Velocity y (over ground)','m/s'),('derived','Range','m')]

def project_ref(dets, d, objs, iou_min=0.2):
    """BEVFusion mode: camera CDI is not an input of the tracker. For reference, link each YOLO box to the fused
    PMOI object whose projected 3D box overlaps it most (IoU >= iou_min, greedy, one detection per object)."""
    K=np.array(d['calib']['camera_intrinsic']); E2S=np.linalg.inv(np.array(d['T_s2e'])); W,H=d['width'],d['height']
    boxes=[]
    for o in objs:
        x,y,z=o['Position – object level {x, y, z}']; yaw=o['Orientation {yaw, pitch, roll}'][0]
        l,w,h=o['Bounding box extent {length, width, height}']; c,s_=np.cos(yaw),np.sin(yaw)
        P=[]
        for dx in (-l/2,l/2):
            for dy in (-w/2,w/2):
                for dz in (-h/2,h/2):
                    P.append([x+c*dx-s_*dy, y+s_*dx+c*dy, z+dz, 1.0])
        Pc=(E2S@np.array(P).T)[:3]
        if (Pc[2]<=0.5).any(): continue
        uv=(K@Pc)[:2]/Pc[2]; u0,v0=uv.min(1); u1,v1=uv.max(1)
        if u1<0 or v1<0 or u0>W or v0>H: continue
        boxes.append((o['Object ID'],max(u0,0),max(v0,0),min(u1,W),min(v1,H)))
    pairs=[]
    for i,e in enumerate(dets):
        a0,b0,a1,b1=e['_bbox_px']
        for oid,u0,v0,u1,v1 in boxes:
            iw=max(0,min(a1,u1)-max(a0,u0)); ih=max(0,min(b1,v1)-max(b0,v0)); I=iw*ih
            U=(a1-a0)*(b1-b0)+(u1-u0)*(v1-v0)-I
            if U>0 and I/U>=iou_min: pairs.append((I/U,i,oid))
    ref=[None]*len(dets); used=set()
    for _,i,oid in sorted(pairs,reverse=True):
        if ref[i] is None and oid not in used: ref[i]=oid; used.add(oid)
    return ref
BEV_ROW_THR=0.15
rdi=[]; cdi=[]; bev=[]; key={}; cnt={}
cam_by_cycle={}
if BEVMODE:   # camera is not a tracker input here: assign each CAM_FRONT message to the cycle it arrives in
    Tp=[m['header']['Time stamp – prediction'] for m in M]
    for r in C:
        if not r[2]['channel'].startswith('CAM_'): continue
        j=int(np.searchsorted(Tp,r[0]-1e-9))
        if j<len(M): cam_by_cycle.setdefault(j,[]).append(r[2]['token'])
for mi,m in enumerate(M):
    k=m['header']['Cycle counter']
    arrivals=list(m['_arrivals'])+[(byTok[tk][1],tk) for tk in cam_by_cycle.get(mi,[])]
    for ch,tok in arrivals:
        t,_,d,a,b=byTok[tok]; cnt[ch]=cnt.get(ch,0)+1; refs=REF.get(tok,[])
        ref=lambda i: refs[i] if i<len(refs) else None
        if ch.startswith('RADAR'):
            yaw,pitch=axis_orient(d); mx,my=d['calib']['translation'][:2]
            for i,(e,vg) in enumerate(zip(a,b['vr_gnd'])):
                r,az,el=e['Position {radial distance, azimuth, elevation}']; sr,saz,_=e['Position {radial distance, azimuth, elevation} – error']
                key[('rdi',tok,i)]=len(rdi)
                rdi.append([k,ch,cnt[ch],rel(t),e['Detection ID'],ref(i),e['Existence probability – detection level'],r,az,el,sr,saz,e['Relative velocity {radial distance}'],
                    e['Relative velocity {radial distance} – error'],e['Radar cross section'],e['Detection ambiguity probability'],r3(mx+r*np.cos(az+yaw)),r3(my+r*np.sin(az+yaw)),r3(vg)])
        elif ch.startswith('CAM_'):
            yaw,pitch=axis_orient(d)
            if BEVMODE: refs=project_ref(a,d,m['objects']); ref=lambda i: refs[i]
            for i,e in enumerate(a):
                r,az,el=e['Position {radial distance, azimuth, elevation}']; er=e['Position {radial distance, azimuth, elevation} – error']
                key[('cdi',tok,i)]=len(cdi)
                cdi.append([k,ch,cnt[ch],rel(t),e['Detection ID'],ref(i),e['Existence probability – detection level'],r,round(az-yaw,5),round(el+pitch,5),er[0],er[1],er[2],
                    e['Extent {azimuth, elevation}'][0],e['Extent {azimuth, elevation}'][1],e['Number of valid detection classifications'],e['Detection classification type'],
                    e['Detection classification type – confidence'],*e['_bbox_px']])
        elif ch=='BEVFUSION':
            for o in a:
                if o['score']<BEV_ROW_THR: continue
                key[('bev',tok,o['idx'])]=len(bev)
                bev.append([k,'BEVFUSION (6 x CAM + LIDAR_TOP)',cnt[ch],rel(t),o['idx'],ref(o['idx']),round(100*o['score'],1),
                    BEV2PMOCT.get(o['cls'],'(static object, not a PMOI class)'),round(100*o['score'],1),o['cls'],'RP_MidsideMidwidthMidheight',
                    r3(o['x']),r3(o['y']),r3(o['z']),round(o['yaw'],4),r3(o['l']),r3(o['w']),r3(o['h']),r3(o['vx']),r3(o['vy']),r3(np.hypot(o['x'],o['y']))])
tables=[{'key':'rdi','title':'RDI radar','picker':'Radar detection','interface':'ISO 23150 RDI (radar detection interface)',
         'color':[0.0,0.9,1.0],'cycle_col':0,'ref_col':5,'min_window':1,'label':[[7,'r = ',' m'],[12,'v_r = ',' m/s']],'columns':RDI_COLS,'rows':rdi}]
CDI_TABLE={'key':'cdi','title':'CDI camera','picker':'Camera detection',
         'interface':'ISO 23150 CDI (camera detection interface), 6 cameras'+(' - reference only: not a tracker input here, linked to the fused object by projected-box IoU >= 0.2' if BEVMODE else ''),
         'color':[1.0,1.0,0.0],'cycle_col':0,'ref_col':5,'min_window':1,'label':[[16,'',''],[17,'',' %']],'columns':CDI_COLS,'rows':cdi}
if BEVMODE:
    tables.append({'key':'bev','title':'BEVFusion objects','picker':'BEVFusion detection','interface':'Smart-sensor PMOI, single shot (BEVFusion: 6 cameras + LiDAR)',
         'color':[0.0,0.8,0.8],'cycle_col':0,'ref_col':5,'min_window':10,'label':[[9,'',''],[6,'score ',' %'],[20,'range ',' m']],'columns':BEV_COLS,'rows':bev})
tables.append(CDI_TABLE)
frames=[]
cam_seq=sorted((j,tk) for j,l in cam_by_cycle.items() for tk in l); cam_ptr=-1
for mi,(m,pk) in enumerate(zip(M,PICK)):
    poly={i:p for i,p in pk['objects']}; objs=[]
    for o in m['objects']:
        p=o['Position – object level {x, y, z}']; pe=o['Position – object level {x, y, z} – error']; v=o['Velocity {x, y, z} – object level']; ve=o['Velocity {x, y, z} – object level – error']
        vals=[o['Object ID'],o['Existence probability – object level'],o['Age'],o['Number of valid observations – object level'],o['Measurement status – object level'],
              o['Tracking motion model'],o['Potentially moving object classification type'],o['Potentially moving object classification type – confidence'],o['Reference point'],
              p[0],p[1],p[2],pe[0],pe[1],o['Orientation {yaw, pitch, roll}'][0],*o['Bounding box extent {length, width, height}'],v[0],v[1],ve[0],ve[1],o['Movement status'],
              rel(m['header']['Time stamp – measurement']),rel(m['header']['Time stamp – prediction']),'+'.join(o['_contributing_sensors'])]
        objs.append({'id':o['Object ID'],'poly':poly[o['Object ID']],'v':vals})
    vis=[[0,key[('rdi',tok,i)],0,x,y] for tok,i,x,y in pk['rdi_vis'] if ('rdi',tok,i) in key]
    ci=len(tables)-1
    if BEVMODE:
        vis+=[[1,key[('bev',tok,i)],2,*pp] for tok,i,pp in pk.get('bev_vis',[]) if ('bev',tok,i) in key]
    vis+=[[ci,key[('cdi',tok,i)],1,x0,y0,x1,y1] for tok,i,x0,y0,x1,y1 in pk['cdi_vis'] if ('cdi',tok,i) in key]   # boxes on the 6-camera tiles
    frames.append({'cycle':pk['cycle'],'t':pk['t'],'objects':objs,'vis':vis})
label='BEVFusion + radar' if BEVMODE else 'Classic (LiDAR clusters + YOLO camera + radar)'
csi=MET['TP']/(MET['TP']+MET['FP']+MET['FN'])
D={'format':'FusionInspector/2','scene':'nuScenes v1.0-mini scene-0796','dataset':label,
   'fusion':(('BEVFusion objects (6 cameras + LiDAR, 2 Hz) + radar Doppler velocity, EKF/GNN tracker' if BEVMODE else
              'LiDAR clusters + radar RDI + camera CDI, central asynchronous EKF/GNN tracker')+
             f'. Keyframe metrics (GT <= 50 m, 2 m match): recall {MET["recall"]:.2f}, precision {MET["precision"]:.2f}, CSI {csi:.2f}, '
             f'position error {MET["pos_err_mean_m"]:.2f} m, velocity error {MET["vel_err_mean_mps"]:.2f} m/s'),
   'video':{'file':f'fusion_bev_{TAG}_20fps.mp4','width':1700,'height':900,'fps':20,'frames':len(frames),'bev_rect':[0,0,900,900],'cam_rect':[900,0,800,450]},
   'tab_order':['calib','cdi','rdi','pmoi','bev','history'],   # calibration, sensor level -> fused -> history
   'pmoi_columns':PMOI_COLS,'tables':tables,'frames':frames}
fn=f'{OUT}/inspector_data_{TAG}.json'; json.dump(D,open(fn,'w'),ensure_ascii=False,separators=(',',':'))
print(fn,os.path.getsize(fn)//1024,'KB',[ (t['key'],len(t['rows'])) for t in tables], 'linked', [sum(r[5] is not None for r in t['rows']) for t in tables])
