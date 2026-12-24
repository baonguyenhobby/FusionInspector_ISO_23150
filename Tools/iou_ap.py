"""nuScenes-style AP with two matching rules: centre distance (official nuScenes) and rotated box IoU (mAP50 / mAP70).
No devkit needed. Usage: python iou_ap.py results_nusc.json /path/to/v1.0-mini"""
import sys, json, collections, numpy as np, cv2

CLS={'human.pedestrian.adult':'pedestrian','human.pedestrian.child':'pedestrian','human.pedestrian.construction_worker':'pedestrian',
     'human.pedestrian.police_officer':'pedestrian','vehicle.car':'car','vehicle.truck':'truck','vehicle.bus.bendy':'bus','vehicle.bus.rigid':'bus',
     'vehicle.trailer':'trailer','vehicle.construction':'construction_vehicle','vehicle.motorcycle':'motorcycle','vehicle.bicycle':'bicycle',
     'movable_object.trafficcone':'traffic_cone','movable_object.barrier':'barrier'}
RANGE={'car':50,'truck':50,'bus':50,'trailer':50,'construction_vehicle':50,'pedestrian':40,'motorcycle':40,'bicycle':40,'traffic_cone':30,'barrier':30}
ORDER=['car','truck','bus','trailer','construction_vehicle','pedestrian','motorcycle','bicycle','traffic_cone','barrier']

def yaw(q): w,x,y,z=q; return float(np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z)))
class Box:
    __slots__=('xy','z','w','l','h','yaw','score')
    def __init__(s,t,size,rot,score=1.0,origin=(0,0)):
        s.xy=np.array(t[:2])-origin; s.z=t[2]; s.w,s.l,s.h=size; s.yaw=yaw(rot); s.score=score
def bev_inter(a,b):
    ra=((float(a.xy[0]),float(a.xy[1])),(float(a.l),float(a.w)),float(np.degrees(a.yaw)))
    rb=((float(b.xy[0]),float(b.xy[1])),(float(b.l),float(b.w)),float(np.degrees(b.yaw)))
    ret,pts=cv2.rotatedRectangleIntersection(ra,rb)
    if ret==cv2.INTERSECT_NONE or pts is None: return 0.0
    return float(cv2.contourArea(cv2.convexHull(pts)))
def iou(a,b,mode):
    if np.hypot(*(a.xy-b.xy))>(a.l+b.l)/2+1e-6: return 0.0
    inter=bev_inter(a,b)
    if mode=='bev': return inter/(a.l*a.w+b.l*b.w-inter+1e-9)
    zo=max(0.0,min(a.z+a.h/2,b.z+b.h/2)-max(a.z-a.h/2,b.z-b.h/2)); v=inter*zo
    return v/(a.l*a.w*a.h+b.l*b.w*b.h-v+1e-9)

def load(res_path,meta):
    R=json.load(open(res_path))['results']
    L=lambda n: json.load(open(f'{meta}/{n}.json'))
    sd=[d for d in L('sample_data') if d['is_key_frame'] and 'LIDAR_TOP' in d['filename']]
    ep={e['token']:e for e in L('ego_pose')}; ego={d['sample_token']:np.array(ep[d['ego_pose_token']]['translation'][:2]) for d in sd}
    inst={i['token']:i for i in L('instance')}; cat={c['token']:c['name'] for c in L('category')}
    gt=collections.defaultdict(lambda: collections.defaultdict(list)); npos=collections.Counter()
    for a in L('sample_annotation'):
        if a['sample_token'] not in R: continue
        c=CLS.get(cat[inst[a['instance_token']]['category_token']])
        if c is None or a['num_lidar_pts']+a['num_radar_pts']==0: continue
        o=ego[a['sample_token']]
        if np.hypot(*(np.array(a['translation'][:2])-o))>RANGE[c]: continue
        gt[c][a['sample_token']].append(Box(a['translation'],a['size'],a['rotation'],origin=o)); npos[c]+=1
    pred=collections.defaultdict(list)
    for st,boxes in R.items():
        o=ego[st]
        for b in sorted(boxes,key=lambda b:-b['detection_score'])[:500]:
            c=b['detection_name']
            if c in RANGE and np.hypot(*(np.array(b['translation'][:2])-o))<=RANGE[c]:
                pred[c].append((st,Box(b['translation'],b['size'],b['rotation'],b['detection_score'],origin=o)))
    return gt,pred,npos,len(R)

def ap(gt_c,pred_c,npos,rule,thr,nus=True):
    if npos==0: return None
    taken={st:np.zeros(len(v),bool) for st,v in gt_c.items()}; tp=[]
    for st,p in sorted(pred_c,key=lambda x:-x[1].score):
        G=gt_c.get(st,[]); best=-1; bv=None
        for j,g in enumerate(G):
            if taken[st][j]: continue
            if rule=='dist':
                d=np.hypot(*(p.xy-g.xy))
                if d<=thr and (bv is None or d<bv): best,bv=j,d
            else:
                v=iou(p,g,rule)
                if v>=thr and (bv is None or v>bv): best,bv=j,v
        if best>=0: taken[st][best]=True; tp.append(1)
        else: tp.append(0)
    if not tp: return 0.0
    tp=np.array(tp); ctp=np.cumsum(tp); cfp=np.cumsum(1-tp); prec=ctp/(ctp+cfp); rec=ctp/npos
    ri=np.linspace(0,1,101)
    if nus:   # official nuScenes: interpolate, drop recall<=10 %, subtract 10 % precision floor, normalise
        p=np.interp(ri,rec,prec,right=0)[11:]-0.1; p[p<0]=0; return float(p.mean()/0.9)
    env=np.maximum.accumulate(prec[::-1])[::-1]       # COCO-style 101-point AP (precision envelope)
    return float(np.mean([env[rec>=r].max() if (rec>=r).any() else 0 for r in ri]))

if __name__=='__main__':
    gt,pred,npos,ns=load(sys.argv[1],sys.argv[2])
    rows=[]; print(f'samples: {ns}')
    hdr=f"{'class':22s}{'#GT':>6s}{'AP dist(nus)':>14s}{'AP@0.5m':>9s}{'AP BEV50':>10s}{'AP BEV70':>10s}{'AP 3D50':>9s}{'AP50 COCO-BEV':>15s}"
    print(hdr); print('-'*len(hdr))
    agg=collections.defaultdict(list)
    for c in ORDER:
        n=npos[c]
        if n==0: print(f'{c:22s}{0:6d}   (no ground truth in these samples)'); continue
        d=np.mean([ap(gt[c],pred[c],n,'dist',t) for t in (0.5,1,2,4)]); d05=ap(gt[c],pred[c],n,'dist',0.5)
        b5=ap(gt[c],pred[c],n,'bev',0.5); b7=ap(gt[c],pred[c],n,'bev',0.7); t5=ap(gt[c],pred[c],n,'3d',0.5); cb5=ap(gt[c],pred[c],n,'bev',0.5,nus=False)
        for k,v in zip(['dist','d05','b5','b7','t5','cb5'],[d,d05,b5,b7,t5,cb5]): agg[k].append(v)
        print(f'{c:22s}{n:6d}{d:14.3f}{d05:9.3f}{b5:10.3f}{b7:10.3f}{t5:9.3f}{cb5:15.3f}')
    print('-'*len(hdr))
    print(f"{'mean (classes with GT)':22s}{'':6s}{np.mean(agg['dist']):14.3f}{np.mean(agg['d05']):9.3f}{np.mean(agg['b5']):10.3f}{np.mean(agg['b7']):10.3f}{np.mean(agg['t5']):9.3f}{np.mean(agg['cb5']):15.3f}")
