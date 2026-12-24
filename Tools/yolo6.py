"""Run YOLOv8n (OpenCV DNN, CPU) on all 6 nuScenes cameras of scene-0796 -> cam6_yolo.json
{sample_data token: [[PMOCT class, confidence, u0, v0, u1, v1], ...]}. Then run build_cam6.py.
Usage: NUSC_ROOT=<nuScenes root with v1.0-mini/, samples/, sweeps/> YOLO_ONNX=yolov8n.onnx python yolo6.py"""
import json, os, numpy as np, cv2
R=os.path.join(os.environ.get('NUSC_ROOT','data/nuscenes'),''); M=R+'v1.0-mini/'
OUT=os.environ.get('CAM6_YOLO','cam6_yolo.json'); SCENE=os.environ.get('SCENE','scene-0796')
COCO={0:'PMOCT_Pedestrian',1:'PMOCT_Bicycle',2:'PMOCT_Car',3:'PMOCT_Motorbike',5:'PMOCT_Bus',7:'PMOCT_Truck'}
net=cv2.dnn.readNetFromONNX(os.environ.get('YOLO_ONNX','yolov8n.onnx'))
def yolo(img,conf=0.3,iou=0.5):
    h,w=img.shape[:2]; r=640/max(h,w); nh,nw=int(round(h*r)),int(round(w*r))
    pad=np.full((640,640,3),114,np.uint8); top=(640-nh)//2; pad[top:top+nh,:nw]=cv2.resize(img,(nw,nh))
    x=cv2.cvtColor(pad,cv2.COLOR_BGR2RGB).transpose(2,0,1)[None].astype(np.float32)/255
    net.setInput(x); o=net.forward()[0].T
    sc=o[:,4:]; cls=sc.argmax(1); cf=sc.max(1); k=(cf>conf)&np.isin(cls,list(COCO)); o,cls,cf=o[k],cls[k],cf[k]
    if not len(o): return []
    b=np.c_[o[:,0]-o[:,2]/2,o[:,1]-o[:,3]/2,o[:,0]+o[:,2]/2,o[:,1]+o[:,3]/2]; b[:,[1,3]]-=top; b/=r
    keep=cv2.dnn.NMSBoxesBatched([list(map(float,[a[0],a[1],a[2]-a[0],a[3]-a[1]])) for a in b],cf.tolist(),cls.tolist(),conf,iou)
    return [[COCO[int(cls[i])],round(float(cf[i]),4)]+[round(float(v),1) for v in b[i]] for i in np.array(keep).flatten()]
sc=[s for s in json.load(open(M+'scene.json')) if s['name']==SCENE][0]
samp={s['token']:s for s in json.load(open(M+'sample.json'))}
toks=set(); t=sc['first_sample_token']
while t: toks.add(t); t=samp[t]['next']
res={}
for d in json.load(open(M+'sample_data.json')):
    if d['sample_token'] in toks and d['filename'].split('/')[1].startswith('CAM_'):
        res[d['token']]=yolo(cv2.imread(R+d['filename']))
json.dump(res,open(OUT,'w')); print(len(res),'camera images ->',OUT)
