import os
"""Camera CAM_FRONT -> ISO 23150 CDI-style detections (YOLOv8n ONNX on CPU)."""
import numpy as np, cv2, onnxruntime as ort
ONNX=os.environ.get('YOLO_ONNX','yolov8n.onnx')
COCO={0:'PMOCT_Pedestrian',1:'PMOCT_Bicycle',2:'PMOCT_Car',3:'PMOCT_Motorbike',5:'PMOCT_Bus',7:'PMOCT_Truck'}
class Yolo:
    def __init__(self):
        so=ort.SessionOptions(); so.intra_op_num_threads=2
        self.s=ort.InferenceSession(ONNX,so,providers=['CPUExecutionProvider']); self.inp=self.s.get_inputs()[0].name
    def __call__(self,img,conf=0.3,iou=0.5):
        h,w=img.shape[:2]; r=640/max(h,w); nh,nw=int(round(h*r)),int(round(w*r))
        pad=np.full((640,640,3),114,np.uint8); top=(640-nh)//2; pad[top:top+nh,:nw]=cv2.resize(img,(nw,nh))
        x=cv2.cvtColor(pad,cv2.COLOR_BGR2RGB).transpose(2,0,1)[None].astype(np.float32)/255
        o=self.s.run(None,{self.inp:x})[0][0].T  # 8400x84
        sc=o[:,4:]; cls=sc.argmax(1); cf=sc.max(1); k=(cf>conf)&np.isin(cls,list(COCO))
        o,cls,cf=o[k],cls[k],cf[k]
        if not len(o): return []
        b=np.c_[o[:,0]-o[:,2]/2,o[:,1]-o[:,3]/2,o[:,0]+o[:,2]/2,o[:,1]+o[:,3]/2]
        b[:,[1,3]]-=top; b/=r
        keep=cv2.dnn.NMSBoxesBatched([list(map(float,[a[0],a[1],a[2]-a[0],a[3]-a[1]])) for a in b],cf.tolist(),cls.tolist(),conf,iou)
        return [(b[i],COCO[int(cls[i])],float(cf[i])) for i in np.array(keep).flatten()]
