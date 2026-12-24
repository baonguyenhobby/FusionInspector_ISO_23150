import os
"""Minimal nuScenes reader (no devkit): tables, poses, sensor files."""
import json, collections, re, numpy as np
META=os.path.join(os.environ.get('NUSC_ROOT','data/nuscenes'),'v1.0-mini','')
DATA=os.path.join(os.environ.get('NUSC_ROOT','data/nuscenes'),'')
SCENE='scene-0796'

def quat_to_R(q):
    w,x,y,z=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def yaw_of(q):
    R=quat_to_R(q); return float(np.arctan2(R[1,0],R[0,0]))
def T(t,q):
    M=np.eye(4); M[:3,:3]=quat_to_R(q); M[:3,3]=t; return M

class Scene:
    def __init__(self,name=SCENE):
        L=lambda n: json.load(open(META+n+'.json'))
        self.scene=[s for s in L('scene') if s['name']==name][0]
        self.samples=sorted([s for s in L('sample') if s['scene_token']==self.scene['token']],key=lambda s:s['timestamp'])
        st={s['token'] for s in self.samples}
        cs={c['token']:c for c in L('calibrated_sensor')}; sen={s['token']:s for s in L('sensor')}
        ep={e['token']:e for e in L('ego_pose')}
        self.ch=collections.defaultdict(list)
        for d in L('sample_data'):
            if d['sample_token'] not in st: continue
            c=cs[d['calibrated_sensor_token']]; chn=sen[c['sensor_token']]['channel']
            d['channel']=chn; d['calib']=c; d['ego']=ep[d['ego_pose_token']]
            d['T_s2e']=T(c['translation'],c['rotation']); d['T_e2g']=T(d['ego']['translation'],d['ego']['rotation'])
            self.ch[chn].append(d)
        for v in self.ch.values(): v.sort(key=lambda d:d['timestamp'])
        import os
        self.ch={k:[d for d in v if os.path.exists(DATA+d['filename'])] for k,v in self.ch.items()}
        cat={c['token']:c['name'] for c in L('category')}; inst={i['token']:cat[i['category_token']] for i in L('instance')}
        self.ann=collections.defaultdict(list)
        for a in L('sample_annotation'):
            if a['sample_token'] in st:
                a['category']=inst[a['instance_token']]; self.ann[a['sample_token']].append(a)

RADAR_FIELDS=[('x','<f4'),('y','<f4'),('z','<f4'),('dyn_prop','i1'),('id','<i2'),('rcs','<f4'),('vx','<f4'),('vy','<f4'),('vx_comp','<f4'),('vy_comp','<f4'),('is_quality_valid','i1'),('ambig_state','i1'),('x_rms','i1'),('y_rms','i1'),('invalid_state','i1'),('pdh0','i1'),('vx_rms','i1'),('vy_rms','i1')]
def read_radar(fn):
    b=open(DATA+fn,'rb').read(); i=b.index(b'DATA binary\n')+len(b'DATA binary\n')
    n=int(re.search(rb'POINTS (\d+)',b[:i]).group(1)); dt=np.dtype(RADAR_FIELDS)
    return np.frombuffer(b[i:i+n*dt.itemsize],dtype=dt)
def read_lidar(fn):
    return np.fromfile(DATA+fn,dtype=np.float32).reshape(-1,5)
