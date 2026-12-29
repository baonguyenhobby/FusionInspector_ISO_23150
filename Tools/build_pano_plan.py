"""Which image of each camera (and its YOLO CDI boxes) every 50 ms fusion cycle shows, taken from the
fusion sensor cache exactly as render20.py advances it, plus the fused PMOI objects of the cycle and the
ego poses needed to project them. Input of render_pano.py (runs where the images are).
    python build_pano_plan.py BEV   ->  <FUSION_OUT>/pano_plan_BEV.json   (LRC for the classic data set)"""
import sys, os, json, pickle, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from nusc import quat_to_R
OUT = os.environ.get('FUSION_OUT', 'out'); TAG = sys.argv[1] if len(sys.argv) > 1 else 'BEV'
C = pickle.load(open(OUT + '/sensor_cache20.pkl', 'rb')); M = json.load(open(f'{OUT}/pmoi20_{TAG}.json'))
ci = 0; last = {}; cycles = []; tokens = {}; rig = {}
for m in M:
    tick = m['header']['Time stamp – prediction']
    while ci < len(C) and C[ci][0] <= tick + 1e-9:
        t, ch, d, a, b = C[ci]; ci += 1
        if ch.startswith('CAM_'):
            last[ch] = d['token']
            if d['token'] not in tokens:
                tokens[d['token']] = {'channel': ch, 'filename': d['filename'], 'ts': d['timestamp'] * 1e-6,
                    'T_e2g': np.round(np.array(d['T_e2g']), 6).tolist(),
                    'dets': [[*map(float, dd['_bbox_px']), dd['Detection classification type'], float(dd['Detection classification type – confidence'])] for dd in (a or [])]}
            if ch not in rig:
                rig[ch] = {'K': np.array(d['calib']['camera_intrinsic']).tolist(), 'R': quat_to_R(d['calib']['rotation']).tolist(),
                           't': list(d['calib']['translation']),
                           'w': d['width'], 'h': d['height']}
    objs = [[o['Object ID'], o['Potentially moving object classification type'], *o['Position – object level {x, y, z}'],
             *o['Bounding box extent {length, width, height}'], o['Orientation {yaw, pitch, roll}'][0],
             *o['Velocity {x, y, z} – object level'][:2]] for o in m['objects']]
    cycles.append({'cycle': m['header']['Cycle counter'], 'cams': dict(last), 'tick': tick,
                   'T_e2g': np.round(np.array(m['_T_e2g']), 6).tolist(), 'objects': objs})
json.dump({'tag': TAG, 'rig': rig, 'cycles': cycles, 'tokens': tokens}, open(f'{OUT}/pano_plan_{TAG}.json', 'w'),
          default=lambda o: o.item() if hasattr(o, 'item') else float(o))
print(len(cycles), 'cycles', len(tokens), 'images', sorted(rig))
