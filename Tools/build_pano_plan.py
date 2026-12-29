"""Which image of each camera (and its YOLO CDI boxes) every 50 ms fusion cycle shows, taken from the
fusion sensor cache exactly as render20.py advances it. Input of render_pano.py (runs where the images are)."""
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
                tokens[d['token']] = {'channel': ch, 'filename': d['filename'],
                    'dets': [[*map(float, dd['_bbox_px']), dd['Detection classification type'], float(dd['Detection classification type – confidence'])] for dd in (a or [])]}
            if ch not in rig:
                rig[ch] = {'K': np.array(d['calib']['camera_intrinsic']).tolist(), 'R': quat_to_R(d['calib']['rotation']).tolist(),
                           'w': d['width'], 'h': d['height']}
    cycles.append({'cycle': m['header']['Cycle counter'], 'cams': dict(last)})
json.dump({'rig': rig, 'cycles': cycles, 'tokens': tokens}, open(f'{OUT}/pano_plan.json', 'w'))
print(len(cycles), 'cycles', len(tokens), 'images', sorted(rig))
