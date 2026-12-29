"""Render the 360 deg surround panel of every fusion cycle (input: pano_plan.json from build_pano_plan.py).
Run where the nuScenes camera images are:
    NUSC_ROOT=<nuScenes root> python render_pano.py <pano_plan_TAG.json> <out_dir>
Writes <out_dir>/pano_panel_20fps.mp4 (800 x 450, frame k-1 = cycle k, near-lossless, input of render20.py)
and <out_dir>/pano_vis.json (pick rectangles of the YOLO CDI boxes in panel pixels)."""
import sys, os, json, subprocess, numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pano

plan_path, out = sys.argv[1], sys.argv[2]
root = os.environ.get('NUSC_ROOT', '.').rstrip('/') + '/'
P = json.load(open(plan_path)); os.makedirs(out, exist_ok=True)
rig = pano.Rig({n: dict(K=np.array(c['K']), R=np.array(c['R']), t=np.array(c['t']), w=c['w'], h=c['h']) for n, c in P['rig'].items()})
rig.maps()
ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{pano.PW}x{pano.PH}', '-r', '20', '-i', '-',
                       '-c:v', 'libx264', '-preset', 'medium', '-crf', '12', '-g', '1', '-pix_fmt', 'yuv444p', f'{out}/pano_panel_20fps.mp4'],
                      stdin=subprocess.PIPE)
cache = {}; vis = []
for k, cyc in enumerate(P['cycles']):
    images = {}
    for ch, tok in cyc['cams'].items():
        if tok not in cache:
            im = cv2.imread(root + P['tokens'][tok]['filename'])
            if im is None: raise SystemExit('missing image ' + root + P['tokens'][tok]['filename'])
            cache[tok] = im
        images[ch] = cache[tok]
    for tok in [t for t in cache if t not in cyc['cams'].values()]:
        del cache[tok]
    panel = rig.compose(images)
    rects = []
    for ch, tok in cyc['cams'].items():
        for (i, x0, y0, x1, y1) in pano.draw_boxes(panel, rig, ch, P['tokens'][tok]['dets']):
            rects.append([tok, i, x0, y0, x1, y1])
    pano.decorate(panel, rig)
    ff.stdin.write(panel.tobytes())
    vis.append({'cycle': cyc['cycle'], 'cdi_vis': rects})
    if k % 50 == 0: print('cycle', cyc['cycle'], flush=True)
    if cyc['cycle'] == 150: cv2.imwrite(f'{out}/pano_panel_150.png', panel)
ff.stdin.close(); ff.wait()
json.dump(vis, open(f'{out}/pano_vis.json', 'w'))
print('done', len(vis), 'cycles')
