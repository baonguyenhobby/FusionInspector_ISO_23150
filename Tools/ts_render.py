"""TruckScenes step 4 (run where images and caches are): the 2-minute video, frame k-1 = fusion cycle k.
    TS_ROOT=.. python ts_render.py <ts_frames.json.gz> <cache dir> <out dir> [scene positions, e.g. 0,1] [part i/n of each scene]
Pieces of 100 cycles are encoded to their own file (restartable). When all exist they are joined to
  fusion_truckscenes_20fps_hq.mp4   2560 x 1040, CRF_HQ (default 24): used by FusionInspector if present, not in git
  fusion_truckscenes_20fps.mp4      the same video at 1920 x 780, CRF_LQ (default 31), below GitHub's 100 MB limit
All frames are key frames (-g 1): the inspector steps and seeks cycle by cycle. The object list is not in the video, the
inspector shows it as a scrollable table ("ui_object_list" in inspector_data.json)."""
import os, sys, json, gzip, subprocess, numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ts_common as c, pano
pano.configure(**c.PANO)
COL = pano.COL; W, H, BW = c.VW, c.VH, c.BEV_W; S, CX, CY = c.BEV_S, c.BEV_CX, c.BEV_CY; PIECE = 100; NCYC = 400
CRF_HQ, CRF_LQ = os.environ.get('CRF_HQ', '24'), os.environ.get('CRF_LQ', '31')
FONT = cv2.FONT_HERSHEY_SIMPLEX; px = lambda x, y: (CX - y * S, CY - x * S)
X264 = ['-c:v', 'libx264', '-preset', 'medium', '-g', '1', '-pix_fmt', 'yuv420p']
def T(im, t, xy, sc=0.6, col=(220, 220, 220), th=1): cv2.putText(im, t, xy, FONT, sc, col, th, cv2.LINE_AA)


def grid():
    im = np.full((H, BW, 3), 18, np.uint8)
    for r in range(20, 121, 20):
        cv2.circle(im, (CX, CY), int(r * S), (48, 48, 48), 1, cv2.LINE_AA)
        if CY - r * S > 10: T(im, f'{r} m', (CX + 8, int(CY - r * S) + 20), 0.55, (120, 120, 120))
    return im


def footer(im, P, npos):
    """Legend and metrics below the cameras (static)."""
    M = P['metrics']['all']; x0, y0 = BW + 16, pano.PH + 34; y = y0; G = (160, 160, 160)
    items = [('Car', 'PMOCT_Car'), ('Truck', 'PMOCT_Truck'), ('Bus', 'PMOCT_Bus'), ('Pedestrian', 'PMOCT_Pedestrian'), ('Bicycle / motorbike', 'PMOCT_Bicycle'), ('Vehicle, class unknown', 'PMOCT_OtherVehicle')]
    x = x0
    for (n, k), dx in zip(items, (120, 140, 120, 200, 290, 0)):
        cv2.rectangle(im, (x, y - 15), (x + 28, y + 1), COL[k], 2); T(im, n, (x + 38, y), 0.6, COL[k]); x += dx + 20
    y += 34; x = x0
    cv2.rectangle(im, (x, y - 15), (x + 28, y + 1), (0, 170, 0), 2); T(im, 'Ground truth', (x + 38, y), 0.6, (0, 190, 0)); x += 210
    cv2.rectangle(im, (x, y - 15), (x + 28, y + 1), (255, 255, 255), 2); T(im, 'Ego truck (+ trailer)', (x + 38, y), 0.6, (255, 255, 255)); x += 280
    cv2.arrowedLine(im, (x, y - 6), (x + 30, y - 6), (200, 200, 200), 2, cv2.LINE_AA, tipLength=0.35); T(im, 'Velocity (x 0.7 s)', (x + 40, y), 0.6, (200, 200, 200)); x += 260
    cv2.circle(im, (x + 14, y - 6), 2, (150, 150, 150), -1); T(im, 'LiDAR points', (x + 30, y), 0.6, (180, 180, 180)); x += 200
    cv2.circle(im, (x + 14, y - 6), 4, (255, 80, 255), -1, cv2.LINE_AA); T(im, 'Radar, moving target', (x + 30, y), 0.6, (255, 80, 255)); x += 280
    T(im, 'Camera boxes: YOLOv8n (CDI)', (x, y), 0.6, (0, 170, 255))
    y += 38; T(im, f"Fusion: 6 LiDARs (L) + six 4D radars (R) + 4 cameras (C), asynchronous EKF/GNN tracker, reset at each scene cut.   Data: MAN TruckScenes (MAN Truck & Bus, TUM), CC BY-NC-SA 4.0", (x0, y), 0.55, G)
    y += 28; T(im, f"Keyframe metrics <= 75 m, all {npos} scenes:   recall {M['recall']:.2f}    precision {M['precision']:.2f}    position error {M['pos_err_mean_m']:.2f} m    velocity error {M['vel_err_mean_mps']:.2f} m/s", (x0, y), 0.55, G)


def quad(x, y, yaw, l, w):
    q = np.array([[l / 2, w / 2], [l / 2, -w / 2], [-l / 2, -w / 2], [-l / 2, w / 2]]); R = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]]); return np.round([px(*p) for p in q @ R.T + [x, y]]).astype(np.int32)


def main():
    P = json.load(gzip.open(sys.argv[1], 'rt')); cache, out = sys.argv[2:4]; G0 = grid(); os.makedirs(out, exist_ok=True)
    rig = pano.Rig({n: dict(K=np.array(r['K']), R=np.array(r['R']), w=r['w'], h=r['h']) for n, r in P['rig'].items()}); [rig.cams[n].update(az=a) for n, a in c.AZ.items()]; npos = len(P['scenes'])
    todo = [int(i) for i in sys.argv[4].split(',')] if len(sys.argv) > 4 else range(npos); a, n = map(int, sys.argv[5].split('/')) if len(sys.argv) > 5 else (0, 1)
    pieces = [q for q in range(npos * NCYC // PIECE) if q * PIECE // NCYC in todo and q % n == a]; base = np.full((H, W, 3), 12, np.uint8); footer(base, P, npos); by = {m['k']: m for m in P['cycles']}; loaded = None
    for pc in pieces:
        part = f'{out}/piece_{pc:02d}.mp4'
        if os.path.exists(part): continue
        pos = pc * PIECE // NCYC; name, cap = P['scenes'][pos]; imgs = {}; pkey = None
        if loaded != pos: z = np.load(f'{cache}/pts_{name[-8:]}.npz'); Z = {k: z[k] for k in ['dp', 'do'] + [q for r in c.RADARS for q in (r, r + '_o')]}; loaded = pos
        ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{W}x{H}', '-r', '20', '-i', '-', *X264, '-crf', CRF_HQ, '-f', 'mp4', part + '.tmp', *X264, '-vf', 'scale=1920:780:flags=lanczos', '-crf', CRF_LQ, '-f', 'mp4', part + '.lq.tmp'], stdin=subprocess.PIPE)
        for k in range(pc * PIECE + 1, (pc + 1) * PIECE + 1):
            fr = draw(by[k], P, Z, G0, base, rig, imgs, npos, cap); ff.stdin.write(fr.tobytes())
            if k % 400 == 200: cv2.imwrite(f'{out}/still_{pos}.png', fr)
        ff.stdin.close()
        if ff.wait() == 0: os.replace(part + '.lq.tmp', part[:-4] + '_lq.mp4'); os.replace(part + '.tmp', part); print(part, os.path.getsize(part) // 1000, 'kB', os.path.getsize(part[:-4] + '_lq.mp4') // 1000, 'kB', flush=True)
    names = [f'piece_{i:02d}' for i in range(npos * NCYC // PIECE)]
    if a == 0 and all(os.path.exists(f'{out}/{p}.mp4') for p in names):
        for suf, fn in (('', 'fusion_truckscenes_20fps_hq.mp4'), ('_lq', 'fusion_truckscenes_20fps.mp4')):
            open(out + '/parts.txt', 'w').write(''.join(f"file '{p}{suf}.mp4'\n" for p in names))
            subprocess.check_call(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', out + '/parts.txt', '-c', 'copy', '-movflags', '+faststart', f'{out}/{fn}']); print(fn, os.path.getsize(f'{out}/{fn}') // 1000000, 'MB')


def draw(m, P, Z, G0, base, rig, imgs, npos, cap):
    im = G0.copy(); i = m['lidar']; Mv = np.array(m['M']); q = Z['dp'][Z['do'][i]:Z['do'][i + 1]].astype(float); X = q[:, :3] / 100 @ Mv[:3, :3].T + Mv[:3, 3]; u, v = px(X[:, 0], X[:, 1]); u, v = u.astype(int), v.astype(int); k = (u >= 0) & (u < BW) & (v >= 0) & (v < H); hi = X[:, 2] > 0.3
    im[v[k & ~hi], u[k & ~hi]] = (58, 58, 58); im[v[k & hi], u[k & hi]] = (140, 140, 140)
    for ch, j in m['radar'].items():
        A = Z[ch][Z[ch + '_o'][j]:Z[ch + '_o'][j + 1]]
        for a in A[np.abs(A[:, 7]) > 1.5]:
            a, b = px(a[0], a[1])
            if 0 <= a < BW and 0 <= b < H: cv2.circle(im, (int(a), int(b)), 3, (255, 80, 255), -1, cv2.LINE_AA)
    for g in m['gt']: cv2.polylines(im, [quad(g[1], g[2], g[5], g[3], g[4])], True, (255, 255, 255) if g[0].startswith('ego') else (0, 170, 0), 1, cv2.LINE_AA)
    cv2.polylines(im, [quad(2.35, 0, 0, 6.5, 2.5)], True, (255, 255, 255), 2, cv2.LINE_AA)
    for oid, cls, x, y, yaw, l, w, vx, vy, ms, sen in m['obj']:
        col = COL.get(cls, (225, 225, 225)); cv2.polylines(im, [quad(x, y, yaw, max(l, 0.8), max(w, 0.8))], True, col, 2, cv2.LINE_AA); a = tuple(int(t) for t in px(x, y))
        if np.hypot(vx, vy) > 1: cv2.arrowedLine(im, a, tuple(int(t) for t in px(x + vx * 0.7, y + vy * 0.7)), col, 2, cv2.LINE_AA, tipLength=0.15)
        T(im, str(oid), (a[0] + 11, a[1] - 8), 0.55, col)
    fr = base.copy(); fr[:, :BW] = im; cv2.line(fr, (BW, 0), (BW, H), (60, 60, 60), 1); t = 0.05 * m['k']
    for s, y, sc, col in ((f"Cycle {m['k']:4d}   t = {t:6.2f} s", 32, 0.8, (255, 255, 255)), (f"Scene {m['pos'] + 1}/{npos}: {cap}", 64, 0.72, (0, 220, 255)), (f"Ego truck {m['v']:.0f} km/h", 94, 0.72, (0, 220, 255)), ('BEV ego frame (ISO 8855): x fwd / y left', 120, 0.5, (160, 160, 160))):
        pano.outlined(fr, s, (14, y), sc, col, 2 if sc > 0.6 else 1, 2)
    key = tuple(sorted(m['cams'].items()))
    if imgs.get('key') != key:                          # cameras run at 10 Hz: about every second panorama is new
        old = imgs.get('img', {}); imgs['img'] = {tok: old[tok] if tok in old else cv2.imread(c.ROOT + P['tokens'][tok]['filename']) for _, tok in key}
        pn = rig.compose({ch: imgs['img'][tok] for ch, tok in key})
        for ch, tok in key: pano.draw_boxes(pn, rig, ch, P['tokens'][tok]['dets'])
        imgs['pano'] = pano.decorate(pn, rig); imgs['key'] = key
    fr[:pano.PH, BW:] = imgs['pano']; return fr


if __name__ == '__main__': main()
