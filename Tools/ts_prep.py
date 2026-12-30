"""TruckScenes step 1 (run where the sensor files are): raw files -> compact per-scene caches.
    python ts_prep.py points <out>   LiDAR (deskewed, merged, ego frame) and 4D radar (ego-motion compensated)
    python ts_prep.py yolo   <out>   YOLOv8n on the 4 cameras: full image + a crop around the far road (YOLO_ONNX)
An optional third argument selects scenes (0,1,..). Finished parts are kept, so an interrupted run can be restarted.
LiDAR frame = LIDAR_LEFT + LIDAR_RIGHT + LIDAR_TOP_FRONT (they fire within +-12 ms) for the object clusters;
the three others (up to 50 ms apart) are added for display only, so moving cars are not smeared in the clusters."""
import os, sys, json, numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ts_common as c

MAIN = ['LIDAR_LEFT', 'LIDAR_RIGHT', 'LIDAR_TOP_FRONT']
X0, X1, Y1 = -80.0, 150.0, 60.0


def vox(P, s):
    k = np.floor(P / s).astype(np.int64); return np.sort(np.unique((k[:, 0] + 9999) * 10**10 + (k[:, 1] + 9999) * 10**5 + k[:, 2] + 9999, return_index=True)[1])


def sweep(B, d, t):
    """One LiDAR sweep in the ego frame at time t, every point corrected for the ego motion since its own time stamp."""
    p = c.read_pcd(d['filename']); P = c.xyz(p); M = d['calib']['M']; P = P @ M[:3, :3].T + M[:3, 3]
    ts = p['timestamp'].astype(np.int64) * 1e-6; Ti = np.linalg.inv(B.pose(t)); g = np.linspace(ts.min(), ts.max() + 1e-4, 17)
    b = np.clip(np.digitize(ts, g) - 1, 0, 15); out = np.empty_like(P)
    for i in range(16):
        q = b == i
        if q.any():
            G = Ti @ B.pose((g[i] + g[i + 1]) / 2); out[q] = P[q] @ G[:3, :3].T + G[:3, 3]
    m = (out[:, 0] > X0) & (out[:, 0] < X1) & (np.abs(out[:, 1]) < Y1) & (out[:, 2] > -4) & (out[:, 2] < 8)
    m &= ~((out[:, 0] > -15.5) & (out[:, 0] < 6.4) & (np.abs(out[:, 1]) < 1.65))          # own truck and trailer
    return out[m], np.clip(p['intensity'][m] * 255, 0, 255).astype(np.uint8)


def points(B, name, out):
    D = B.data[B.scenes[name]['token']]; res = {}; frames = []; op, oo, dp, do = [], [0], [], [0]
    for d in D['LIDAR_TOP_FRONT']:
        t = d['timestamp'] * 1e-6; S = {}
        for ch in c.LIDARS:
            e = min(D[ch], key=lambda e: abs(e['timestamp'] * 1e-6 - t))
            if abs(e['timestamp'] * 1e-6 - t) < 0.055: S[ch] = sweep(B, e, t)
        A = np.vstack([S[k][0] for k in MAIN if k in S])
        # height above local ground: minimum per 1 m cell, then over 5 x 5 cells
        gi = np.stack([A[:, 0] - X0, A[:, 1] + Y1], 1).astype(int); G = np.full((231, 121), 9.0, np.float32)
        np.minimum.at(G, (gi[:, 0], gi[:, 1]), A[:, 2].astype(np.float32)); G = cv2.erode(G, np.ones((5, 5), np.uint8)); G[G > 8] = 0
        # wet roads mirror the scene: points below the surface. The ground may not lie > 0.25 m under its 11 m neighbourhood.
        med = cv2.medianBlur(np.clip((G + 4) / 12 * 255, 0, 255).astype(np.uint8), 11).astype(np.float32) / 255 * 12 - 4; G = np.maximum(G, med - 0.25)
        h = A[:, 2] - G[gi[:, 0], gi[:, 1]]; m = (h > 0.3) & (h < 4.6); O = np.c_[A[m], h[m]]; O = O[vox(O[:, :3], 0.1)]
        op.append(np.round(O * 100).astype(np.int16)); oo.append(oo[-1] + len(O))
        P = np.vstack([s[0] for s in S.values()]); I = np.concatenate([s[1] for s in S.values()]); k = vox(P, 0.35)
        q = np.empty((len(k), 4), np.int16); q[:, :3] = np.round(P[k] * 100); q[:, 3] = I[k]; dp.append(q); do.append(do[-1] + len(k)); frames.append(t)
    res.update(lt=np.array(frames), op=np.vstack(op), oo=np.array(oo), dp=np.vstack(dp), do=np.array(do))
    for ch in c.RADARS:
        R, ro, rt = [], [0], []
        for d in D[ch]:
            t = d['timestamp'] * 1e-6; p = c.read_pcd(d['filename']); P = c.xyz(p); r = np.linalg.norm(P, axis=1); ok = (r > 0.5) & (r < 170)
            P, r = P[ok], r[ok]; u = P / r[:, None]; vr = (np.c_[p['vrel_x'], p['vrel_y'], p['vrel_z']][ok] * u).sum(1); M = d['calib']['M']
            v, w = B.ego_velocity(t); vg = vr + u @ (M[:3, :3].T @ (v + np.cross([0, 0, w], M[:3, 3]))); Pe = P @ M[:3, :3].T + M[:3, 3]
            k = (np.abs(Pe[:, 2] - 1.5) < 2.5 + 0.06 * r) & (np.abs(Pe[:, 1]) < Y1) & ~((Pe[:, 0] > -16) & (Pe[:, 0] < 6.4) & (np.abs(Pe[:, 1]) < 1.7))
            R.append(np.c_[Pe, r, np.arctan2(P[:, 1], P[:, 0]), np.arcsin(u[:, 2]), vr, vg, p['rcs'][ok]][k].astype(np.float32)); ro.append(ro[-1] + int(k.sum())); rt.append(t)
        res[ch] = np.vstack(R); res[ch + '_o'] = np.array(ro); res[ch + '_t'] = np.array(rt)
    np.savez_compressed(f'{out}/tmp_{name[-8:]}.npz', **res); os.replace(f'{out}/tmp_{name[-8:]}.npz', f'{out}/pts_{name[-8:]}.npz'); print(name, 'lidar', len(frames), 'obj pts/frame', oo[-1] // len(frames), 'display pts/frame', do[-1] // len(frames),
        'radar pts/scan', [len(res[ch]) // len(res[ch + '_t']) for ch in c.RADARS], flush=True)


def yolo(B, name, out):
    import onnxruntime as ort
    COCO = {0: 'PMOCT_Pedestrian', 1: 'PMOCT_Bicycle', 2: 'PMOCT_Car', 3: 'PMOCT_Motorbike', 5: 'PMOCT_Bus', 7: 'PMOCT_Truck'}
    so = ort.SessionOptions(); so.intra_op_num_threads = 4; net = ort.InferenceSession(os.environ.get('YOLO_ONNX', 'yolov8n.onnx'), so); inp = net.get_inputs()[0].name
    def run(img, ox, oy):
        h, w = img.shape[:2]; r = 640 / max(h, w); nh, nw = round(h * r), round(w * r); pad = np.full((640, 640, 3), 114, np.uint8); pad[:nh, :nw] = cv2.resize(img, (nw, nh))
        o = net.run(None, {inp: pad[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255})[0][0].T
        sc = o[:, 4:]; cl = sc.argmax(1); cf = sc.max(1); k = (cf > 0.3) & np.isin(cl, list(COCO)); o, cl, cf = o[k], cl[k], cf[k]
        b = np.c_[o[:, 0] - o[:, 2] / 2, o[:, 1] - o[:, 3] / 2, o[:, 0] + o[:, 2] / 2, o[:, 1] + o[:, 3] / 2] / r + [ox, oy, ox, oy]
        return [(b[i], int(cl[i]), float(cf[i])) for i in range(len(b))]
    # crops (x0, y0, w, h) around the far road: straight ahead for the front cameras, straight behind for the rear ones
    CR = {'CAMERA_LEFT_FRONT': (640, 280, 800, 420), 'CAMERA_RIGHT_FRONT': (480, 280, 800, 420), 'CAMERA_LEFT_BACK': (0, 300, 800, 420), 'CAMERA_RIGHT_BACK': (1180, 300, 800, 420)}
    fn = f'{out}/yolo_{name[-8:]}.json'; full = {}
    for ch in c.CAMS:
        part = f'{out}/yolo_{name[-8:]}_{ch}.json'; res = {}
        if os.path.exists(part): full.update(json.load(open(part))); continue
        for d in B.data[B.scenes[name]['token']][ch]:
            im = cv2.imread(c.ROOT + d['filename']); x, y, w, h = CR[ch]; crop = run(im[y:y + h, x:x + w], x, y)
            # crop boxes cut by the crop border are dropped (the full image has them complete)
            crop = [q for q in crop if q[0][0] > x + 4 and q[0][1] > y + 4 and q[0][2] < x + w - 4 and q[0][3] < y + h - 4]
            a = crop + run(im, 0, 0); a.sort(key=lambda q: -q[2]); keep = []
            for b, cl, cf in a:
                ok = True
                for b2, _, _ in keep:
                    iw = min(b[2], b2[2]) - max(b[0], b2[0]); ih = min(b[3], b2[3]) - max(b[1], b2[1])
                    if iw > 0 and ih > 0:
                        I = iw * ih; A1 = (b[2] - b[0]) * (b[3] - b[1]); A2 = (b2[2] - b2[0]) * (b2[3] - b2[1])
                        if I / (A1 + A2 - I) > 0.45 or I / min(A1, A2) > 0.85: ok = False; break
                if ok: keep.append((b, cl, cf))
            res[d['token']] = [[COCO[cl], round(cf, 4)] + [round(float(v), 1) for v in np.clip(b, 0, [1979, 942, 1979, 942])] for b, cl, cf in keep]
        json.dump(res, open(part + '.tmp', 'w')); os.replace(part + '.tmp', part); full.update(res); print(name, ch, len(res), 'images', sum(map(len, res.values())), 'boxes', flush=True)
    json.dump(full, open(fn, 'w'))


if __name__ == '__main__':
    what, out = sys.argv[1], sys.argv[2]; os.makedirs(out, exist_ok=True); B = c.Tables()
    only = [int(i) for i in sys.argv[3].split(',')] if len(sys.argv) > 3 else range(len(c.SEQ))
    for name in [c.SEQ[i][0] for i in only]:
        f = f'{out}/' + ('pts_%s.npz' if what == 'points' else 'yolo_%s.json') % name[-8:]
        if os.path.exists(f): continue                     # restartable
        (points if what == 'points' else yolo)(B, name, out)
