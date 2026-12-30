"""TruckScenes step 3: fused result -> render plan, FusionInspector data and 3D scene.
    python ts_export.py <cache dir> <dir with pmoi_ts.pkl> <out dir>
Writes ts_frames.json.gz (input of ts_render.py), inspector_data.json and Scene3D/ (same formats as the nuScenes sets).
Inspector time runs on over the scene cuts: cycle k ends at t = 0.05 k; every scene is 400 cycles (20 s).
The six radars give about 4.9 million detections in 2 minutes; the RDI table keeps the detections that belong to a fused
object (A.4.3), RDI_PER_OBJ per object and radar scan (highest RCS). The video shows all moving detections."""
import os, sys, json, gzip, zlib, pickle, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ts_common as c, pano
from iso_columns import PMOI_COLS, RDI_COLS, CDI_COLS
S, CX, CY, VW, VH = c.BEV_S, c.BEV_CX, c.BEV_CY, c.BEV_W, c.VH          # BEV part of the video
PX = c.BEV_W; pano.configure(**c.PANO); RDI_PER_OBJ = 1; NCYC = 400
P3 = 'Position {radial distance, azimuth, elevation}'
r3 = lambda v: None if v is None else round(float(v), 3)
px = lambda x, y: (CX - y * S, CY - x * S)


def corners(x, y, yaw, l, w):
    q = np.array([[l / 2, w / 2], [l / 2, -w / 2], [-l / 2, -w / 2], [-l / 2, w / 2]]); R = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]]); return q @ R.T + [x, y]


class GT:
    """Annotations of a scene, interpolated between the 2 Hz keyframes."""
    def __init__(s, B, scene):
        s.S = B.samples[B.scenes[scene]['token']]; s.t = np.array([x['timestamp'] * 1e-6 for x in s.S]); s.A = [{a['instance_token']: a for a in B.ann[x['token']]} for x in s.S]

    def at(s, t, Te, rmax=100):
        i = int(np.clip(np.searchsorted(s.t, t) - 1, 0, len(s.t) - 1)); j = min(i + 1, len(s.t) - 1); w = float(np.clip((t - s.t[i]) / max(s.t[j] - s.t[i], 1e-6), 0, 1)) if j > i else 0.0; Ti = np.linalg.inv(Te); out = []
        if abs(t - s.t[i]) > 0.6 and abs(t - s.t[j]) > 0.6: return out
        for k, a in s.A[i].items():
            cat = a['category']
            if not cat.startswith(('vehicle', 'human')): continue
            b = s.A[j].get(k)
            if b is None:
                if w > 0.3: continue
                b = a
            p = Ti[:3, :3] @ ((1 - w) * np.array(a['translation']) + w * np.array(b['translation'])) + Ti[:3, 3]
            if np.hypot(*p[:2]) > rmax: continue
            y = []
            for q in (a, b): R = Ti[:3, :3] @ c.quat_to_R(q['rotation']); y.append(np.arctan2(R[1, 0], R[0, 0]))
            yaw = y[0] + w * ((y[1] - y[0] + np.pi) % (2 * np.pi) - np.pi); wd, l, h = a['size']; name = cat.split('.')[1] if cat.count('.') else cat
            out.append([name] + [round(float(v), 3) for v in (*p, l, wd, h, (yaw + np.pi) % (2 * np.pi) - np.pi)])
        return out


def main():
    cache, src, out = sys.argv[1:4]; os.makedirs(out + '/Scene3D', exist_ok=True); B = c.Tables(); M = pickle.load(open(src + '/pmoi_ts.pkl', 'rb')); MET = json.load(open(src + '/metrics_ts.json'))
    rig = {}
    for cb in B.calib.values():
        if cb['channel'] in c.CAMS: rig[cb['channel']] = dict(K=np.array(cb['camera_intrinsic']), R=cb['M'][:3, :3], w=1980, h=943)
    for n, a in c.AZ.items(): rig[n]['az'] = a
    P = pano.Rig(rig); plan, frames, rdi, cdi, cyc3 = [], [], [], [], []; cnt = {}; tokens = {}; blob = bytearray(); npts = 0; cur = -1; key = {}; last_cdi = {}
    yaw_ax = {cb['channel']: float(np.arctan2(cb['M'][1, 2 if cb['channel'] in c.CAMS else 0], cb['M'][0, 2 if cb['channel'] in c.CAMS else 0])) for cb in B.calib.values()}
    pitch = {cb['channel']: float(np.arcsin(-cb['M'][2, 2 if cb['channel'] in c.CAMS else 0])) for cb in B.calib.values()}
    D = {}; dt = {}
    for sc in B.data.values():
        for v in sc.values():
            for d in v: D[d['token']] = d
    for m in M:
        si, k, Te, tick = m['_scene'], m['header']['Cycle counter'], m['_Te'], m['_tick']; pos = (k - 1) // NCYC
        if pos != cur:
            cur = pos; Z = np.load(f'{cache}/pts_{c.SEQ[si][0][-8:]}.npz'); Z = {q: Z[q] for q in Z.files}; G = GT(B, c.SEQ[si][0]); last_cdi = {}
        rel = lambda t: round(t - m['_T0'] + pos * NCYC * c.CYC, 4); ids = {o['Object ID'] for o in m['objects']}
        for a in m['_arr']:
            ch, t, refs = a[0], a[2], a[3]; cnt[ch] = cnt.get(ch, 0) + 1
            if ch.startswith('RADAR'):
                A = Z[ch][Z[ch + '_o'][a[1]]:Z[ch + '_o'][a[1] + 1]]; by = {}
                for i, x in enumerate(refs):
                    if x is not None: by.setdefault(x, []).append(i)
                for i in sorted(i for l in by.values() for i in sorted(l, key=lambda i: -A[i, 8])[:RDI_PER_OBJ]):
                    q = A[i]; key[ch, a[1], i] = len(rdi); sr, sa = 0.1 + 0.002 * q[3], 0.005
                    rdi.append([k, ch, cnt[ch], rel(t), i, refs[i], None, round(float(q[3]), 2), round(float(q[4]), 4), round(float(q[5]), 4), None, None, round(float(q[6]), 2), None, round(float(q[8]), 1), None, round(float(q[0]), 2), round(float(q[1]), 2), round(float(q[7]), 2)])
            else:
                for i, e in enumerate(a[4]):
                    r, az, el = e[P3]; er = e[P3 + ' – error']; key[a[1], i] = len(cdi)
                    cdi.append([k, ch, cnt[ch], rel(t), i, refs[i], e['Existence probability – detection level'], r, round((az - yaw_ax[ch] + np.pi) % (2 * np.pi) - np.pi, 5), round(el + pitch[ch], 5), *er, *e['Extent {azimuth, elevation}'], 1, e['Detection classification type'], e['Detection classification type – confidence'], *e['_bbox_px']])
                tokens[a[1]] = {'channel': ch, 'filename': D[a[1]]['filename'], 'dets': [[*e['_bbox_px'], e['Detection classification type'], e['Detection classification type – confidence']] for e in a[4]]}
                last_cdi[ch] = (a[1], [e['_bbox_px'] for e in a[4]])
        objs, vis, brief = [], [], []
        for o in m['objects']:
            p, pe = o['Position – object level {x, y, z}'], o['Position – object level {x, y, z} – error']; v, ve = o['Velocity {x, y, z} – object level'], o['Velocity {x, y, z} – object level – error']; yaw = o['Orientation {yaw, pitch, roll}'][0]; l, w, h = o['Bounding box extent {length, width, height}']; q = corners(p[0], p[1], yaw, max(l, 0.8), max(w, 0.8))
            vals = [o['Object ID'], o['Existence probability – object level'], o['Age'], o['Number of valid observations – object level'], o['Measurement status – object level'], o['Tracking motion model'], o['Potentially moving object classification type'], o['Potentially moving object classification type – confidence'], o['Reference point'],
                    *p, pe[0], pe[1], yaw, l, w, h, v[0], v[1], ve[0], ve[1], o['Movement status'], rel(m['header']['Time stamp – measurement']), rel(tick), '+'.join(o['_contributing_sensors'])]
            objs.append({'id': o['Object ID'], 'poly': [round(float(u), 1) for pt in q for u in px(*pt)], 'v': [round(float(u), 4) if isinstance(u, (float, np.floating)) else u for u in vals]})
            brief.append([o['Object ID'], o['Potentially moving object classification type'], round(p[0], 2), round(p[1], 2), round(yaw, 3), round(float(l), 2), round(float(w), 2), v[0], v[1], o['Movement status'][3:], ''.join(q[0].upper() for q in o['_contributing_sensors'])])
        for ch, i in m['_last']['radar'].items():
            for j in range(Z[ch + '_o'][i], Z[ch + '_o'][i + 1]):
                n = key.get((ch, i, j - Z[ch + '_o'][i]))
                if n is not None: u, vv = px(*Z[ch][j, :2]); vis.append([0, n, 0, round(float(u), 1), round(float(vv), 1)]) if 0 <= u < VW and 0 <= vv < VH else None
        for ch, (tok, bb) in last_cdi.items():
            for i, b in enumerate(bb):
                if not pano.in_window(P, ch, b): continue
                row, poly = P.box_outline(ch, b); x0, y0 = poly.min(0); x1, y1 = poly.max(0); x0, x1 = max(x0, 0), min(x1, pano.PW - 1); y0, y1 = max(y0, pano.ROW_Y[row]), min(y1, pano.ROW_Y[row] + pano.RH - 1)
                if x1 > x0 and y1 > y0: vis.append([1, key[tok, i], 1, *[round(float(u), 1) for u in (PX + x0, y0, PX + x1, y1)]])
        frames.append({'cycle': k, 't': round(c.CYC * k, 3), 'objects': objs, 'vis': vis}); gt = G.at(tick, Te); v = B.ego_velocity(tick)[0][0] * 3.6; last_cam = {ch: t for ch, (t, _) in last_cdi.items()}
        # points of the newest sweep, moved from the sweep's ego frame to the tick
        i = max(m['_last']['lidar'], 0); Mv = np.linalg.inv(Te) @ B.pose(float(Z['lt'][i]))
        plan.append({'k': k, 'scene': si, 'pos': pos, 'cams': last_cam, 'radar': m['_last']['radar'], 'lidar': i, 'M': np.round(Mv, 5).tolist(), 'v': round(float(v), 1), 'obj': brief, 'gt': [[g[0], g[1], g[2], g[4], g[5], g[7]] for g in gt], 'n': len(brief)})
        O = Z['op'][Z['oo'][i]:Z['oo'][i + 1]].astype(float) / 100; Q = Z['dp'][Z['do'][i]:Z['do'][i + 1]].astype(float); O = O[(np.abs(O[:, 1]) < 35) & (O[:, 0] < 90) & (O[:, 0] > -50)]; g0 = Q[(np.abs(Q[:, 1]) < 2500) & (np.abs(Q[:, 0]) < 4500)]
        rng = np.random.default_rng(i); near = np.hypot(O[:, 0], O[:, 1]); pr = np.clip((near / 25) ** 1.5, 0.05, 1); A3 = O[rng.random(len(O)) < pr * 3000 / max(pr.sum(), 3000), :3]; g0 = g0[rng.random(len(g0)) < 700 / max(len(g0), 1)]
        A3 = np.vstack([A3, g0[:, :3] / 100]) @ Mv[:3, :3].T + Mv[:3, 3]; q = np.empty(len(A3), dtype=[('x', '<i2'), ('y', '<i2'), ('z', '<i2'), ('i', 'u1')])
        for n, a in enumerate('xyz'): q[a] = np.round(A3[:, n] * 100)
        q['i'] = 40; q = q[np.lexsort((q['y'], q['x'] // 100))]; blob += q.tobytes(); cyc3.append({'cycle': k, 't': round(c.CYC * k, 3), 'offset': npts, 'count': len(q), 'lidar_t': rel(float(Z['lt'][i])), 'gt': [g for g in gt if np.hypot(g[1], g[2]) < 80]}); npts += len(q)
        if k % NCYC == 0: print(c.SEQ[si][1], 'rdi', len(rdi), 'cdi', len(cdi), flush=True)
    names = [c.SEQ[i] for i in dict.fromkeys(m['_scene'] for m in M)]
    json.dump({'scenes': names, 'rig': {n: {'K': r['K'].tolist(), 'R': r['R'].tolist(), 'w': r['w'], 'h': r['h']} for n, r in rig.items()}, 'tokens': tokens, 'cycles': plan, 't0': [m['_T0'] for m in M[::NCYC]], 'cam_pos': {n: [cb['translation'] for cb in B.calib.values() if cb['channel'] == n][0] for n in c.CAMS}, 'metrics': MET, 'bev': [S, CX, CY]}, gzip.open(out + '/ts_frames.json.gz', 'wt'), default=float)
    A = MET['all']; csi = A['TP'] / (A['TP'] + A['FP'] + A['FN'])
    tables = [{'key': 'rdi', 'title': 'RDI radar', 'picker': 'Radar detection', 'interface': f'ISO 23150 RDI, six 4D radars. Only the strongest detection per fused object and radar scan', 'color': [0.0, 0.9, 1.0], 'cycle_col': 0, 'ref_col': 5, 'min_window': 1, 'label': [[7, 'r = ', ' m'], [12, 'v_r = ', ' m/s']], 'columns': RDI_COLS, 'rows': rdi},
              {'key': 'cdi', 'title': 'CDI camera', 'picker': 'Camera detection', 'interface': 'ISO 23150 CDI (camera detection interface), 4 cameras', 'color': [1.0, 1.0, 0.0], 'cycle_col': 0, 'ref_col': 5, 'min_window': 1, 'label': [[16, '', ''], [17, '', ' %']], 'columns': CDI_COLS, 'rows': cdi}]
    J = {'format': 'FusionInspector/2', 'scene': 'MAN TruckScenes v1.2-mini, 6 scenes', 'dataset': 'TruckScenes (LiDAR clusters + YOLO camera + 4D radar)',
         'fusion': f'6 LiDARs + six 4D radars + 4 cameras, EKF/GNN tracker, 6 scenes of 20 s (tracker reset at each cut). Keyframe metrics (GT <= 75 m): recall {A["recall"]:.2f}, precision {A["precision"]:.2f}, CSI {csi:.2f}, moving-object recall {A["moving_recall"]:.2f}, position error {A["pos_err_mean_m"]:.2f} m (cars), velocity error {A["vel_err_mean_mps"]:.2f} m/s',
         'video': {'file': 'fusion_truckscenes_20fps.mp4', 'width': c.VW, 'height': c.VH, 'fps': 20, 'frames': len(frames), 'bev_rect': [0, 0, c.BEV_W, c.VH], 'cam_rect': [c.BEV_W, 0, pano.PW, pano.PH], 'ui_object_list': True}, 'tab_order': ['calib', 'cdi', 'rdi', 'pmoi', 'history'], 'pmoi_columns': PMOI_COLS, 'tables': tables, 'frames': frames}
    json.dump(J, open(out + '/inspector_data.json', 'w'), ensure_ascii=False, separators=(',', ':'), default=lambda o: o.item())
    files = []; a = 0; lim = 24_000_000
    while a < len(blob):
        e = max(x for x in ((q['offset'] + q['count']) * 7 for q in cyc3) if x <= a + lim); z = zlib.compress(bytes(blob[a:e]), 9); f = f'points_{len(files)}.bin'; open(f'{out}/Scene3D/{f}', 'wb').write(z); files.append({'file': f, 'raw_bytes': e - a}); a = e
    cal = {cb['channel']: cb for cb in B.calib.values()}
    json.dump({'format': 'FusionInspector/scene3d-1', 'scene': J['scene'], 'frame': 'ego frame at the cycle tick, ISO 8855 [m]', 'points': {'files': files, 'compression': 'zlib', 'raw_bytes': len(blob), 'stride': 7, 'layout': 'int16 x, y, z [cm], uint8 intensity', 'total': npts}, 'ego': {'size': [6.5, 2.5, 3.6], 'center': [2.35, 0.0, 1.8]},
               'cameras': [dict(name=n, pos=cal[n]['translation'], rot=cal[n]['M'][:3, :3].tolist(), fx=cal[n]['camera_intrinsic'][0][0], fy=cal[n]['camera_intrinsic'][1][1], cx=cal[n]['camera_intrinsic'][0][2], cy=cal[n]['camera_intrinsic'][1][2], width=1980, height=943) for n in c.CAMS],
               'radars': [dict(name=n, pos=cal[n]['translation'], yaw=yaw_ax[n]) for n in c.RADARS], 'lidar': dict(name='LIDAR_TOP_FRONT', pos=cal['LIDAR_TOP_FRONT']['translation']), 'gt_columns': ['class', 'x', 'y', 'z', 'length', 'width', 'height', 'yaw'], 'first_cycle': 1, 'cycles': cyc3},
              open(out + '/Scene3D/scene3d.json', 'w'), separators=(',', ':'), default=float)
    print('frames', len(frames), 'rdi', len(rdi), 'cdi', len(cdi), '3D points', npts, {f: os.path.getsize(f'{out}/{f}') // 1000000 for f in ('inspector_data.json', 'ts_frames.json.gz', 'Scene3D/scene3d.json')}, [os.path.getsize(f"{out}/Scene3D/{f['file']}") // 1000000 for f in files])


if __name__ == '__main__': main()
