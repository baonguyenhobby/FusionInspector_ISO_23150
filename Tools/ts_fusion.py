"""TruckScenes step 2: LiDAR clusters + 4D radar + camera -> fused PMOI every 50 ms, 6 scenes in one sequence.
    python ts_fusion.py <cache dir from ts_prep.py> <out dir>
Same EKF/GNN core and ISO 23150 output as fusion.py, adapted to highway driving with 6 LiDARs, 6 4D radars, 4 cameras:
  * track-guided segmentation: a confirmed vehicle first claims the points in its predicted box, so a truck next to
    a guard rail does not melt into it; the remaining points are clustered
  * static-occupancy map: cells that stay occupied while the ego drives past are infrastructure; moving tracks may not
    use their points (guard rails, walls, vegetation, parked vehicles)
  * LiDAR clusters up to 150 m, anchored at the visible vehicle end (a rear face alone is not the vehicle centre)
  * new tracks take their start speed from radar Doppler along the road direction (oncoming traffic closes at 50 m/s)
  * radar: Doppler update; position too when LiDAR has not seen the object for 0.3 s
  * camera: matched by projected 3D box (IoU), votes the class
The tracker is reset at every scene cut; object IDs keep counting, so an ID is unique in the whole sequence."""
import os, sys, json, pickle, time, numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scipy import ndimage
from scipy.optimize import linear_sum_assignment
from scipy.sparse.csgraph import connected_components
import ts_common as c
from fusion import Fusion, Track
CYC = c.CYC; NCYC = 400; X0, Y1 = -80.0, 60.0


def clusters(P, h):
    """Object points (ego frame) -> vehicle / pedestrian candidates with their convex hull."""
    C = 0.25; ci = np.stack([(P[:, 0] - X0) / C, (P[:, 1] + Y1) / C], 1).astype(int); occ = np.zeros((921, 481), bool); occ[ci[:, 0], ci[:, 1]] = True
    r = np.hypot(P[:, 0], P[:, 1]); far = np.zeros_like(occ); m = r > 45; far[ci[m, 0], ci[m, 1]] = True
    # range-adaptive gap tolerance, larger along the driving direction (ring spacing) than across (guard rails)
    dil = ndimage.binary_dilation(occ, np.ones((3, 1))) | ndimage.binary_dilation(far, np.ones((7, 3)))
    lab, n = ndimage.label(dil, np.ones((3, 3))); l = lab[ci[:, 0], ci[:, 1]]; o = np.argsort(l, kind='stable'); st = np.searchsorted(l[o], np.arange(1, n + 2)); out = []
    for k in range(n):
        i = o[st[k]:st[k + 1]]
        if len(i) < 4: continue
        q = P[i]; e = q[:, :2].max(0) - q[:, :2].min(0); H = h[i].max()
        if max(e) > 26 or H < 0.8: continue
        hull = cv2.convexHull(q[:, :2].astype(np.float32))[:, 0]; (cx, cy), (a, b), ang = cv2.minAreaRect(hull); L, W = max(a, b), min(a, b)
        yaw = np.deg2rad(ang) + (0 if a >= b else np.pi / 2); yaw = (yaw + np.pi / 2) % np.pi - np.pi / 2; rng = float(np.hypot(cx, cy))
        ped = L < 1.2 and W < 1.0 and 1.1 < H < 2.1 and rng < 45
        veh = 1.2 < L < 25 and W < 3.6 and not (L > 6 and W < 0.7) and not (H > 2.6 and L < 1.6) and H > (0.9 if rng < 60 else 0.8)
        if not (ped or veh) or veh and len(i) < np.clip(15000 / rng**2, 4, 40): continue
        out.append(dict(pos=np.array([cx, cy], float), L=float(L), W=float(W), H=float(H), yaw=float(yaw), n=len(i), ped=bool(ped), range=rng, hull=hull.astype(float), zb=float((q[:, 2] - h[i]).mean())))
    return out


class HFusion(Fusion):
    def __init__(s, rig):
        super().__init__(('lidar', 'radar', 'camera')); s.qa = {'veh': 3.0, 'ped': 1.0}; s.rig = rig; s.rbuf = []; s.first = np.full((3200, 3200), 1e9, np.float32); s.seen = np.full((3200, 3200), -1e9, np.float32); s.t00 = None

    def _box(s, tr, Ti):
        """Track centre and heading in the ego frame."""
        p = Ti[:2, :2] @ tr.x[:2] + Ti[:2, 3]; ey = np.arctan2(Ti[1, 0], Ti[0, 0])
        return p, s.yaw(tr) + ey

    @staticmethod
    def yaw(tr): return getattr(tr, 'yaw_f', getattr(tr, 'yaw_meas', 0.0))

    def _predict(s, t):
        """Constant velocity; vehicles accelerate along their heading much more than across it."""
        for tr in s.tracks:
            dt = t - tr.t
            if dt <= 0: continue
            F = np.eye(4); F[0, 2] = F[1, 3] = dt; q1, q2 = (1.0, 1.0) if tr.kind == 'ped' else (3.0, 0.7) if tr.speed > 2 else (2.0, 1.0)
            y = s.yaw(tr); R = np.array([[np.cos(y), -np.sin(y)], [np.sin(y), np.cos(y)]]); G = np.vstack([np.eye(2) * dt * dt / 2, np.eye(2) * dt]) @ R @ np.diag([q1, q2])
            tr.x = F @ tr.x; tr.P = F @ tr.P @ F.T + G @ G.T; tr.t = t

    @staticmethod
    def _heading(tr):
        """Heading low-pass: velocity direction when driving, LiDAR box orientation when standing."""
        a = np.arctan2(tr.x[3], tr.x[2]) if tr.speed > 2 else getattr(tr, 'yaw_meas', 0.0)
        if not hasattr(tr, 'yaw_f'): tr.yaw_f = float(a); return
        g = np.clip(0.04 * tr.speed, 0.08, 0.6) if tr.speed > 2 else 0.1; tr.yaw_f += float(g * ((a - tr.yaw_f + np.pi) % (2 * np.pi) - np.pi))

    # ------------------------------------------------------------ LiDAR
    def static_age(s, t, P, Te):
        """Seconds for which the 0.5 m cell of every point has been occupied without a gap > 0.8 s (global frame)."""
        if s.t00 is None: s.t00 = t
        t = t - s.t00; g = ((P[:, :2] @ Te[:2, :2].T + Te[:2, 3]) / 0.5 + 1600).astype(int).clip(0, 3199); i, j = g[:, 0], g[:, 1]
        new = t - s.seen[i, j] > 0.8; s.first[i[new], j[new]] = t; s.seen[i, j] = t; return t - s.first[i, j]

    def claim(s, P, h, Te, age):
        """Points of confirmed vehicles -> one measurement each; returns {track index: object}, mask of the free points."""
        free = np.ones(len(P), bool); out = {}; Ti = np.linalg.inv(Te); xy = P[:, :2]
        for i in sorted(range(len(s.tracks)), key=lambda i: np.hypot(*(s.tracks[i].x[:2] - Te[:2, 3]))):
            tr = s.tracks[i]
            if not tr.confirmed or tr.kind != 'veh' or tr.nh.get('lidar', 0) < 3: continue
            p, y = s._box(tr, Ti); d = xy - p; big = tr.dim[2] > 2.5; k = np.flatnonzero(free & (np.abs(d[:, 0]) < 13) & (np.abs(d[:, 1]) < 13) & ((age < (tr.dim[0] + 1.5) / max(tr.speed, 0.1) + 0.3) if tr.speed > 2.5 else True))
            a = d[k, 0] * np.cos(y) + d[k, 1] * np.sin(y); b = -d[k, 0] * np.sin(y) + d[k, 1] * np.cos(y); m = (np.abs(a) < tr.dim[0] / 2 + (1.2 if big else 0.7)) & (np.abs(b) < tr.dim[1] / 2 + 0.35); k = k[m]
            need = np.clip(15000 / max(p @ p, 1), 5, 40)                  # LiDAR points expected on a vehicle at this range
            if len(k) < need or h[k].max() < 0.55 * min(tr.dim[2], 2.0): continue
            o = np.argsort(a[m]); gaps = np.flatnonzero(np.diff(a[m][o]) > (1.2 if np.hypot(*p) < 45 else 2.2))
            if len(gaps):
                seg = np.split(o, gaps + 1); sel = max(seg, key=len); m2 = np.flatnonzero(m)[sel]; k = k[sel]; a, b, m = a[m2], b[m2], np.ones(len(m2), bool)
                if len(k) < need: continue
            q = P[k]; hull = cv2.convexHull(q[:, :2].astype(np.float32))[:, 0]; L, W = float(np.ptp(a[m])), float(np.ptp(b[m])); free[k] = False
            if L < 0.3 and W < 0.3: continue
            out[i] = dict(pos=q[:, :2].mean(0), L=L, W=W, H=float(np.percentile(h[k], 95)) + 0.1, yaw=float((y + np.pi / 2) % np.pi - np.pi / 2), n=len(k), ped=False, range=float(np.hypot(*p)), hull=hull.astype(float), zb=float((q[:, 2] - h[k]).mean()), own=True)
        return out, free

    def lidar(s, t, P, h, Te):
        s._predict(t); age = s.static_age(t, P, Te); own, free = s.claim(P, h, Te, age); Pf, Af = P[free], age[free]; objs = clusters(Pf, h[free]); own = list(own.items()); no = len(objs); objs = objs + [q for _, q in own]
        Ti = np.linalg.inv(Te); R2 = Te[:2, :2]; ego = Te[:2, 3]; ey = np.arctan2(Te[1, 0], Te[0, 0]); mine = {i: no + n for n, (i, _) in enumerate(own)}
        N, M = len(s.tracks), len(objs); used = set(); Cst = np.full((N, M), 1e6); Zs = {}
        G = np.array([R2 @ q['pos'] + ego for q in objs]).reshape(-1, 2); S0 = np.array([tr.x[:2] for tr in s.tracks]).reshape(-1, 2)
        for i, tr in enumerate(s.tracks):
            near = np.where(np.hypot(*(G - S0[i]).T) < 6 + tr.dim[0] / 2)[0] if M else []
            for j in ([mine[i]] if i in mine else [j for j in near if j < no]):
                q = objs[j]
                if tr.confirmed and (tr.kind == 'ped') != q['ped'] and not (tr.kind == 'veh' and q['L'] < 1.5): continue
                z, ob = s._anchor(tr, q, R2, ego); S = tr.P[:2, :2] + np.eye(2) * (0.3 + 0.004 * q['range'])**2; y = z - tr.x[:2]; d2 = float(y @ np.linalg.solve(S, y))
                if d2 < (30 if i in mine else 11.8): Cst[i, j] = d2 + np.log(np.linalg.det(S)); Zs[i, j] = (z, ob)
        r, cc = linear_sum_assignment(Cst) if N and M else ([], []); H = np.array([[1, 0, 0, 0], [0, 1, 0, 0.]])
        for i, j in zip(r, cc):
            if Cst[i, j] > 1e5: continue
            tr, q = s.tracks[i], objs[j]; z, (Lo, Wo) = Zs[i, j]; tr.update(z, tr.x[:2], H, np.eye(2) * (0.3 + 0.004 * q['range'])**2, 'lidar'); used.add(j)
            if tr.kind == 'veh':
                lm = getattr(tr, 'Lmax', 0); car = tr.cls and max(tr.cls, key=tr.cls.get) == 'PMOCT_Car' and tr.cls['PMOCT_Car'] > 1.5; cap = 5.4 if car or tr.dim[2] < 2.4 else 20.0; Lo, Wo = min(Lo, cap), min(Wo, 2.05 if cap < 6 else 2.7); lm, wm = lm or Lo, getattr(tr, 'Wmax', Wo); tr.Lmax = lm + (0.3 if Lo > lm else 0.02) * (Lo - lm); tr.Wmax = wm + (0.3 if Wo > wm else 0.02) * (Wo - wm)
                big = tr.dim[2] > 2.8 and tr.Wmax > 2.2; Lp = 6.5 if big else 4.5; tr.dim[0] += 0.3 * (np.clip(max(tr.Lmax, Lp), 1.5, 20) - tr.dim[0]); tr.dim[1] += 0.3 * (np.clip(max(tr.Wmax, 2.5 if big else 1.8), 0.6, 2.7) - tr.dim[1])
            tr.dim = [float(x) for x in tr.dim]; tr.dim[2] += 0.2 * (max(q['H'] + 0.1, 1.2) - tr.dim[2]); tr.zb = 0.7 * getattr(tr, 'zb', q['zb']) + 0.3 * q['zb']
            tr.Lraw = 0.7 * getattr(tr, 'Lraw', q['L']) + 0.3 * q['L']; tr.road = False
            if q['L'] > 2.5 and q['L'] > 1.4 * q['W'] and not (q.get('own') and tr.speed < 2):
                a = q['yaw'] + ey; ref = s.yaw(tr) if hasattr(tr, 'yaw_meas') or tr.speed > 2 else ey
                if np.cos(a - ref) < 0: a += np.pi
                tr.yaw_meas = a
            elif not hasattr(tr, 'yaw_meas'): tr.yaw_meas = ey
            s._heading(tr)
        for j, q in enumerate(objs):
            if j in used or j >= no: continue
            g = G[j]
            old = len(Af) and np.median(Af[(np.abs(Pf[:, 0] - q['pos'][0]) < q['L'] / 2 + 0.3) & (np.abs(Pf[:, 1] - q['pos'][1]) < q['L'] / 2 + 0.3)] if q['range'] < 200 else [0])
            if any(np.hypot(*(tr.x[:2] - g)) < (0.9 if q['ped'] else 2.0) or s._inside(tr, g, 0.4) for tr in s.tracks): continue
            v = s._doppler(t, g, Te, q) if not q['ped'] else None
            if v is not None and np.hypot(*v) > 2.5 and old > (q['L'] + 2) / np.hypot(*v) + 0.4: v = np.zeros(2)
            P = np.diag([0.6**2, 0.6**2, 4.0**2, 2.0**2]) if v is not None else np.diag([0.5**2, 0.5**2, 6.0**2, 6.0**2])
            if v is not None: P[2:, 2:] = R2 @ np.diag([4.0**2, 1.5**2]) @ R2.T
            tr = Track(t, g, 'lidar', cls='ped' if q['ped'] else 'veh', v=v, P=P); tr.yaw_meas = q['yaw'] + ey if q['L'] > 2.5 else ey; tr.zb = q['zb']; tr.yaw_f = float(np.arctan2(v[1], v[0])) if v is not None and np.hypot(*v) > 2 else float(tr.yaw_meas)
            if not q['ped']: tr.dim = [max(4.5, min(q['L'], 5.6 if q['H'] < 2.4 else 20)), max(1.8, min(q['W'], 2.6)), q['H']]
            tr.dim[2] = q['H']; tr.exist = 0.3; s.tracks.append(tr)

    def _anchor(s, tr, q, R2, ego):
        """Centre measurement: the visible extent is attached to the end / side that faces the sensor."""
        if tr.kind == 'ped': return R2 @ q['pos'] + ego, (q['L'], q['W'])
        y = s.yaw(tr); e = np.array([np.cos(y), np.sin(y)]); f = np.array([-e[1], e[0]]); h = q['hull'] @ R2.T; a, b = h @ e, h @ f; c0 = tr.x[:2] - ego
        res = np.zeros(2)
        for ax, v, D, ref in ((e, a, tr.dim[0], c0 @ e), (f, b, tr.dim[1], c0 @ f)):
            lo, hi = v.min(), v.max(); L = max(D, hi - lo)
            if hi - lo > D + 2.5 and tr.hits > 5: m = np.clip(ref, lo + D / 2, hi - D / 2)
            elif lo > 0: m = lo + L / 2                   # we look at the near end
            elif hi < 0: m = hi - L / 2
            else: m = np.clip(ref, hi - L / 2, lo + L / 2)     # alongside: any centre that covers the points
            res += ax * m
        return res + ego, (a.max() - a.min(), b.max() - b.min())

    def _inside(s, tr, g, m):
        y = s.yaw(tr); d = g - tr.x[:2]; return abs(d[0] * np.cos(y) + d[1] * np.sin(y)) < tr.dim[0] / 2 + m and abs(-d[0] * np.sin(y) + d[1] * np.cos(y)) < tr.dim[1] / 2 + m

    def _doppler(s, t, g, Te, q):
        """Start velocity along the road direction from the radar points on this cluster (last 0.12 s)."""
        e = Te[:2, 0] / np.hypot(*Te[:2, 0]); vs = []
        for tt, pg, vr, sg in s.rbuf:
            if t - tt > 0.12: continue
            k = np.hypot(*(pg - g).T) < 1.5 + q['L'] / 2
            for p, v in zip(pg[k], vr[k]):
                u = (p - sg) / max(np.hypot(*(p - sg)), 1); cs = u @ e
                if abs(cs) > 0.6: vs.append(v / cs)
        if len(vs) < 2: return None
        v = float(np.median(vs)); return v * e if abs(v) < 60 else None

    # ------------------------------------------------------------ radar
    def radar(s, t, A, Te, Ts):
        """A: x, y, z (ego), range, az, el, vr, vr over ground, rcs. Returns the object reference per detection (A.4.3)."""
        s._predict(t); ref = np.full(len(A), -1); R2 = Te[:2, :2]; pg = A[:, :2] @ R2.T + Te[:2, 3]; vr = A[:, 7].astype(float); sg = (Te @ Ts[:, 3])[:2]
        s.rbuf = [r for r in s.rbuf if t - r[0] < 0.15] + [(t, pg, vr, sg)]; d = pg - sg; rr = np.hypot(*d.T); U = d / rr[:, None]; best = np.full(len(A), 1e9)
        for i, tr in enumerate(s.tracks):                 # detections on the box whose Doppler fits the track velocity
            if tr.nh.get('lidar', 0) < 2 and tr.born == 'lidar': continue
            y = s.yaw(tr); q = pg - tr.x[:2]; ex = np.abs(q[:, 0] * np.cos(y) + q[:, 1] * np.sin(y)) - tr.dim[0] / 2; ey = np.abs(-q[:, 0] * np.sin(y) + q[:, 1] * np.cos(y)) - tr.dim[1] / 2
            out = np.hypot(np.maximum(ex, 0), np.maximum(ey, 0)); m = out < 0.8 + 0.012 * rr
            if not m.any(): continue
            iv = np.abs(vr - U @ tr.x[2:]); sv = np.sqrt(np.einsum('ij,jk,ik->i', U, tr.P[2:, 2:], U) + 0.3**2); m &= iv < 3 * sv; cost = out + iv
            k = m & (cost < best); best[k] = cost[k]; ref[k] = i
        for i in np.unique(ref[ref >= 0]):
            tr = s.tracks[i]; keepalive = (dict(tr.last), tr.exist, tr.nh.get('radar', 0)); k = ref == i; u = U[k].mean(0); u /= np.hypot(*u); v = float(np.median(vr[k])); lost = t - tr.last.get('lidar', -9) > 0.3
            if lost:
                Hm = np.zeros((3, 4)); Hm[0, 0] = Hm[1, 1] = 1; Hm[2, 2:] = u; near = pg[k][np.argmin(rr[k])]; y = s.yaw(tr); e = np.array([np.cos(y), np.sin(y)])
                z = near + u * abs(u @ e) * tr.dim[0] / 2; tr.update(np.r_[z, v], Hm @ tr.x, Hm, np.diag([1.2**2, 1.2**2, 0.35**2]), 'radar')
                s._heading(tr)
            else:
                Hm = np.zeros((1, 4)); Hm[0, 2:] = u; tr.update(np.array([v]), Hm @ tr.x, Hm, np.array([[0.35**2]]), 'radar')
            if abs(v) < 1 and tr.speed < 2: tr.last, tr.exist = keepalive[0], keepalive[1]
            tr.nrm = getattr(tr, 'nrm', 0) + (abs(v) > 1); tr.nrs = getattr(tr, 'nrs', 0) + (abs(v) <= 0.5)
        ids = [int(s.tracks[i].id) if i >= 0 else None for i in ref]
        # radar-only birth: compact group of clearly moving detections that no track explains
        m = np.where((ref < 0) & (np.abs(vr) > 4) & (rr > 30) & (A[:, 8] > -8))[0]
        if len(m) > 2:
            D = (np.hypot(pg[m, None, 0] - pg[None, m, 0], pg[m, None, 1] - pg[None, m, 1]) < 2.5) & (np.abs(vr[m, None] - vr[None, m]) < 1.0); n, lab = connected_components(D); e = Te[:2, 0] / np.hypot(*Te[:2, 0])
            for g in range(n):
                k = m[lab == g]
                if len(k) < 3: continue
                p = pg[k].mean(0); u = U[k].mean(0); cs = u @ e
                if abs(cs) < 0.7 or any(np.hypot(*(tr.x[:2] - p)) < 5 + tr.dim[0] / 2 for tr in s.tracks): continue
                v = np.median(vr[k]) / cs; P = np.diag([1.5**2, 1.5**2, 0, 0.]); P[2:, 2:] = R2 @ np.diag([3.0**2, 1.5**2]) @ R2.T
                if abs(v) > 60: continue
                tr = Track(t, p + u * 2, 'radar', cls='veh', v=v * e, P=P); tr.yaw_meas = tr.yaw_f = float(np.arctan2(e[1], e[0]) + (np.pi if v < 0 else 0)); s.tracks.append(tr)
        return ids

    # ------------------------------------------------------------ camera
    def camera(s, t, dets, Te, name):
        s._predict(t); ref = [None] * len(dets)
        if not dets: return ref
        cam = s.rig[name]; Ti = np.linalg.inv(Te); B = np.array([d['_bbox_px'] for d in dets]); I = np.zeros((len(s.tracks), len(dets)))
        for i, tr in enumerate(s.tracks):
            uv = s.project(tr, Ti, cam)
            if uv is None: continue
            iw = np.minimum(B[:, 2], uv[2]) - np.maximum(B[:, 0], uv[0]); ih = np.minimum(B[:, 3], uv[3]) - np.maximum(B[:, 1], uv[1]); a = np.maximum(iw, 0) * np.maximum(ih, 0)
            I[i] = a / ((B[:, 2] - B[:, 0]) * (B[:, 3] - B[:, 1]) + (uv[2] - uv[0]) * (uv[3] - uv[1]) - a)
            isp = np.array([d['Detection classification type'] in ('PMOCT_Pedestrian', 'PMOCT_Bicycle') for d in dets])
            I[i, isp != (tr.kind == 'ped')] *= 0.5 if not tr.confirmed else 0.3
        for i, j in zip(*linear_sum_assignment(-I)):
            if I[i, j] < (0.25 if s.tracks[i].speed > 3 else 0.35): continue
            tr = s.tracks[i]; ref[j] = int(tr.id); d = dets[j]; tr.nh['camera'] = tr.nh.get('camera', 0) + 1; tr.last['camera'] = t; tr.upd_cycle.add('camera'); tr.hits += 1; tr.exist = min(0.999, tr.exist + (1 - tr.exist) * 0.3)
            k = d['Detection classification type']; tr.cls[k] = tr.cls.get(k, 0) + d['Detection classification type – confidence'] / 100
        return ref

    def project(s, tr, Ti, cam):
        p, y = s._box(tr, Ti); l, w, h = tr.dim; zb = getattr(tr, 'zb', 0.0); cs, sn = np.cos(y), np.sin(y)
        X = np.array([[p[0] + cs * a * l / 2 - sn * b * w / 2, p[1] + sn * a * l / 2 + cs * b * w / 2, zb + k * h] for a in (1, -1) for b in (1, -1) for k in (0, 1)])
        q = (X - cam['t']) @ cam['R']
        if (q[:, 2] < 0.5).any(): return None
        uv = q[:, :2] / q[:, 2:] * [cam['K'][0, 0], cam['K'][1, 1]] + cam['K'][:2, 2]; u0, v0 = np.maximum(uv.min(0), 0); u1, v1 = np.minimum(uv.max(0), [cam['w'], cam['h']])
        return None if u1 - u0 < 3 or v1 - v0 < 3 else (u0, v0, u1, v1)

    # ------------------------------------------------------------ management (once per LiDAR frame, 10 Hz)
    def manage(s, t, Te):
        keep = []; Ti = np.linalg.inv(Te)
        for tr in s.tracks:
            p = Ti[:2, :2] @ tr.x[:2] + Ti[:2, 3]; rng = np.hypot(*p); tr.rng = float(rng); age = t - tr.t0; since = t - max(tr.last.values()); nl, nr, nc = (tr.nh.get(k, 0) for k in ('lidar', 'radar', 'camera'))
            if 'lidar' not in tr.upd_cycle and rng < 60: tr.exist *= 0.88
            if not tr.confirmed:
                if tr.born == 'lidar' and nl >= 3 and nl + nr + nc >= 5 and (tr.kind == 'veh' or nc >= 2): tr.confirmed = True
                if tr.born == 'radar' and age >= 0.5 and nr >= 7 and tr.speed > 3: tr.confirmed = True
            sv = np.sqrt(max(np.trace(tr.P[2:, 2:]) / 2, 1e-6)); mv = tr.speed > (0.8 if tr.kind == 'ped' else 1.5) and tr.speed > 2.5 * sv
            if not hasattr(tr, 'x0'): tr.x0 = tr.x[:2].copy()
            net = np.hypot(*(tr.x[:2] - tr.x0)); mv = mv and net > min(2.5, 0.5 * tr.speed * max(age, 0.1)) and (net > 1.5 or tr.kind == 'ped')      # it has really travelled
            if tr.kind == 'veh': mv = mv and getattr(tr, 'nrm', 0) >= 3 and getattr(tr, 'nrm', 0) > 1.5 * getattr(tr, 'nrs', 0)
            else: mv = mv and nc >= 2
            tr.mv_cnt = min(getattr(tr, 'mv_cnt', 0) + 1, 20) if mv else max(getattr(tr, 'mv_cnt', 0) - 1, 0)
            if tr.speed > 2.0 and age > 0.8 and s.moving(tr, t): tr.moved = True
            if tr.kind == 'ped' and tr.speed > 3.5 and age > 0.8 and nc < 2: tr.kind = 'veh'; tr.dim = [4.0, 1.8, tr.dim[2]]
            tr.ms = 'MS_New' if tr.hits <= 1 else 'MS_Measured' if tr.upd_cycle & {'lidar'} or len(tr.upd_cycle) > 1 else 'MS_PartlyMeasured' if tr.upd_cycle else 'MS_Predicted'
            geo = max(tr.last.get('lidar', -9e9), tr.last.get('radar', -9e9))      # camera alone does not hold a position
            rmax = 0.8 if rng < 60 and tr.born == 'lidar' else 9.0      # close to the truck LiDAR must see the object again soon
            if t - geo > (0.7 if tr.confirmed else 0.25) or t - tr.last.get('lidar', tr.t0) > rmax or tr.exist < 0.08 or np.trace(tr.P[:2, :2]) > 30 or p[0] > 150 or p[0] < -80 or abs(p[1]) > 58 or tr.speed > 70: continue
            keep.append(tr)
        keep.sort(key=lambda tr: (-tr.confirmed, -min(tr.nh.get('lidar', 0), 30) - 2 * min(tr.nh.get('camera', 0), 20), -tr.hits)); out = []
        rect = lambda tr, sc=1.0: ((float(tr.x[0] - s.tracks0[0]), float(tr.x[1] - s.tracks0[1])), (float(tr.dim[0] * sc), float(tr.dim[1] * sc)), float(np.degrees(s.yaw(tr)))); s.tracks0 = Te[:2, 3]
        def over(o, tr):
            if np.hypot(*(o.x[:2] - tr.x[:2])) > (o.dim[0] + tr.dim[0]) / 2 + 1: return False
            q = cv2.rotatedRectangleIntersection(rect(o), rect(tr))[1]; return q is not None and len(q) > 2 and cv2.contourArea(cv2.convexHull(q)) > 0.3 * min(o.dim[0] * o.dim[1], tr.dim[0] * tr.dim[1])
        for tr in keep:
            if any(o.kind == tr.kind and (np.hypot(*(o.x[:2] - tr.x[:2])) < (0.6 if tr.kind == 'ped' else 1.8) or tr.kind == 'veh' and over(o, tr)) for o in out): continue
            out.append(tr)
        s.tracks = out

    def moving(s, tr, t): return getattr(tr, 'mv_cnt', 0) >= 4

    def reportable(s, tr, t):
        nl, nr, nc = (tr.nh.get(k, 0) for k in ('lidar', 'radar', 'camera')); age = max(t - tr.t0, 0.1); fresh = t - tr.last.get('lidar', -9) < 0.35
        if getattr(tr, 'rng', 0) < 60: ok = fresh and nl >= 5 and (nl > 5 * age or nc > 4)      # close by: LiDAR sees it in most frames
        else: ok = fresh and nl >= 4 or nr >= 8
        if s.moving(tr, t): return ok and (tr.speed > 6 or nc >= 2 or nr >= 12 and getattr(tr, 'rng', 0) < 60)
        # standing objects need the camera to confirm them
        return nc >= 4 and sum(tr.cls.values()) >= 2.0 and nl >= 4 and nc >= 0.25 * nl and t - tr.last.get('lidar', -9) < 0.35


def load(cache, name, B):
    Z = np.load(f'{cache}/pts_{name[-8:]}.npz'); Y = json.load(open(f'{cache}/yolo_{name[-8:]}.json')); D = B.data[B.scenes[name]['token']]; ev = []; Z = {k: Z[k] for k in Z.files}
    for i, t in enumerate(Z['lt']): ev.append((float(t), 'LIDAR', i, None))
    for ch in c.RADARS:
        for i, d in enumerate(D[ch]): ev.append((d['timestamp'] * 1e-6, ch, i, d))
    for ch in c.CAMS:
        for d in D[ch]: ev.append((d['timestamp'] * 1e-6, ch, cdi(d, Y[d['token']]), d))
    ev.sort(key=lambda e: e[0]); return Z, ev


def cdi(d, boxes):
    """YOLO boxes -> ISO 23150 CDI entities (bearing about the camera in the ego frame, flat-ground range)."""
    K = np.array(d['calib']['camera_intrinsic']); M = d['calib']['M']; R, t = M[:3, :3], M[:3, 3]; ray = lambda u, v: R @ np.array([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], 1.0]); out = []
    for i, (cls, cf, u0, v0, u1, v1) in enumerate(boxes):
        uc = (u0 + u1) / 2; rc = ray(uc, (v0 + v1) / 2); rb = ray(uc, v1); r = None
        if rb[2] < -1e-3: r = float(-t[2] / rb[2] * np.hypot(rb[0], rb[1])); r = None if r > 120 else r
        el = lambda q: float(np.arctan2(q[2], np.hypot(q[0], q[1]))); az = lambda q: float(np.arctan2(q[1], q[0]))
        out.append({'Detection ID': i, 'Existence probability – detection level': round(cf * 100, 1), 'Position {radial distance, azimuth, elevation}': [None if r is None else round(r, 2), round(az(rc), 5), round(el(rc), 5)],
                    'Position {radial distance, azimuth, elevation} – error': [None if r is None else round(0.12 * r + 0.8, 2), 0.006, 0.006],
                    'Extent {azimuth, elevation}': [round(abs((az(ray(u0, v0)) - az(ray(u1, v0)) + np.pi) % (2 * np.pi) - np.pi), 5), round(abs(el(ray(uc, v0)) - el(rb)), 5)],
                    'Detection classification type': cls, 'Detection classification type – confidence': round(cf * 100, 1), '_bbox_px': [u0, v0, u1, v1]})
    return out


def run_scene(B, cache, si, k0):
    name = c.SEQ[si][0]; Z, ev = load(cache, name, B); rig = {}
    for ch in c.CAMS:
        cb = next(e[3]['calib'] for e in ev if e[1] == ch); rig[ch] = dict(K=np.array(cb['camera_intrinsic']), R=cb['M'][:3, :3], t=cb['M'][:3, 3], w=1980, h=943)
    F = HFusion(rig); t0 = ev[0][0]; T0 = np.ceil(t0 / CYC) * CYC; org = B.pose(T0)[:3, 3]
    def pose(t): M = B.pose(t).copy(); M[:3, 3] -= org; return M
    msgs = []; arr = []; ei = 0; tl = T0; last = {'cams': {}, 'radar': {}, 'lidar': -1}
    for k in range(NCYC):
        tick = T0 + (k + 1) * CYC                          # everything measured up to the tick is used
        while ei < len(ev) and ev[ei][0] <= tick:
            t, ch, a, d = ev[ei]; ei += 1; Te = pose(t)
            if ch == 'LIDAR':
                O = Z['op'][Z['oo'][a]:Z['oo'][a + 1]].astype(float) / 100; F.lidar(t, O[:, :3], O[:, 3], Te); F.manage(t, Te); last['lidar'] = a; tl = t
                for tr in F.tracks: tr.upd_cycle = set()
            elif ch.startswith('RADAR'):
                A = Z[ch][Z[ch + '_o'][a]:Z[ch + '_o'][a + 1]]; arr.append((ch, a, t, F.radar(t, A, Te, d['calib']['M']))); last['radar'][ch] = a
            else: arr.append((ch, d['token'], t, F.camera(t, a, Te, ch), a)); last['cams'][ch] = d['token']
        Te = pose(tick); sv = [(tr.x.copy(), tr.P.copy(), tr.t, set(tr.upd_cycle)) for tr in F.tracks]; F._predict(tick); m = F.pmoi(tick, k0 + k + 1, Te, tl); by = {tr.id: tr for tr in F.tracks}
        for o in m['objects']: o['Position – object level {x, y, z}'][2] = round(float(getattr(by[o['Object ID']], 'zb', 0.0) + by[o['Object ID']].dim[2] / 2), 2)
        ey = np.arctan2(Te[1, 0], Te[0, 0])
        for o in m['objects']: o['Orientation {yaw, pitch, roll}'][0] = round(float((F.yaw(by[o['Object ID']]) - ey + np.pi) % (2 * np.pi) - np.pi), 4)
        for tr, (x, P, tt, uc) in zip(F.tracks, sv): tr.x, tr.P, tr.t, tr.upd_cycle = x, P, tt, uc
        m['header']['Number of valid serving sensors'] = 13; m.update(_arr=arr, _tick=tick, _Te=B.pose(tick), _scene=si, _last={'cams': dict(last['cams']), 'radar': dict(last['radar']), 'lidar': last['lidar']}, _T0=T0); arr = []; msgs.append(m)
    return msgs


# ---------------------------------------------------------------- evaluation at the 2 Hz keyframes
def gt_at(B, smp, Te, rmax=75.0):
    Ti = np.linalg.inv(Te); G = []
    for a in B.ann[smp['token']]:
        k = a['category']
        if not (k.startswith('vehicle') or k.startswith('human')) or 'ego_trailer' in k or 'train' in k: continue
        p = Ti[:3, :3] @ np.array(a['translation']) + Ti[:3, 3]
        if np.hypot(*p[:2]) > rmax: continue
        R = Ti[:3, :3] @ c.quat_to_R(a['rotation']); G.append(dict(id=a['instance_token'], few=a['num_lidar_pts'] + a['num_radar_pts'] < 5, p=p[:2], z=p[2], yaw=np.arctan2(R[1, 0], R[0, 0]), l=a['size'][1], w=a['size'][0], h=a['size'][2], cat=k, a=a))
    return G


def inbox(p, q, yaw, l, w, m=0.3):
    d = np.asarray(p) - q; return abs(d[0] * np.cos(yaw) + d[1] * np.sin(yaw)) < l / 2 + m and abs(-d[0] * np.sin(yaw) + d[1] * np.cos(yaw)) < w / 2 + m


def evaluate(B, msgs, verbose=False):
    """Match = centre distance < 2 m, or for vehicles one centre inside the other box (a truck and its trailer are two
    ground-truth boxes but one tracked object: the second one is then neither hit nor miss)."""
    res = {}; by = {}
    for m in msgs: by.setdefault(m['_scene'], []).append(m)
    tok2 = {a['token']: a for v in B.ann.values() for a in v}
    for si, ms in by.items():
        S = B.samples[B.scenes[c.SEQ[si][0]]['token']]; ts = {s['token']: s['timestamp'] * 1e-6 for s in S}; tk = np.array([m['_tick'] for m in ms]); r = dict(TP=0, FP=0, FN=0, sw=0, pe=[], ve=[], he=[], mTP=0, mN=0); last = {}
        for s in S:
            t = ts[s['token']]; i = int(np.argmin(np.abs(tk - t)))
            if t - ms[0]['_T0'] < 1.0: continue                         # tracks need about 1 s after the scene cut
            m = ms[i]; dt = tk[i] - t; Te = m['_Te']; G = gt_at(B, s, Te); O = [o for o in m['objects'] if np.hypot(*o['Position – object level {x, y, z}'][:2]) < 77]
            for g in G:
                a, b = tok2.get(g['a']['prev']), tok2.get(g['a']['next']); g['v'] = None
                if a and b and a['sample_token'] in ts and b['sample_token'] in ts: g['v'] = np.linalg.inv(Te)[:2, :2] @ ((np.array(b['translation'][:2]) - a['translation'][:2]) / (ts[b['sample_token']] - ts[a['sample_token']])); g['p'] = g['p'] + g['v'] * dt
            C = np.full((len(G), len(O)), 1e3)
            for gi, g in enumerate(G):
                for oi, o in enumerate(O):
                    p = np.array(o['Position – object level {x, y, z}'][:2]); l, w, _ = o['Bounding box extent {length, width, height}']; y = o['Orientation {yaw, pitch, roll}'][0]; d = np.hypot(*(g['p'] - p))
                    ped = o['Potentially moving object classification type'] in ('PMOCT_Pedestrian', 'PMOCT_Bicycle')
                    if d < 2 or (g['cat'].startswith('vehicle') and not ped and (inbox(p, g['p'], g['yaw'], g['l'], g['w']) or inbox(g['p'], p, y, l, w))): C[gi, oi] = d
            mt0 = [(i, j) for i, j in zip(*linear_sum_assignment(np.minimum(C, 900) + 100 * np.array([g['few'] for g in G])[:, None])) if C[i, j] < 1e2]; mt = [(i, j) for i, j in mt0 if not G[i]['few']]; few = [j for i, j in mt0 if G[i]['few']]; gm = {i for i, _ in mt}; om = {j for _, j in mt}
            ign = {gi for gi in range(len(G)) if gi not in gm and (C[gi] < 1e2).any() and G[gi]['cat'] in ('vehicle.trailer', 'vehicle.truck')} | {gi for gi, g in enumerate(G) if g['few']}
            r['TP'] += len(mt); r['FN'] += len(G) - len(mt) - len(ign); r['FP'] += len(O) - len(mt) - len(few); r.setdefault('fp', []).extend((round(t - ms[0]['_T0'], 1), o['Object ID'], o['Potentially moving object classification type'][6:], np.round(o['Position – object level {x, y, z}'][:2], 0).tolist(), o['Movement status'][3:], np.round(o['Velocity {x, y, z} – object level'][:2], 0).tolist(), [round(float(q), 1) for q in o['Bounding box extent {length, width, height}']]) for j, o in enumerate(O) if j not in om and j not in few)
            for i, g in enumerate(G):
                if g['v'] is not None and np.hypot(*g['v']) > 1 and i not in ign: r['mN'] += 1; r['mTP'] += i in gm
            for i, j in mt:
                g, o = G[i], O[j]; r['pe'].append(C[i, j]) if g['l'] < 6 else None
                if g['v'] is not None:
                    r['ve'].append(np.hypot(*(np.array(o['Velocity {x, y, z} – object level'][:2]) - g['v'])))
                    if np.hypot(*g['v']) > 2: r['he'].append(abs(np.degrees((o['Orientation {yaw, pitch, roll}'][0] - g['yaw'] + np.pi) % (2 * np.pi) - np.pi)))
                r['sw'] += last.get(g['id'], o['Object ID']) != o['Object ID']; last[g['id']] = o['Object ID']
            r.setdefault('fn', []).extend((round(t - ms[0]['_T0'], 1), g['cat'][8:], np.round(g['p'], 0).tolist(), g['a']['num_lidar_pts'], g['a']['num_radar_pts'], None if g['v'] is None else round(float(np.hypot(*g['v'])))) for i, g in enumerate(G) if i not in gm | ign)
        res[si] = r
    if verbose: pickle.dump({c.SEQ[si][1]: (r['fp'], r['fn']) for si, r in res.items()}, open('/tmp/fpfn.pkl', 'wb'))
    def summ(rs):
        A = lambda k: sum(r[k] for r in rs); E = lambda k: float(np.mean(sum((r[k] for r in rs), []) or [np.nan])); n = A('TP') + A('FN')
        return dict(TP=A('TP'), FP=A('FP'), FN=A('FN'), recall=round(A('TP') / max(n, 1), 3), precision=round(A('TP') / max(A('TP') + A('FP'), 1), 3), moving_recall=round(A('mTP') / max(A('mN'), 1), 3), moving_GT=A('mN'), ID_switches=A('sw'),
                    pos_err_mean_m=round(E('pe'), 3), vel_err_mean_mps=round(E('ve'), 3), heading_err_mean_deg=round(E('he'), 2))
    return {'all': summ(list(res.values())), **{c.SEQ[si][1]: summ([r]) for si, r in res.items()}}


def _job(cache, si, k0):
    cv2.setNumThreads(1); t = time.time(); Track._next = 1; m = run_scene(c.Tables(), cache, si, k0); print(c.SEQ[si][1], len(m), 'cycles', round(time.time() - t), 's, objects/cycle %.1f' % np.mean([len(x['objects']) for x in m]), flush=True); return m


if __name__ == '__main__':
    cache, out = sys.argv[1], sys.argv[2]; only = [int(x) for x in sys.argv[3].split(',')] if len(sys.argv) > 3 else list(range(len(c.SEQ))); os.makedirs(out, exist_ok=True); B = c.Tables(); M = []; Track._next = 1
    from multiprocessing import Pool
    with Pool(min(len(only), os.cpu_count())) as pool: parts = pool.starmap(_job, [(cache, si, i * NCYC) for i, si in enumerate(only)], chunksize=1)
    n = 0
    for p in parts:                                        # IDs: 1, 2, 3 .. in order of first report, unique over all scenes
        ids = {}
        for m in p:
            for o in m['objects']:
                if o['Object ID'] not in ids: n += 1; ids[o['Object ID']] = n
        for m in p:
            for o in m['objects']: o['Object ID'] = ids[o['Object ID']]
            for a in m['_arr']: a[3][:] = [ids.get(x) for x in a[3]]
        M += p
    E = evaluate(B, M, verbose='-v' in sys.argv)
    for k, v in E.items(): print(k, v)
    json.dump(E, open(out + '/metrics_ts.json', 'w'), indent=1); pickle.dump(M, open(out + '/pmoi_ts.pkl', 'wb'))
