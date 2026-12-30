"""TruckScenes: data of the "Extrinsic calibration" tab (book Section 3.2, Fig. 3.2), LIDAR_LEFT + CAMERA_LEFT_FRONT.
    TS_ROOT=.. python ts_calib.py features <ts_frames.json.gz> <work dir> [scene positions]   numpy + OpenCV, where the sensor files are
    TS_ROOT=.. python ts_calib.py run      <ts_frames.json.gz> <work dir> <out dir>            needs scikit-learn and the images
Same method and stage pictures as export_calib.py (nuScenes); differences:
  - LIDAR_LEFT has 64 beams (0.17 deg apart around the horizon) and sits 8 cm above the camera: hardly any parallax.
  - Every point is moved to the camera time: ego motion from the poses, moving vehicles with the velocity of their fused track.
    Without this, the 3 merged sweeps (0.2 s) would smear oncoming traffic over 10 m.
  - Search over the full +-2.7 deg range (0.3 deg grid, then steps of 0.1 and 0.03 deg) on up to 5 s of data instead of a neighbour
    search from the previous estimate on 1.8 s: along guard rails the score has several maxima, and the estimate drifted away.
  - A result is applied only if the data determine it: enough image lines and vertical LiDAR line points, and no second maximum of
    similar height more than 0.75 deg away. Highways often fail this check; keeping the old extrinsics is then the right answer.
  - Every scene starts again at "no error". The injected error is applied to each frame with its value at that time."""
import os, sys, json, gzip, numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ts_common as c

LID, CAM = 'LIDAR_LEFT', 'CAMERA_LEFT_FRONT'
EL = np.r_[-24.96, -18.95, -13.99, -13.03, -12.06, -11.09, -9.94, -9.12, -8.12, -7.12, np.linspace(-6.12, 1.97, 49), 2.98, 5.0, 8.0, 10.97, 14.82]   # beams [deg]
FOV = 70.0                      # range image: front +-70 deg in the ego frame, 0.2 deg columns = 1 firing
EVERY = 2                       # one calibration frame every 2 sweeps (5 Hz)
AZ_RES = 0.2; COLS = int(2 * FOV / AZ_RES)


def sweep(B, d, tc, tracks):
    """LIDAR_LEFT sweep -> points in the ego frame at camera time tc, beam, column, range (front sector only)."""
    p = c.read_pcd(d['filename']); S = c.xyz(p); r = np.linalg.norm(S, axis=1); M = d['calib']['M']
    ring = np.abs(np.degrees(np.arcsin(np.clip(S[:, 2] / r, -1, 1)))[:, None] - EL).argmin(1)
    yaw0 = np.degrees(np.arctan2(M[1, 0], M[0, 0])); az = (np.degrees(np.arctan2(S[:, 1], S[:, 0])) + yaw0 + 180) % 360 - 180      # ego azimuth
    k = (np.abs(az) < FOV - 0.2) & (r > 1); S, r, ring, az = S[k], r[k], ring[k], az[k]; ts = p['timestamp'].astype(np.int64)[k] * 1e-6
    P = S @ M[:3, :3].T + M[:3, 3]; out = np.empty_like(P); Ti = np.linalg.inv(B.pose(tc)); g = np.linspace(ts.min(), ts.max() + 1e-4, 17); b = np.clip(np.digitize(ts, g) - 1, 0, 15)
    for i in range(16):
        q = b == i
        if q.any(): G = Ti @ B.pose((g[i] + g[i + 1]) / 2); out[q] = P[q] @ G[:3, :3].T + G[:3, 3]
    # moving objects: from their position at the point's time stamp to that at the camera time
    dt = tc - ts; moved = np.zeros(len(out), bool)
    for x, y, yaw, l, w, vx, vy in tracks:
        px, py = out[:, 0] - (x - vx * dt), out[:, 1] - (y - vy * dt); u = px * np.cos(yaw) + py * np.sin(yaw); v = -px * np.sin(yaw) + py * np.cos(yaw)
        q = (np.abs(u) < l / 2 + 0.6) & (np.abs(v) < w / 2 + 0.4) & ~moved; out[q, 0] += vx * dt[q]; out[q, 1] += vy * dt[q]; moved |= q
    return out, ring, np.clip(((FOV - az) / AZ_RES).astype(int), 0, COLS - 1), r, moved


def jumps(ring, col, r, jump=0.6, rel=0.08):
    """Foreground side of range jumps along a beam (vertical lines) and across beams (horizontal lines), as in calib_lines.py."""
    R = np.zeros((64, COLS), np.float32); I = -np.ones((64, COLS), int); o = np.argsort(-r); R[ring[o], col[o]] = r[o]; I[ring[o], col[o]] = o
    # single empty columns (a firing that fell into the neighbour column) are bridged along the beam
    hole = (R == 0) & (np.roll(R, 1, 1) > 0) & (np.roll(R, -1, 1) > 0); hole[:, [0, -1]] = False; R[hole] = np.minimum(np.roll(R, 1, 1), np.roll(R, -1, 1))[hole]
    ok = R > 1; V = np.zeros_like(ok); H = np.zeros_like(ok)
    edge = lambda b, vb: ok & vb & (b - R > np.maximum(jump, rel * R))
    for s in (1, -1):
        vn = np.roll(ok, s, 1); vn[:, 0 if s == 1 else -1] = False; V |= edge(np.roll(R, s, 1), vn)
        vn = np.roll(ok, s, 0); vn[0 if s == 1 else -1] = False; H |= edge(np.roll(R, s, 0), vn)
    H &= ~V; return I[V & (I >= 0)], I[H & (I >= 0)], R, V, H


def features(P, work, todo):
    B = c.Tables(); by = {m['k']: m for m in P['cycles']}
    for pos in todo:
        fn = f'{work}/feat_{pos}.npz'
        if os.path.exists(fn): continue
        D = B.data[B.scenes[P['scenes'][pos][0]]['token']]; L, C = D[LID], D[CAM]; tcs = np.array([d['timestamp'] for d in C]); res = {}; meta = []
        for k in range(2, len(L), EVERY):
            cd = C[int(np.abs(tcs - L[k]['timestamp']).argmin())]; tc = cd['timestamp'] * 1e-6; dt = tc - L[k]['timestamp'] * 1e-6
            if abs(dt) > 0.03: continue
            n = int(np.clip(round((tc - P['t0'][pos]) / c.CYC), 1, 400)); tick = P['t0'][pos] + n * c.CYC; G = np.linalg.inv(B.pose(tc)) @ B.pose(tick); dy = np.arctan2(G[1, 0], G[0, 0]); tr = []
            for o in by[pos * 400 + n]['obj']:
                if np.hypot(o[7], o[8]) < 1: continue
                v = G[:2, :2] @ o[7:9]; x = G[:2, :2] @ o[2:4] + G[:2, 3] + v * (tc - tick); tr.append((*x, o[4] + dy, o[5], o[6], *v))
            V, H, sw = [], [], []
            for j in (k, k - 1, k - 2):
                q, ring, col, r, mv = sweep(B, L[j], tc, tr); vi, hi, R, Vm, Hm = jumps(ring, col, r); V.append(np.c_[q[vi], np.full(len(vi), k - j), mv[vi]]); H.append(np.c_[q[hi], np.full(len(hi), k - j), mv[hi]])
                m = (q[:, 0] > -5) & (q[:, 0] < 60) & (np.abs(q[:, 1]) < 18) & (q[:, 2] < 6); b = np.unique((q[m] * [10, 10, 5]).round().astype(np.int16), axis=0); sw.append(np.c_[b, np.full(len(b), k - j)])
                if j == k: res[f'{len(meta)}_R'] = np.round(np.clip(R, 0, 300) * 100).astype(np.uint16); res[f'{len(meta)}_m'] = Vm.astype(np.uint8) + 2 * Hm; n0 = len(q)
            a = len(meta); res[f'{a}_V'] = np.vstack(V).astype(np.float32); res[f'{a}_H'] = np.vstack(H).astype(np.float32); res[f'{a}_s'] = np.vstack(sw).astype(np.int16)
            meta.append(dict(k=k, tl=L[k]['timestamp'] * 1e-6 - P['t0'][pos], tc=tc - P['t0'][pos], img=cd['filename'], n=n0, tracks=len(tr)))
        np.savez_compressed(fn + '.tmp.npz', meta=json.dumps(meta), **res); os.replace(fn + '.tmp.npz', fn); print(pos, len(meta), 'frames', os.path.getsize(fn) // 1000000, 'MB', flush=True)


# ------------------------------------------------------------------ calibration (scikit-learn, images)
CW, CH = 800, 450; IW, IH = 1980, 943; OY = 48; SC = CW / IW          # atlas cell; the image is drawn below the title bar
WMIN, WMAX, STEP, INJ_AT = 9, 25, 3, 50                                 # frames (5 Hz): window from 1.8 s up to 5 s, one update every 0.6 s, injected step at 10 s
MIN_SEG, MIN_V, UNIQUE, NPT = 120, 50, 0.93, 250                       # image lines, vertical points per frame, second maximum / maximum, points per frame and direction
BG = (24, 20, 16); WHITE, DIM = (235, 235, 235), (150, 150, 150); RED, GREEN, AMBER, CYAN = (76, 73, 242), (60, 200, 20), (18, 127, 199), (200, 200, 0)
AXC = {'roll': (90, 90, 245), 'pitch': (90, 200, 90), 'yaw': (245, 160, 60)}; FONT = cv2.FONT_HERSHEY_SIMPLEX
STAGES = [('L1', 'Point cloud', 'lidar', 'Point clouds', "Current LIDAR_LEFT sweep (64 beams) at camera time, bird's-eye view, colour = height."),
          ('L2', 'Local mapping', 'lidar', 'Local mapping', 'Current + 2 previous sweeps, corrected for the ego motion (poses, stand-in for NDT) and for moving vehicles (velocity of their fused track).'),
          ('L3', 'Feature extraction', 'lidar', 'Feature extraction', 'Range image of the current sweep (front +-70 deg): range jumps along a beam give vertical-line points (green), across beams horizontal-line points (red).'),
          ('L4', 'Filtration', 'lidar', 'Filtration', 'Kept: points above ground and within 60 m whose 0.6 m neighbourhood forms a vertical (green) or horizontal (red) line.'),
          ('C1', 'Image', 'camera', 'Image', 'CAMERA_LEFT_FRONT image nearest to the LiDAR sweep.'),
          ('C2', 'Preprocessing', 'camera', 'Preprocessing', 'Grayscale and 3x3 Gaussian blur.'),
          ('C3', 'Line extraction', 'camera', 'Line extraction', 'LSD line segments: all (grey), >= 8 px (amber, book threshold).'),
          ('C4', 'Filtration', 'camera', 'Filtration', 'Segments >= 20 px kept; score map = distance transform, width 4 px, local line density removed.'),
          ('O1', 'Score map + start estimate', 'optimization', 'Adaptive optimization', 'Score map over the image with the line points projected with the previous estimate (start of this update).'),
          ('O2', 'Adaptive optimization', 'optimization', 'Adaptive optimization', 'Eq. 3.1 score of the whole window over the search range: roll-pitch map at the best yaw, and yaw curve (best roll and pitch for each yaw). A clear single peak = the data determine the extrinsics.'),
          ('E1', 'Calibrated extrinsics', 'output', 'Calibrated extrinsics', 'Line points projected with the current estimate: they should sit on the image lines.'),
          ('E2', 'Calibration history', 'output', 'Calibrated extrinsics', 'Injected mounting error (dark) and estimated error (bright) for roll, pitch, yaw since the start of the scene.')]
DIAGRAM = [{'title': 'LiDAR branch', 'stages': ['L1', 'L2', 'L3', 'L4']}, {'title': 'Camera branch', 'stages': ['C1', 'C2', 'C3', 'C4']},
           {'title': 'Adaptive optimization', 'stages': ['O1', 'O2']}, {'title': 'Calibrated extrinsics', 'stages': ['E1', 'E2']}]
rect = lambda key: [([s[0] for s in STAGES].index(key) % 4) * CW, ([s[0] for s in STAGES].index(key) // 4) * CH, CW, CH]


def line_filter(P, vertical, rad=0.6, kmin=6, ground=0.3):
    """Points whose neighbourhood is a line of the wanted direction. Replaces the cluster shape filter of calib_lines.py: with 64
    beams and 3 sweeps, guard rails, posts and hedges join into one big cluster that fits neither shape."""
    from scipy.spatial import cKDTree
    P = P[P[:, 2] > ground]; keep = np.zeros(len(P), bool)
    if len(P) < kmin: return P[:0]
    for i, n in enumerate(cKDTree(P).query_ball_point(P, rad)):
        if len(n) < kmin: continue
        Q = P[n]; w, U = np.linalg.eigh(np.cov(Q.T))
        if w[2] <= 0 or w[1] > 0.0625 * w[2]: continue             # width/length of the neighbourhood <= 0.25
        d = abs(U[2, 2]); keep[i] = (d > 0.94 if vertical else d < 0.25) and np.ptp(Q @ U[:, 2]) > 0.8 * rad
    return P[keep]


def txt(im, s, org, sc=0.55, col=WHITE):
    for dx, dy in ((1, 1), (-1, 1), (1, -1), (-1, -1)): cv2.putText(im, s, (org[0] + dx, org[1] + dy), FONT, sc, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.putText(im, s, org, FONT, sc, col, 1, cv2.LINE_AA)


def title(im, key, sub=''):
    cv2.rectangle(im, (0, 0), (CW, 30), (0, 0, 0), -1); txt(im, f'{key}  ' + [s[1] for s in STAGES if s[0] == key][0], (10, 21), 0.68)
    if sub: txt(im, sub, (CW - cv2.getTextSize(sub, FONT, 0.55, 1)[0][0] - 10, 21), 0.55, DIM)


def picture(img, gain=1.0):
    im = np.full((CH, CW, 3), BG, np.uint8); p = cv2.resize(img, (CW, int(IH * SC)), interpolation=cv2.INTER_AREA); p = cv2.cvtColor(p, cv2.COLOR_GRAY2BGR) if p.ndim == 2 else p
    im[OY:OY + len(p)] = (p * gain).astype(np.uint8); return im


SB = CW / 65.0; bev_uv = lambda P: np.c_[(P[:, 0] + 5) * SB, CH / 2 + 12 - P[:, 1] * SB].astype(int)


def bev(rig):
    im = np.full((CH, CW, 3), BG, np.uint8)
    for x in range(0, 61, 10): u = int((x + 5) * SB); cv2.line(im, (u, 30), (u, CH), (45, 45, 45), 1); txt(im, f'{x} m', (u + 3, CH - 8), 0.42, DIM)
    o = rig['T_s2e'][:3, 3]; a0 = np.arctan2(rig['T_s2e'][1, 2], rig['T_s2e'][0, 2]); h = np.arctan(IW / 2 / rig['calib']['camera_intrinsic'][0][0]); q = lambda x, y: tuple(int(v) for v in bev_uv(np.array([[x, y]]))[0])
    for a in (a0 - h, a0 + h): cv2.line(im, q(o[0], o[1]), q(o[0] + 90 * np.cos(a), o[1] + 90 * np.sin(a)), (70, 70, 70), 1, cv2.LINE_AA)
    cv2.rectangle(im, q(-5, 1.25), q(5.6, -1.25), (200, 200, 200), 1); return im


def dots(im, uv, col, r=1):
    uv = uv[(uv[:, 0] >= 0) & (uv[:, 0] < CW) & (uv[:, 1] >= 31) & (uv[:, 1] < CH)]
    if r <= 1: im[uv[:, 1], uv[:, 0]] = col
    else:
        for u, v in uv: cv2.circle(im, (int(u), int(v)), r, col, -1, cv2.LINE_AA)


def axes(im, r, xl, yl, xt, yt, yticks):
    x0, y0, w, h = r; cv2.rectangle(im, (x0, y0), (x0 + w, y0 + h), (70, 70, 70), 1)
    for v in yticks: y = int(y0 + h - (v - yl[0]) / (yl[1] - yl[0]) * h); cv2.line(im, (x0, y), (x0 + w, y), (45, 45, 45), 1); txt(im, f'{v:g}', (x0 - 56, y + 5), 0.45, DIM)
    txt(im, xt, (x0 + w - 9 * len(xt), y0 + h + 22), 0.48, DIM); txt(im, yt, (x0, y0 - 8), 0.48, DIM)
    return lambda xs, ys: np.c_[x0 + (np.asarray(xs, float) - xl[0]) / (xl[1] - xl[0]) * w, y0 + h - (np.clip(np.asarray(ys, float), *yl) - yl[0]) / (yl[1] - yl[0]) * h].astype(np.int32)


# ---- score: Eq. 3.1 over the window, V and H points pooled over all frames (a frame with 3 points must not count like one with 300)
GR = np.arange(-2.7, 2.71, 0.3); NG = len(GR); GX = np.zeros((NG ** 3, 6)); GX[:, 3:] = np.radians(np.stack(np.meshgrid(GR, GR, GR, indexing='ij'), -1).reshape(-1, 3)); GD = np.degrees(GX[:, 3:]); W4 = 4.0


def frame_scores(cl, f, X):
    """Summed map values of the V and H points of one frame for the corrections X -> (2, len(X))."""
    out = np.zeros((2, len(X)), np.float32); e = np.zeros((0, 3))
    for j, q in enumerate('VH'):
        if len(f['d' + q]): h = dict(cam=f['cam'], G=f['G'], V=f['dV'] if j == 0 else e, H=f['dH'] if j else e); out[j] = np.concatenate([cl.score_batch([h], X[a:a + 1500], W4) for a in range(0, len(X), 1500)]) / (cl.ALPHA if j else 1 - cl.ALPHA) * len(f['d' + q])
    return out


def pooled(cl, win, S):
    nv, nh = (max(sum(len(f[q]) for f in win), 1) for q in ('dV', 'dH')); return (1 - cl.ALPHA) * sum(q[0] for q in S) / nv + cl.ALPHA * sum(q[1] for q in S) / nh


def optimise(cl, win):
    """Global coarse grid, then local steps. Returns correction, score, grid scores, second maximum / maximum, number of fine steps."""
    S = pooled(cl, win, [f['grid'] for f in win]); j = int(S.argmax()); x = GX[j].copy(); far = np.abs(GD - GD[j]).max(1) > 0.75; ratio = float(S[far].max() / max(S[j], 1e-9)); best = float(S[j]); n = 0; NB = np.array([(a, b, d) for a in (-1, 0, 1) for b in (-1, 0, 1) for d in (-1, 0, 1) if a or b or d], float)
    for st in np.radians((0.1, 0.03)):
        for _ in range(12):
            C = np.zeros((26, 6)); C[:, 3:] = x[3:] + NB * st; q = pooled(cl, win, [frame_scores(cl, f, C) for f in win]); k = int(q.argmax())
            if q[k] <= best + 1e-6: break
            x, best = C[k], float(q[k]); n += 1
    return x, best, S, ratio, n


def atlas(cl, f, x0, x1, xc, S, hist, I):
    A = np.full((3 * CH, 4 * CW, 3), BG, np.uint8); rig = f['cam']
    def put(k, im): x, y = rect(k)[:2]; A[y:y + CH, x:x + CW] = im
    def over(im, g, x, r=3):
        for P, col in ((g['pH'], RED), (g['pV'], GREEN)):
            if len(P): uv, ok = cl.project(P, rig, cl.se3(x)); uv = uv[ok] * SC + [0, OY]; dots(im, uv[(uv[:, 1] < OY + IH * SC) & (uv[:, 1] > OY)].astype(int), col, r)
        return im
    s = f['s'].astype(float) / [10, 10, 5, 1]; cur = s[s[:, 3] == 0]; im = bev(rig); col = cv2.applyColorMap((np.clip((cur[:, 2] + 0.5) / 5, 0, 1) * 255).astype(np.uint8).reshape(-1, 1), cv2.COLORMAP_TURBO).reshape(-1, 3); uv = bev_uv(cur); k = (uv[:, 0] >= 0) & (uv[:, 0] < CW) & (uv[:, 1] > 30) & (uv[:, 1] < CH); im[uv[k, 1], uv[k, 0]] = col[k]
    title(im, 'L1', f"{f['n']} points, front sector, sweep {f['k']}"); put('L1', im)
    im = bev(rig)
    for j, col in ((2, (150, 60, 200)), (1, (200, 160, 0)), (0, (235, 235, 235))): dots(im, bev_uv(s[s[:, 3] == j]), col)
    title(im, 'L2', f"3 sweeps, {f['tracks']} moving tracks compensated"); txt(im, 'white = current, cyan = k-1, magenta = k-2', (10, 52), 0.5, DIM); put('L2', im)
    im = np.full((CH, CW, 3), BG, np.uint8); R = f['R'][::-1].astype(np.float32) / 100; m = f['m'][::-1]; rc = cv2.applyColorMap((np.clip(R / 60, 0, 1) * 255).astype(np.uint8), cv2.COLORMAP_VIRIDIS); rc[R <= 0] = 30; mk = np.full(R.shape + (3,), 60, np.uint8); mk[R <= 0] = 25; mk[m == 2] = RED; mk[m == 1] = GREEN
    im[62:237] = cv2.resize(rc, (CW, 175), interpolation=cv2.INTER_NEAREST); im[270:445] = cv2.resize(mk, (CW, 175), interpolation=cv2.INTER_NEAREST); txt(im, 'range image, 64 beams, front +-70 deg (colour = range 0-60 m)', (10, 52), 0.5); txt(im, f"range jumps: vertical-line {(m == 1).sum()} (green), horizontal-line {(m == 2).sum()} (red)", (10, 260), 0.5)
    title(im, 'L3', f"3 sweeps: {len(f['Vr'])} V + {len(f['Hr'])} H"); put('L3', im)
    im = bev(rig); dots(im, bev_uv(np.vstack([f['Vr'], f['Hr']])[:, :3]), (90, 90, 90)); dots(im, bev_uv(f['H']), RED, 2); dots(im, bev_uv(f['V']), GREEN, 2); title(im, 'L4', f"kept {len(f['V'])} V + {len(f['H'])} H"); txt(im, 'grey = removed, red = horizontal, green = vertical', (10, 52), 0.5, DIM); put('L4', im)
    im = picture(f['img']); title(im, 'C1', f"{CAM}, dt to LiDAR {I['dt']:+.0f} ms"); put('C1', im); im = picture(f['gray']); title(im, 'C2', 'gray + Gaussian 3x3'); put('C2', im)
    im = picture(f['img'], 0.35)
    for sg, col in ((f['all'], (120, 120, 120)), (f['s8'], AMBER)):
        for a in sg * SC + [0, OY, 0, OY]: cv2.line(im, (int(a[0]), int(a[1])), (int(a[2]), int(a[3])), col, 1, cv2.LINE_AA)
    title(im, 'C3', f"LSD {len(f['all'])} segments, {len(f['s8'])} >= 8 px"); put('C3', im); nm = lambda G: (np.clip(G / max(G.max(), 1e-6), 0, 1) * 255).astype(np.uint8); im = picture(nm(f['G'][W4]))
    for a in f['segs'] * SC + [0, OY, 0, OY]: cv2.line(im, (int(a[0]), int(a[1])), (int(a[2]), int(a[3])), CYAN, 1, cv2.LINE_AA)
    title(im, 'C4', f"{len(f['segs'])} segments >= 20 px, map w=4 px"); put('C4', im)
    im = over((picture(f['img']) * 0.4 + picture(nm(f['G'][W4])) * 0.6).astype(np.uint8), f, x0); title(im, 'O1', 'start: residual ' + I['r0']); put('O1', im)
    im = np.full((CH, CW, 3), BG, np.uint8); V = S.reshape(NG, NG, NG); bj = np.unravel_index(V.argmax(), V.shape); lo, hi = np.percentile(V, 5), V.max(); M = V[:, :, bj[2]].T[::-1]        # rows = pitch (up = +), columns = roll
    im[70:370, 70:370] = cv2.applyColorMap(cv2.resize((np.clip((M - lo) / (hi - lo + 1e-9), 0, 1) * 255).astype(np.uint8), (300, 300), interpolation=cv2.INTER_NEAREST), cv2.COLORMAP_VIRIDIS); e = lambda v: float(np.degrees(v)); cx = lambda v: int(70 + (v + 2.85) / 5.7 * 300); cy = lambda v: int(370 - (v + 2.85) / 5.7 * 300)
    for v in (-2, 0, 2): txt(im, f'{v:+d}' if v else '0', (cx(v) - 10, 390), 0.45, DIM); txt(im, f'{v:+d}' if v else '0', (38, cy(v) + 5), 0.45, DIM)
    txt(im, f'roll [deg], at yaw {GR[bj[2]]:+.1f}', (130, 412), 0.48, DIM); txt(im, 'pitch [deg]', (10, 60), 0.48, DIM); cv2.drawMarker(im, (cx(e(x0[3])), cy(e(x0[4]))), WHITE, cv2.MARKER_TILTED_CROSS, 16, 2, cv2.LINE_AA); cv2.circle(im, (cx(e(xc[3])), cy(e(xc[4]))), 9, (80, 80, 255), 2, cv2.LINE_AA)
    Y = V.max((0, 1)); pad = max(np.ptp(Y) * 0.12, 1e-3); yl = (Y.min() - pad, Y.max() + pad); tp = axes(im, (460, 70, 310, 300), (-2.7, 2.7), yl, '', 'score, best roll/pitch', np.round(np.linspace(*yl, 4), 3)); cv2.polylines(im, [tp(GR, Y)], False, CYAN, 2, cv2.LINE_AA)
    for v in (-2, 0, 2): txt(im, f'{v:+d}' if v else '0', (int(tp([v], [0])[0][0]) - 10, 390), 0.45, DIM)
    for v, col in ((e(x0[5]), WHITE), (e(xc[5]), (80, 80, 255))): u = int(tp([v], [0])[0][0]); cv2.line(im, (u, 70), (u, 370), col, 1, cv2.LINE_AA)
    txt(im, 'yaw [deg]', (578, 412), 0.48, DIM)
    txt(im, 'white = start, red = optimum', (70, 437), 0.5); txt(im, f"second maximum: {100 * I['ratio']:.0f} % of the best (needs < {100 * UNIQUE:.0f} %)", (370, 437), 0.5, (80, 220, 80) if I['ratio'] < UNIQUE else (60, 180, 255)); title(im, 'O2', f"window {I['nw'] * 0.2:.1f} s, score {I['s0']:.3f} -> {I['s1']:.3f}"); put('O2', im)
    im = over(picture(f['img'], 0.6), f, x1); e = np.degrees(-x1[3:]); title(im, 'E1', 'residual ' + I['r1']); txt(im, f'estimated mounting error: roll {e[0]:+.2f}  pitch {e[1]:+.2f}  yaw {e[2]:+.2f} deg', (10, 72), 0.55); txt(im, I['why'], (10, 98), 0.55, (80, 220, 80) if I['ok'] else (60, 180, 255)); put('E1', im)
    im = np.full((CH, CW, 3), BG, np.uint8); th = [h[0] for h in hist]; tr = np.degrees([h[1] for h in hist]); es = np.degrees([h[2] for h in hist]); lim = max(2.5, float(np.abs(np.r_[tr.ravel(), es.ravel()]).max()) + 0.3); tp = axes(im, (80, 65, 680, 300), (0, 20), (-lim, lim), 't in scene [s]', 'mounting error [deg]', [v for v in range(-4, 5) if abs(v) < lim])
    for j, (ax, col) in enumerate(AXC.items()): cv2.polylines(im, [tp(th, tr[:, j])], False, tuple(int(v * 0.5) for v in col), 2, cv2.LINE_AA); cv2.polylines(im, [tp(th, es[:, j])], False, col, 3, cv2.LINE_AA); txt(im, ax, (80 + 80 * j, 425), 0.55, col)
    u = int(tp([th[-1]], [0])[0][0]); cv2.line(im, (u, 65), (u, 365), WHITE, 1); txt(im, 'dark = injected, bright = estimated', (380, 425), 0.5, DIM); title(im, 'E2', I['head']); put('E2', im); return A


def run_scene(a):
    """All updates of one scene -> [(entry without number, atlas)] written to <out>/s<pos>_<n>.jpg"""
    P, work, out, pos = a; os.environ.setdefault('NUSC_ROOT', '.'); import calib_lines as cl
    r = P['rig'][CAM]; M = np.eye(4); M[:3, :3] = r['R']; M[:3, 3] = P['cam_pos'][CAM]; rig = dict(calib=dict(camera_intrinsic=r['K']), T_s2e=M); Z = np.load(f'{work}/feat_{pos}.npz'); meta = json.loads(str(Z['meta'])); name, cap = P['scenes'][pos]
    rng = np.random.default_rng(3 + pos); sub = np.random.default_rng(0); truth = np.zeros(6); truth[3:] = np.radians(1.0); est = np.zeros(6); win, hist, U = [], [], []; fmt = lambda e: f'r {e[0]:+.2f} p {e[1]:+.2f} y {e[2]:+.2f} deg'; d3 = lambda v: f'{v[0]:+.3f} / {v[1]:+.3f} / {v[2]:+.3f}'; napp = 0; wait = None
    for i, m in enumerate(meta):
        if i == INJ_AT: truth[3 + rng.integers(3)] += np.radians(0.5) * rng.choice([-1, 1])
        near = lambda Q: Q[(Q[:, 0] > 5.5) & (np.hypot(Q[:, 0], Q[:, 1]) < 60)]; Vr, Hr = near(Z[f'{i}_V']), near(Z[f'{i}_H']); img = cv2.imread(c.ROOT + m['img']); g = cl.preprocess(img); al, s8, sg = cl.image_lines(g)
        f = dict(m, cam=rig, Vr=Vr, Hr=Hr, V=line_filter(Vr[:, :3].astype(float), True), H=line_filter(Hr[:, :3].astype(float), False), img=img, gray=g, all=al, s8=s8, segs=sg, G={W4: cl.line_score_map(img.shape, sg, W4)}, s=Z[f'{i}_s'], R=Z[f'{i}_R'], m=Z[f'{i}_m'])
        for q in 'VH': f['p' + q] = cl.apply(f[q], truth); f['d' + q] = f['p' + q] if len(f[q]) <= NPT else f['p' + q][sub.choice(len(f[q]), NPT, False)]      # the disturbed rig sees the points moved by the mounting error
        f['grid'] = frame_scores(cl, f, GX)
        for q in win: q['img'] = q['gray'] = q['all'] = q['s'] = None                 # only the newest frame is drawn
        win = (win + [f])[-WMAX:]
        if len(win) < WMIN or (i + 1 - WMIN) % STEP: continue
        x0 = est.copy(); xc, best, S, ratio, nf = optimise(cl, win); s0 = float(pooled(cl, win, [frame_scores(cl, q, x0[None]) for q in win])[0]); seg = int(np.median([len(q['segs']) for q in win])); nv = float(np.mean([len(q['dV']) for q in win])); edge = np.abs(np.degrees(xc[3:])).max() > 2.6
        bad = f'only {seg} image lines (needs {MIN_SEG})' if seg < MIN_SEG else f'only {nv:.0f} vertical points per frame (needs {MIN_V})' if nv < MIN_V else f'ambiguous: second maximum {100 * ratio:.0f} % (needs < {100 * UNIQUE:.0f} %)' if ratio >= UNIQUE else 'optimum at the edge of the search range' if edge else ''
        if not bad and napp and np.degrees(np.abs(xc - x0).max()) > 1 and not (wait is not None and np.degrees(np.abs(xc - wait).max()) < 0.5): bad = 'jump > 1 deg: waits for confirmation by the next update'; wait = xc
        else: wait = None if bad or not napp else wait
        ok = not bad; est = xc if ok else x0; napp += ok; conf = cl.confidence(dict(f, V=f['pV'], H=f['pH']), est); e0, e1 = np.degrees(x0[3:] + truth[3:]), np.degrees(est[3:] + truth[3:]); t = max(m['tl'] + 0.039, m['tc'])      # sweep complete 39 ms after its time stamp
        why = 'candidate APPLIED: unique maximum' if ok else 'extrinsics kept. ' + bad
        hist.append((t, truth[3:].copy(), -est[3:].copy())); I = dict(dt=(m['tc'] - m['tl']) * 1000, r0=fmt(e0), r1=fmt(e1), why=why, ok=ok, ratio=ratio, nw=len(win), s0=s0, s1=best, head=f'scene {pos + 1}: {cap}')
        fn = f's{pos}_{len(U):02d}.jpg'; cv2.imwrite(f'{out}/{fn}', atlas(cl, f, x0, est, xc, S, hist, I), [cv2.IMWRITE_JPEG_QUALITY, 72]); K, Tce = cl.K_and_Tce(rig); Tc = Tce @ cl.se3(est); T0 = pos * 20.0;
        rows = [['Input', 'Scene', f'{pos + 1} of 6: {cap}'], ['Input', f'LiDAR sweep ({LID})', f"#{m['k']}  t = {T0 + m['tl']:.3f} s"], ['Input', f'Camera image ({CAM})', f"t = {T0 + m['tc']:.3f} s  (dt {I['dt']:+.0f} ms)"], ['Input', 'Result available at', f't = {T0 + t:.3f} s'],
                ['L1', 'Points in the front sector of the sweep', str(m['n'])], ['L2', 'Moving tracks compensated', str(m['tracks'])], ['L3', 'Range-jump points vertical / horizontal', f'{len(Vr)} / {len(Hr)}'], ['L4', 'Kept line points vertical / horizontal', f"{len(f['V'])} / {len(f['H'])}"],
                ['C1', 'Image size', f'{IW} x {IH} px'], ['C3', 'LSD segments all / >= 8 px', f'{len(al)} / {len(s8)}'], ['C4', 'Segments kept (>= 20 px)', str(len(sg))], ['C4', f'Median over the window (needs {MIN_SEG})', str(seg)], ['O', 'Window', f'{len(win)} frames = {len(win) * 0.2:.1f} s'], ['O', f'Vertical points per frame (needs {MIN_V})', f'{nv:.0f}'], ['O', 'Window score previous estimate -> optimum', f'{s0:.4f} -> {best:.4f}'], ['O', 'Coarse grid / fine steps', f'{NG} x {NG} x {NG} (0.3 deg) / {nf}'],
                ['O', f'Second maximum / maximum (needs < {UNIQUE})', f'{ratio:.3f}'], ['O', 'Decision', 'APPLIED: extrinsics updated' if ok else 'kept. ' + bad], ['O', 'Updates applied in this scene', f'{napp} of {len(U) + 1}'],
                ['E', 'Correction roll / pitch / yaw [deg]', d3(np.degrees(est[3:]))], ['E', 'Estimated mounting error r / p / y [deg]', d3(np.degrees(-est[3:]))], ['E', 'Injected mounting error r / p / y [deg]', d3(np.degrees(truth[3:]))], ['E', 'Residual error r / p / y [deg]', d3(e1)], ['E', 'Confidence (share of points on lines)', f'{conf:.2f}']]
        rows += [['E', f'T_cam<-ego row {q + 1}', '  '.join(f'{v:+.4f}' for v in Tc[q])] for q in range(3)]; U.append(dict(t=round(T0 + t, 4), image=fn, pos=pos, k=m['k'], rows=rows, accepted=ok, est_deg=np.round(np.degrees(-est[3:]), 4).tolist(), truth_deg=np.round(np.degrees(truth[3:]), 4).tolist(), residual_deg=np.round(e1, 4).tolist(), confidence=round(float(conf), 4), segments=seg, reason=bad))
    R = np.abs([u['residual_deg'] for u in U]); print(pos + 1, cap, len(U), 'updates', napp, 'applied, mean |residual| r/p/y', R.mean(0).round(2), 'lines', int(np.median([u['segments'] for u in U])), flush=True); return U


def run(P, work, out):
    from multiprocessing import Pool
    os.makedirs(out, exist_ok=True); n = len(P['scenes'])
    with Pool(int(os.environ.get('JOBS', '2'))) as p: U = sorted((u for r in p.imap_unordered(run_scene, [(P, work, out, i) for i in range(n)]) for u in r), key=lambda u: u['t'])
    cyc = [max((i for i, u in enumerate(U) if u['t'] <= 0.05 * k + 1e-6 and u['pos'] == (k - 1) // 400), default=-1) for k in range(1, 400 * n + 1)]
    A = np.abs([u['residual_deg'] for u in U]); first = {}
    for u in U: first.setdefault(u['pos'], u['t']) if u['accepted'] else None
    post = np.array([u['pos'] in first and u['t'] >= first[u['pos']] for u in U]); a = A[post].mean(0); per = {}
    for i in range(n):
        k = np.array([u['pos'] == i for u in U]); per[i + 1] = dict(first_applied_s=round(first[i] - 20 * i, 1) if i in first else None, applied=sum(u['accepted'] for u in U if u['pos'] == i), updates=int(k.sum()), residual_after=A[k & post].mean(0).round(2).tolist() if (k & post).any() else None)
    json.dump({'format': 'FusionInspector/calib-1', 'scene': 'MAN TruckScenes v1.2-mini, 6 scenes', 'title': 'Online LiDAR-camera extrinsic calibration (book Section 3.2, Fig. 3.2)',
               'method': f'Line-based, targetless: {LID} (3 merged sweeps) vs {CAM}, Eq. 3.1 score, alpha 0.65, window 1.8 to 5 s, rotation search within +-2.7 deg. Applied only if the maximum is unique and there are enough lines. Restarted at every scene. '
                         f'Injected mounting error: 1 deg on roll/pitch/yaw, one 0.5 deg step after 10 s. Mean |residual| r/p/y once a scene has been calibrated: {a[0]:.2f} / {a[1]:.2f} / {a[2]:.2f} deg.', 'per_scene': per,
               'atlas_size': [4 * CW, 3 * CH], 'cell_size': [CW, CH], 'stages': [dict(key=s[0], title=s[1], branch=s[2], block=s[3], tip=s[4], rect=rect(s[0])) for s in STAGES], 'diagram': DIAGRAM, 'default_stage': 'E1', 'first_cycle': 1, 'cycle_update': cyc, 'updates': U}, open(out + '/calib_data.json', 'w'), indent=1)
    print(len(U), 'updates', json.dumps(per), a.round(2), sum(os.path.getsize(f'{out}/{u["image"]}') for u in U) // 1000000, 'MB')


if __name__ == '__main__':
    mode = sys.argv[1]; P = json.load(gzip.open(sys.argv[2], 'rt')); work = sys.argv[3]; os.makedirs(work, exist_ok=True)
    if mode == 'features': features(P, work, [int(i) for i in sys.argv[4].split(',')] if len(sys.argv) > 4 else range(len(P['scenes'])))
    if mode == 'run': run(P, work, sys.argv[4])
