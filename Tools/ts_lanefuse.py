"""TruckScenes: lane lines fused from LiDAR reflectivity and the left front camera, for the 3D view of FusionInspector.
    TS_ROOT=.. python ts_lanefuse.py <ts_frames.json.gz> <cache dir> <Scene3D dir>      run after ts_drive.py; replaces the strips in drive.json
Both sensors fill the same map (path coordinates of ts_drive.py, its road_<scene>.npz) with the log-odds of "painted line" per cell:
  LiDAR   brightness against the road around it; camera   bright thin stripe in the images, each image aligned to the LiDAR road map.
The sum decides. Raised static LiDAR points (guardrails, barriers) veto paint: a single camera cannot tell them from a line on the road.
Every line gets a score (existence probability) from both sensors; a line that only one sensor sees needs clearer evidence.
Offline result like ts_drive.py: it uses the complete recording."""
import os, sys, json, gzip, glob, numpy as np, cv2
from scipy.spatial.transform import Rotation as Ro
from scipy.optimize import minimize
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ts_drive as td
CAM, DS, DL, HALF = 'CAMERA_LEFT_FRONT', td.DS, 0.05, td.HALF      # map cell: 0.25 m along the path, 0.05 m across
OFF = -HALF + (np.arange(int(2 * HALF / DL)) + 0.5) * DL
MIN_SCORE = 0.6


def box(a, k): return cv2.blur(a.astype(np.float32), k)


def lidar_evidence(I, N):
    """log-odds per cell (0 = not observed) and the brightness used to align the images"""
    n3 = box(N, (1, 3)); ok = n3 > 0.2; M = np.where(ok, box(I, (1, 3)) / np.maximum(n3, 1e-6), 0).astype(np.float32)
    bg = cv2.medianBlur(np.clip(M, 0, 255).astype(np.uint8), 21).astype(np.float32); known = box(ok, (15, 5)); free = (ok & (M < 2 * bg + 4)).astype(np.float32)
    f = np.maximum(box(free, (21, 13)), 1e-3); mu = box(M * free, (21, 13)) / f; rough = np.sqrt(np.maximum(box(M * M * free, (21, 13)) / f - mu * mu, 0)) / (mu + 2)
    A = box(M, (1, 5)) / np.maximum(box(ok, (1, 5)), 0.3); side = np.maximum(np.roll(A, 5, 1), np.roll(A, -5, 1)); peak = A > 0.5 * cv2.dilate(A, np.ones((1, 7), np.uint8))
    c = np.log2((A + 2) / (np.maximum(bg, 0.7 * side) + 2)); e = np.clip(3.0 * (c - 0.75), -1.5, 3.5); e[(e > 0) & ~peak] = 0
    e *= np.clip((known - 0.45) / 0.4, 0, 1) * np.clip((0.75 - rough) / 0.35, 0.15, 1) * np.where(bg > 25, 0.3, 1)
    e[~cv2.dilate(ok.astype(np.uint8), np.ones((5, 1), np.uint8)).astype(bool)] = 0
    G = np.clip(np.log2((A + 2) / (bg + 2)), 0, 3); up = lambda a: cv2.resize(a.astype(np.float32), (len(OFF), a.shape[0]), interpolation=cv2.INTER_LINEAR)
    return up(e), up(G), M


class Scene:
    def __init__(s, P, seq, pos, cache):
        s.P, s.pos, s.t0 = P, pos, P['t0'][pos]; Z = np.load(f'{cache}/road_{P["scenes"][pos][0][-8:]}.npz'); s.I, s.N, s.S, s.H = Z['I'], Z['N'], Z['S'], Z['H']
        s.E = np.array(seq['ego'])[:, :4]; s.tt = s.t0 + 0.05 * np.arange(1, 401); s.yaw = np.unwrap(s.E[:, 2]); s.by = [m for m in P['cycles'] if m['pos'] == pos]; s.pts = np.load(f'{cache}/pts_{P["scenes"][pos][0][-8:]}.npz')
        r = P['rig'][CAM]; s.K, s.Rc, s.tc = np.array(r['K'], float), np.array(r['R'], float), np.array(P['cam_pos'][CAM]); s.W = s.S[:, None] + OFF[None, :, None] * np.stack([-np.sin(s.H), np.cos(s.H)], -1)[:, None]
        root = os.environ.get('TS_ROOT', '.'); fs = sorted((int(os.path.basename(f).split('_')[-1][:-4]) * 1e-6, f) for d in ('samples', 'sweeps') for f in glob.glob(f'{root}/{d}/{CAM}/*.jpg')); s.fr = [(t, f) for t, f in fs if s.t0 + 0.05 <= t <= s.t0 + 20.0]

    def ego(s, t): return np.array([np.interp(t, s.tt, s.E[:, 0]), np.interp(t, s.tt, s.E[:, 1])]), float(np.interp(t, s.tt, s.yaw))

    def raised(s):
        """cells with static points 0.35-1.6 m above the road in most of the sweeps that hit the cell (passing vehicles: only in a few)"""
        Z = s.pts; n = np.zeros((len(s.S), len(OFF) // 4), np.float32); low = n.copy()
        for i in range(0, len(Z['lt']), 2):
            X = Z['dp'][Z['do'][i]:Z['do'][i + 1]].astype(np.float32)[:, :3] / 100; g = (np.abs(X[:, 0]) < 40) & (np.abs(X[:, 1]) < HALF) & (np.abs(X[:, 2]) < 0.25); m = (np.abs(X[:, 0]) < 40) & (np.abs(X[:, 1]) < HALF) & (X[:, 2] > 0.1) & (X[:, 2] < 2) & ~((np.abs(X[:, 1]) < 1.6) & (X[:, 0] < 6.5))
            if g.sum() < 100: continue
            A = np.c_[X[g, :2], np.ones(g.sum())]; co = np.linalg.lstsq(A, X[g, 2], rcond=None)[0]; Y = X[g][::2]; X = X[m]; h = X[:, 2] - np.c_[X[:, :2], np.ones(len(X))] @ co; X = X[(h > 0.35) & (h < 1.6)]
            for o in s.by[int(np.clip(round((Z['lt'][i] - s.t0) / 0.05) - 1, 0, 399))]['obj']:
                u, v = X[:, 0] - o[2], X[:, 1] - o[3]; cs, sn = np.cos(o[4]), np.sin(o[4]); X = X[~((np.abs(u * cs + v * sn) < o[5] / 2 + 1) & (np.abs(-u * sn + v * cs) < o[6] / 2 + 0.6))]
            p, a = s.ego(Z['lt'][i])
            for Q, acc in ((X, n), (Y, low)):
                j, d = s.path(Q[:, :2] @ np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]]) + p, p); ok = np.abs(d) < HALF - 0.1; c = np.zeros_like(n); c[j[ok], ((d[ok] + HALF) / (4 * DL)).astype(int)] = 1; acc += c
        r, l = box(n, (1, 9)) * 9, box(low, (1, 9)) * 9; b = ((r >= 4) & (r > 0.6 * l)).astype(np.uint8); return cv2.resize(b, (len(OFF), len(s.S)), interpolation=cv2.INTER_NEAREST)

    def path(s, W, p):
        j0 = int(np.hypot(*(s.S - p).T).argmin()); lo, hi = max(0, j0 - int(50 / DS)), min(len(s.S), j0 + int(50 / DS)); j = np.clip(j0 + np.round((W - s.S[j0]) @ [np.cos(s.H[j0]), np.sin(s.H[j0])] / DS).astype(int), lo, hi - 1)
        for _ in range(3): r = ((W - s.S[j]) * np.c_[np.cos(s.H[j]), np.sin(s.H[j])]).sum(1); j = np.clip(j + np.round(r / DS).astype(int), lo, hi - 1)
        return j, ((W - s.S[j]) * np.c_[-np.sin(s.H[j]), np.cos(s.H[j])]).sum(1)

    def project(s, E, v=(0, 0, 0)):
        """ego frame (road plane) -> pixel; v = pitch, roll, yaw correction [deg]"""
        V = Ro.from_euler('xyz', [v[1], v[0], v[2]], degrees=True).as_matrix(); q = (E - s.tc) @ V.T @ s.Rc; z = np.where(np.abs(q[..., 2]) < 0.1, 0.1, q[..., 2]); return s.K[0, 0] * q[..., 0] / z + s.K[0, 2], s.K[1, 1] * q[..., 1] / z + s.K[1, 2], q[..., 2]

    def image(s, t, f):
        """image, pixel mask without vehicles, map rows in view and their ego coordinates"""
        g = cv2.cvtColor(cv2.imread(f), cv2.COLOR_BGR2GRAY)[:943, :1980].astype(np.float32); p, a = s.ego(t); m = np.ones(g.shape, np.uint8)
        for o in s.by[int(np.clip(round((t - s.t0) / 0.05) - 1, 0, 399))]['obj']:
            if o[2] < 5: continue
            c = np.array([(x * (o[5] + 0.6) / 2, y * (o[6] + 0.5) / 2) for x in (-1, 1) for y in (-1, 1)]); cs, sn = np.cos(o[4]), np.sin(o[4]); c = c @ np.array([[cs, sn], [-sn, cs]]) + [o[2], o[3]]; X = np.vstack([np.c_[c, np.full(4, h)] for h in (0., 3.2 if 'Truck' in o[1] or 'Bus' in o[1] else 1.9)]); u, v, z = s.project(X)
            if z.min() < 0.5: u, v, z = [q[z > 0.5] for q in (u, v, z)]
            if len(u): cv2.rectangle(m, (int(max(u.min(), 0)), int(max(v.min(), 0))), (int(min(u.max(), 1979)), int(min(v.max() + 4, 942))), 0, -1)
        j0 = int(np.hypot(*(s.S - p).T).argmin()); j = slice(min(j0 + int(8.3 / DS), len(s.S) - 1), min(j0 + int(32 / DS), len(s.S))); X = s.W[j] - p; E = np.stack([X[..., 0] * np.cos(a) + X[..., 1] * np.sin(a), -X[..., 0] * np.sin(a) + X[..., 1] * np.cos(a), 0 * X[..., 0]], -1); return g, m, j, E

    def stripes(s, g, m, E, v):
        """contrast of a 0.15-0.5 m wide stripe against both sides, relative to the noise; observed cells"""
        u, w, z = s.project(E, v); ok = (z > 1) & (u > 3) & (u < 1976) & (w > 3) & (w < 939); u, w = u.astype(np.float32), w.astype(np.float32); B = cv2.remap(g, u, w, cv2.INTER_LINEAR); ok &= cv2.remap(m, u, w, cv2.INTER_NEAREST) > 0; B[~ok] = 0
        b = cv2.blur(B, (3, 3)); sh = lambda k: np.roll(b, k, 1); ring = lambda k: np.maximum(sh(k), sh(-k)); side = np.minimum(np.maximum(ring(6), ring(9)), np.maximum(ring(10), ring(13))); road = cv2.blur(cv2.erode(cv2.medianBlur(np.clip(B, 0, 255).astype(np.uint8), 5), np.ones((1, 15), np.uint8)).astype(np.float32), (25, 9))
        d = b - side; sd = np.sqrt(np.maximum(cv2.blur(np.minimum(d * d, 36), (41, 9)), 0)) + 1.0; c = np.minimum(d / (road + 10), d / (4 * sd)); return c, cv2.erode(ok.astype(np.uint8), np.ones((1, 21), np.uint8)).astype(bool)


def hidden(s, up):
    """map cells that the camera cannot see because something raised stands in front; it would show the top edge there (guardrail = false line); also nothing beyond 12 m to the side"""
    out = np.zeros(up.shape, bool); c = int((s.tc[1] + HALF) / DL); u = cv2.morphologyEx(up, cv2.MORPH_CLOSE, np.ones((41, 1), np.uint8)); n = up.shape[1]; i = np.arange(n)[None]
    r = np.where(u > 0, i, n); r[:, :c + 30] = n; a = r.min(1); l = np.where(u > 0, i, -n); l[:, c - 30:] = -n; b = l.max(1)         # nearest raised cell left / right of the camera
    out |= (i >= a[:, None] - 2) | (i <= b[:, None] + 2); return out | (np.abs(OFF - s.tc[1])[None] > 12)


def align(s, data, target, v0, sd, free):
    """pitch, roll, yaw [deg] of every image that put its stripes onto the target map, close to v0"""
    out = []
    for (g, m, j, E), tg in zip(data, target):
        near = E[..., 0] < 27

        def cost(v):
            c, ok = s.stripes(g, m, E, v); k = ok & near
            if k.sum() < 3000: return 0.0
            a, b = np.clip(c[k], 0, 0.6), tg[k]; a, b = a - a.mean(), b - b.mean(); return -(a * b).sum() / np.sqrt((a * a).sum() * (b * b).sum() + 1e-9) + 0.04 * (((v - v0) / sd) ** 2).sum()
        st = free * np.array([.25, .25, .15]); r = min((minimize(cost, x, method='Nelder-Mead', options=dict(initial_simplex=np.vstack([x, x + np.diag(st)]), xatol=.008, fatol=1e-4, maxiter=60)) for x in ([v0] if free < 1 else [v0, v0 + [.3, .2, 0], v0 - [.3, .2, 0]])), key=lambda r: r.fun); out.append([*r.x, -r.fun])
    return np.array(out)


def camera_evidence(s, G, mount):
    """every image is aligned to the LiDAR road map and to the camera map, around one mounting correction per scene; then its stripes are added up"""
    data = [d for d in (s.image(t, f) for t, f in s.fr) if d[3].shape[0] >= 20]; G = cv2.GaussianBlur(G, (9, 1), 0)
    a = align(s, data[::4], [G[d[2]] for d in data[::4]], mount, np.array([.5, .4, .25]), 1); k = a[:, 3] > max(0.25, np.median(a[:, 3])); v0 = np.median(a[k, :3], 0) if k.sum() >= 5 else mount; s.mount = (v0, int(k.sum())); al = np.tile(np.r_[v0, 0], (len(data), 1))

    def add(al):
        A = np.zeros(s.W.shape[:2], np.float32); W = A.copy()
        for (g, m, j, E), v in zip(data, al):
            c, ok = s.stripes(g, m, E, v[:3]); d = np.hypot(E[..., 0] - s.tc[0], E[..., 1] - s.tc[1]); w = ok * np.minimum(1, (12 / d) ** 2); A[j] += w * np.clip(c, -0.15, 0.6); W[j] += w
        return np.where(W > 0.08, A / np.maximum(W, 1e-6), 0), W
    for _ in range(2):
        R, W = add(al); R = cv2.GaussianBlur(np.clip(R, 0, .5), (7, 1), 0); al = align(s, data, [G[d[2]] + 6 * R[d[2]] for d in data], v0, np.array([.2, .08, .08]), .5)
    R, W = add(al); R = cv2.GaussianBlur(R, (3, 5), 0); obs = np.clip(W / 0.6, 0, 1); return np.clip(14 * (R - 0.13), -1.5, 3.2) * obs, W, al


def extract(s, eL, eC, up):
    """lines of the summed evidence -> (path rows, lateral offset, width, score, LiDAR part, camera part)"""
    F = eL + eC; F[up > 0] = np.minimum(F[up > 0], -1); F = cv2.GaussianBlur(F, (3, 5), 0); k = lambda a, b: np.ones((a, b), np.uint8); hi, lo = F > 1.6, (F > 0.6).astype(np.uint8)
    cross = cv2.morphologyEx(cv2.morphologyEx(lo, cv2.MORPH_CLOSE, k(1, 5)), cv2.MORPH_OPEN, k(1, 24)); lo = cv2.morphologyEx(lo & (1 - cv2.dilate(cross, k(3, 1))), cv2.MORPH_CLOSE, k(7, 1)); n, L, st, _ = cv2.connectedComponentsWithStats(lo, connectivity=8); out = []
    for i in range(1, n):
        x, y, w, h, a = st[i]; c = L[y:y + h, x:x + w] == i; ls = h * DS
        if ls < 1.5 or not ((hi[y:y + h, x:x + w] & c).any() or ls > 6): continue        # clear somewhere, or faint but long
        wd = a * DS * DL / ls
        if wd > 0.5 or wd < 0.05 or w * DL > 0.35 * ls + 0.5: continue
        Q = np.clip(F[y:y + h, x:x + w], 0, None) * c; r = np.flatnonzero(Q.sum(1) > 0); d = -HALF + (x + (Q * np.arange(w)).sum(1)[r] / Q.sum(1)[r] + 0.5) * DL; j = y + r
        if ls < 14: d = np.polyval(np.polyfit(j, d, 1), j)
        else:
            u = 25; p = np.pad(d, u // 2); e0, e1 = np.polyfit(np.arange(u), d[:u], 1), np.polyfit(np.arange(u), d[-u:], 1); p[:u // 2] = d[0] - e0[0] * np.arange(u // 2, 0, -1); p[-(u // 2):] = d[-1] + e1[0] * np.arange(1, u // 2 + 1); d = np.convolve(p, np.ones(u) / u, 'valid')
        q = np.clip(((d + HALF) / DL).astype(int), 2, len(OFF) - 3); pk = lambda e: float(np.mean(np.max([e[j, q + b] for b in (-2, -1, 0, 1, 2)], 0))); l, c_ = pk(eL), pk(eC)
        if c_ < 0.5 and not (hi[y:y + h, x:x + w] & c).any(): continue                       # faint but long: only if the camera sees it
        # one sensor alone: half the evidence counts as agreement is missing; length adds confidence
        both = l > 0.5 and c_ > 0.5; z = (l + c_) * (1.0 if both else 0.65) + 0.5 * np.log(ls / 4) - 0.9; out.append(dict(j=j, d=d, w=float(np.clip(wd, 0.12, 0.3)), score=float(1 / (1 + np.exp(-z))), l=l, c=c_, len=ls))
    return out, F


def trust(a, b, road):
    """share of the clear lines of sensor b that sensor a confirms where it looked (wet road: LiDAR low)"""
    k = (cv2.morphologyEx((b > 1.5).astype(np.uint8), cv2.MORPH_OPEN, np.ones((15, 1), np.uint8)) > 0) & road & (a != 0)
    return 0.5 if k.sum() < 200 else float((cv2.dilate(a, np.ones((3, 9), np.uint8))[k] > 0.5).mean())


def run(P, dr, cache, pos, mount):
    s = Scene(P, dr['sequences'][pos], pos, cache); eL, G, M = lidar_evidence(s.I, s.N); eL = np.minimum(eL, 1.3); mk, _ = td.markings(s.I, s.N)
    for kind, p in mk:                                                                 # lines of the LiDAR detector of ts_drive.py: full evidence; other bright cells need the camera
        if kind != 'l': continue
        j = p[:, 0].astype(int); q = np.round((p[:, 1] + HALF) / DL - 0.5).astype(int)
        for d in (-1, 0, 1): eL[j, np.clip(q + d, 0, len(OFF) - 1)] = np.maximum(eL[j, np.clip(q + d, 0, len(OFF) - 1)], 2.6)
    up = s.raised(); eC, W, al = camera_evidence(s, G, mount); eC[hidden(s, up)] = 0
    # a sensor that the other one rarely confirms in this scene counts less, both its "line" (LiDAR on a wet road, next to it) and its "no line"
    road = np.abs(OFF)[None] < 7; tL, tC = trust(eL, eC, road), trust(eC, eL, road); s.trust = (tL, tC); eL = np.where(eL < 0, eL * 0.6 * tL, eL * min(1, 0.15 + tL)); eC = np.where(eC < 0, eC * 0.6 * tC, eC)
    st, F = extract(s, eL, eC, up)
    if tL > 0.5: st += [dict(j=p[:, 0], d=p[:, 1], w=0.4, score=0.8, l=2.6, c=0.0, len=float(np.ptp(p[:, 1]))) for kind, p in mk if kind == 'x']      # stop lines: LiDAR
    return s, st, eL, eC, up, al, F, M


def to_ground(s, q):
    i = np.arange(len(s.S)); h = np.interp(q['j'], i, s.H); return np.c_[np.interp(q['j'], i, s.S[:, 0]), np.interp(q['j'], i, s.S[:, 1])] + q['d'][:, None] * np.c_[-np.sin(h), np.cos(h)]


def main():
    P = json.load(gzip.open(sys.argv[1], 'rt')); fn = sys.argv[3] + '/drive.json'; dr = json.load(open(fn)); mount = np.array([0, 0, 0.06])
    for pos, seq in enumerate(dr['sequences']):
        s, st, *_ = run(P, dr, sys.argv[2], pos, mount); strips, score, sensor = [], [], []
        for q in sorted((q for q in st if q['score'] >= MIN_SCORE), key=lambda q: -q['score']):
            W = to_ground(s, q); keep = [0]
            for e in range(1, len(W)):                                                     # a point only where the line bends, at most every 10 m
                if e == len(W) - 1 or np.hypot(*(W[e] - W[keep[-1]])) > 10: keep.append(e); continue
                a, d = W[keep[-1]], W[e + 1] - W[keep[-1]]; L = np.hypot(*d)
                if L > 1e-6 and (np.abs((W[keep[-1]:e + 1] - a) @ np.array([-d[1], d[0]]) / L) > 0.04).any(): keep.append(e)
            strips.append([round(q['w'], 2)] + np.round(W[keep], 2).ravel().tolist()); score.append(round(q['score'], 2)); sensor.append(('L' if q['l'] > 0.5 else '') + ('C' if q['c'] > 0.5 else '') or 'L')
        seq['strips'], seq['score'], seq['sensor'] = strips, score, sensor
        for e, w in zip(seq['ego'], td.lane_departure(strips, [e[:4] for e in seq['ego']])): e[4:] = [w]
        ln = lambda k: sum(q['len'] for q in st if q['score'] >= MIN_SCORE and (q['l'] > .5, q['c'] > .5) == k); print(P['scenes'][pos][1], len(strips), 'lines | both %.0f m, LiDAR only %.0f m, camera only %.0f m' % (ln((True, True)), ln((True, False)), ln((False, True))), '| trust LiDAR %.2f camera %.2f' % s.trust, '| warning cycles', sum(e[4] != 0 for e in seq['ego']), flush=True)
    dr['lanes'] = 'LiDAR + camera'; dr['columns'].update(score='probability of each line (from both sensors)', sensor='L = LiDAR, C = camera, LC = both'); json.dump(dr, open(fn, 'w'), separators=(',', ':')); print(os.path.getsize(fn) // 1000, 'kB')


if __name__ == '__main__': main()
