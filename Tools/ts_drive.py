"""TruckScenes: lane lines, driven path and speed for the "Drive" view of FusionInspector.
    TS_ROOT=.. python ts_drive.py <ts_frames.json.gz> <cache dir> <Scene3D dir>      writes drive.json
The data set has no map. Lane markings are bright in the LiDAR, so the sweeps of a whole scene are accumulated with the ego poses into
a reflectivity map of the ground; thin bright lines along the driven path become lane lines (solid or dashed).
This is an offline result: it uses the complete 20 s recording, also the part after the shown cycle. So does the driven path."""
import os, sys, json, gzip, numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ts_common as c
DS, DD, HALF = 0.25, 0.1, 20.0                     # path-aligned map: step along the path, across it, half width [m]


def rigid2(T): return np.array([T[0, 3], T[1, 3], np.arctan2(T[1, 0], T[0, 0])])


def road_map(B, P, cache, pos):
    """Reflectivity of the ground in path coordinates: mean (s, d), count, path points, headings, scene origin."""
    name = P['scenes'][pos][0]; Z = np.load(f'{cache}/pts_{name[-8:]}.npz'); dp, do, lt = Z['dp'], Z['do'], Z['lt']; t0 = P['t0'][pos]; by = [m for m in P['cycles'] if m['pos'] == pos]
    O = np.linalg.inv(B.pose(t0 + 0.05)); tt = np.arange(t0 - 0.5, t0 + 20.6, 0.05); q = np.array([rigid2(O @ B.pose(t)) for t in tt]); q[:, 2] = np.unwrap(q[:, 2])
    # path resampled by distance, extended straight by 60 m at both ends
    ds = np.r_[0, np.cumsum(np.hypot(*np.diff(q[:, :2], axis=0).T))]; k = np.r_[True, np.diff(ds) > 1e-3]; s = np.arange(0, ds[-1], DS); C = np.c_[np.interp(s, ds[k], q[k, 0]), np.interp(s, ds[k], q[k, 1])]
    w = int(8 / DS) | 1; n = len(C); pad = int(60 / DS); a, b = C[0] - C[min(20, n - 1)], C[-1] - C[max(-21, -n)]; a, b = a / max(np.linalg.norm(a), 1e-6), b / max(np.linalg.norm(b), 1e-6)
    C = np.vstack([C[0] + a * DS * np.arange(pad, 0, -1)[:, None], C, C[-1] + b * DS * np.arange(1, pad + 1)[:, None]]); K = np.ones(w) / w; S = np.c_[np.convolve(np.pad(C[:, 0], w // 2, 'edge'), K, 'valid'), np.convolve(np.pad(C[:, 1], w // 2, 'edge'), K, 'valid')]
    S[:w], S[-w:] = C[:w], C[-w:]; H = np.unwrap(np.arctan2(np.gradient(S[:, 1]), np.gradient(S[:, 0]))); nd = int(2 * HALF / DD)
    I, N = np.zeros((len(S), nd)), np.zeros((len(S), nd))
    for i in range(0, len(lt)):
        X = dp[do[i]:do[i + 1]].astype(np.float32); X, ii = X[:, :3] / 100, X[:, 3]; m = (np.abs(X[:, 0]) < 45) & (np.abs(X[:, 1]) < HALF) & (np.abs(X[:, 2]) < 0.5) & ~((np.abs(X[:, 1]) < 1.6) & (X[:, 0] < 6) & (X[:, 0] > -16)); X, ii = X[m], ii[m]
        A = np.c_[X[:, :2], np.ones(len(X))]; g = np.abs(X[:, 2]) < 0.25
        for _ in range(2): co = np.linalg.lstsq(A[g], X[g, 2], rcond=None)[0]; g = np.abs(X[:, 2] - A @ co) < 0.12
        m = g.copy(); f = by[int(np.clip(round((lt[i] - t0) / 0.05) - 1, 0, 399))]
        for o in f['obj']:
            u, v = X[:, 0] - o[2], X[:, 1] - o[3]; cs, sn = np.cos(o[4]), np.sin(o[4]); m &= ~((np.abs(u * cs + v * sn) < o[5] / 2 + 0.7) & (np.abs(-u * sn + v * cs) < o[6] / 2 + 0.4))
        X, ii = X[m], ii[m]; T = O @ B.pose(lt[i]); W = X[:, :2] @ T[:2, :2].T + T[:2, 3]; e = rigid2(T)
        # nearest path index, searched around the ego position
        j0 = int(np.hypot(*(S - e[:2]).T).argmin()); lo, hi = max(0, j0 - int(50 / DS)), min(len(S), j0 + int(50 / DS)); along = (W - S[j0]) @ [np.cos(H[j0]), np.sin(H[j0])]; j = np.clip(j0 + np.round(along / DS).astype(int), lo, hi - 1)
        for _ in range(3): r = ((W - S[j]) * np.c_[np.cos(H[j]), np.sin(H[j])]).sum(1); j = np.clip(j + np.round(r / DS).astype(int), lo, hi - 1)
        d = ((W - S[j]) * np.c_[-np.sin(H[j]), np.cos(H[j])]).sum(1); ok = np.abs(r) < 1; kd = ((d + HALF) / DD).astype(int); ok &= (kd >= 0) & (kd < nd); np.add.at(I, (j[ok], kd[ok]), np.minimum(ii[ok], 150)); np.add.at(N, (j[ok], kd[ok]), 1)
    return I, N, S, H, O, t0


def markings(I, N):
    """Bright thin paint on dark, smooth asphalt -> strips of (path index, lateral offset, width): lengthwise (lane lines, dashes) and crosswise (stop lines)."""
    b = lambda a, k: cv2.blur(a.astype(np.float32), k); n3 = b(N, (1, 3)); M = np.where(n3 > 0.2, b(I, (1, 3)) / np.maximum(n3, 1e-6), 0).astype(np.float32); ok = (n3 > 0.2)
    bg = cv2.medianBlur(np.clip(M, 0, 255).astype(np.uint8), 21).astype(np.float32); known = b(ok, (15, 5)); k5 = lambda a, b_: np.ones((a, b_), np.uint8)
    mask = ((M + 2) / (bg + 2) > 2.0) & (M - bg > 4.5) & ((bg < 17) | ((M > 70) & (bg < 40))) & (known > 0.75)
    free = (ok & (cv2.dilate(mask.astype(np.uint8), k5(1, 3)) == 0)).astype(np.float32); f = np.maximum(b(free, (21, 13)), 1e-3); mu = b(M * free, (21, 13)) / f; rough = np.sqrt(np.maximum(b(M * M * free, (21, 13)) / f - mu * mu, 0)) / (mu + 2)      # asphalt is smooth, grass and gravel are not
    mask &= M > 0.45 * cv2.dilate(M, k5(1, 7))                                                    # very bright lines bleed into their neighbours
    # long faint lines (wet road, worn paint, line next to grass): ridge of the 4 m average, at least 8 m long
    A = b(M, (1, 17)) / np.maximum(b(ok, (1, 17)), 0.3); sh = lambda d: np.roll(A, d, 1); side = np.maximum(np.maximum(sh(4), sh(-4)), np.maximum(sh(5), sh(-5))); R = ((A > 1.45 * side + 1.2) & (A > 0.8 * cv2.dilate(A, k5(1, 5))) & (known > 0.75)).astype(np.uint8)
    n, L, st, _ = cv2.connectedComponentsWithStats(R, connectivity=8); long = np.r_[False, (st[1:, 3] * DS > 8) & (st[1:, 4] * DD / st[1:, 3] < 0.45)]; M5 = b(M, (1, 5)); mask |= long[L] & (M5 > 0.45 * cv2.dilate(M5, k5(49, 1)))      # not in the gaps of a dashed line
    mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_CLOSE, k5(5, 1)); cross = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k5(1, 10)); out = []
    for kind, m in (('l', mask & (1 - cv2.dilate(cross, k5(3, 1)))), ('x', cv2.morphologyEx(cross, cv2.MORPH_CLOSE, k5(1, 7)))):
        n, L, st, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
        for k in range(1, n):
            x, y, w, h, area = st[k]; c0 = L[y:y + h, x:x + w] == k; ls, ld = h * DS, w * DD; r0 = float(np.median(rough[y:y + h, x:x + w][c0])); kn = float(known[y:y + h, x:x + w][c0].mean())
            if kind == 'l':
                wd = area * DS * DD / ls
                if ls < 1.5 or wd > 0.5 or ld > 0.35 * ls + 0.4 or (ls < 12 and (r0 > 0.45 or kn < 0.9)) or (ls < 4 and r0 > 0.33): continue
                r = [(y + j, np.flatnonzero(q)) for j, q in enumerate(c0) if q.any()]; p = np.array([(j, -HALF + (x + q.mean() + 0.5) * DD, len(q) * DD) for j, q in r])
                if ls < 14:                                                                 # a dash is straight
                    p[:, 1] = np.polyval(np.polyfit(p[:, 0], p[:, 1], 1), p[:, 0])
                else:                                                                       # smooth over 6 m, ends continued along their direction
                    u, h = 25, 16; e0, e1 = np.polyfit(p[:u, 0], p[:u, 1], 1), np.polyfit(p[-u:, 0], p[-u:, 1], 1); g = lambda e, j, y: y + e[0] * j       # 16 = 12 + 4: both averages stay inside the extension
                    q = np.r_[g(e0, -np.arange(h, 0, -1), p[0, 1]), p[:, 1], g(e1, np.arange(1, h + 1), p[-1, 1])]; p[:, 1] = np.convolve(np.convolve(q, np.ones(u) / u, 'valid'), np.ones(9) / 9, 'valid')
                p[:, 2] = np.clip(np.median(p[:, 2]), 0.12, 0.3)
            else:
                if ld < 2.2 or ls > 1.5 + 0.3 * ld or r0 > 0.45 or kn < 0.85: continue
                r = [(x + j, np.flatnonzero(q)) for j, q in enumerate(c0.T) if q.any()]; p = np.array([(y + q.mean(), -HALF + (j + 0.5) * DD, 0.4) for j, q in r]); p[:, 0] = np.polyval(np.polyfit(p[:, 1], p[:, 0], 1), p[:, 1]); p = p[[0, -1]]
            out.append((kind, p))
    return out, M


LDW_V, LDW_T, LDW_RATE, AXLE, HALF_W = 60.0, 1.0, 0.15, 3.9, 1.25        # active above 60 km/h; warn 1 s before a front wheel touches the line; minimum drift [m/s]


def lane_departure(strips, ego):
    """Seconds until a front wheel touches a lane line, per cycle: > 0 left, < 0 right, 0 = no warning.
    Uses the mapped lines and the direction of travel of the last 0.5 s, not the later path. The data set has no turn signals: an
    intended lane change gives the same warning. Once started, a warning lasts until the line has passed the middle of the vehicle."""
    E = np.array(ego); pts = []
    for st in strips:
        q = np.array(st[1:]).reshape(-1, 2); d = np.r_[0, np.cumsum(np.hypot(*np.diff(q, axis=0).T))]; t = np.arange(0, d[-1] + 0.5, 1.0); r = np.c_[np.interp(t, d, q[:, 0]), np.interp(t, d, q[:, 1])]; pts.append((r, q[-1] - q[0], d[-1]))
    out = []; active = 0; seen = 0
    for k in range(len(E)):
        x, y, _, v = E[k][:4]; b = E[max(k - 10, 0)]; mv = np.array([x - b[0], y - b[1]])
        if v < LDW_V or k < 5 or np.hypot(*mv) < 2: out.append(0.0); active = seen = 0; continue
        a = np.arctan2(mv[1], mv[0]) + 0.5 * ((E[k][2] - b[2] + np.pi) % (2 * np.pi) - np.pi); c_, s_ = np.cos(a), np.sin(a); R = np.array([[c_, -s_], [s_, c_]]); P, sl = [], []          # course now = mean course + half of the turn
        for q, d, L in pts:
            e = (q - [x, y]) @ R; m = np.abs(e[:, 0] - AXLE) < 18
            if not m.any() or np.abs(e[m, 1]).min() > 4: continue
            dd = d @ R; n = m.sum()
            if abs(dd[1]) > 0.3 * abs(dd[0]): continue                                       # not along the road
            P.append(e[m]); sl += [(dd[1] / dd[0])] * n
        best = None
        if P:
            P = np.vstack(P); m0 = np.median(sl); P[:, 0] -= AXLE; w = P[:, 1] - m0 * P[:, 0]; o = np.argsort(w); P, w = P[o], w[o]
            for g in np.split(np.arange(len(w)), np.flatnonzero(np.diff(w) > 0.5) + 1):       # one group per lane line (all dashes of it)
                q = P[g]
                if len(q) < 9 or np.ptp(q[:, 0]) < 14 or q[:, 0].min() > 4 or q[:, 0].max() < -4: continue
                m, y0 = np.polyfit(q[:, 0], q[:, 1], 1); rate = m * v / 3.6                   # the line moves towards the vehicle with this speed
                for side in (1, -1):
                    if side * y0 > 0 and -side * rate > LDW_RATE:
                        t = max(side * y0 - HALF_W, 0.0) / (-side * rate)
                        if best is None or t < abs(best): best = side * max(t, 0.01)
        hit = best is not None and abs(best) < (LDW_T if not active else 1.5 * LDW_T); side = int(np.sign(best)) if hit else 0
        seen = seen + 1 if hit and (k == 0 or side == last) else int(hit); last = side
        active = side if hit and (active == side or seen >= 4) else 0                         # 4 cycles = 0.2 s in a row
        out.append(round(float(best), 2) if active else 0.0)
    return out


def main():
    P = json.load(gzip.open(sys.argv[1], 'rt')); B = c.Tables(); out = []; n = len(P['scenes'])
    for pos in range(n):
        I, N, S, H, O, t0 = road_map(B, P, sys.argv[2], pos); np.savez_compressed(f"{sys.argv[2]}/road_{P['scenes'][pos][0][-8:]}.npz", I=I, N=N, S=S, H=H); mk, _ = markings(I, N); idx = np.arange(len(S)); strips = []
        for kind, p in mk:
            j = p[:, 0]; C = np.c_[np.interp(j, idx, S[:, 0]), np.interp(j, idx, S[:, 1])]; h = np.interp(j, idx, H); W = C + p[:, 1:2] * np.c_[-np.sin(h), np.cos(h)]
            # keep a point only where the strip bends by more than 4 cm (at most every 10 m: the view fades with distance)
            keep = [0]
            for e in range(1, len(W)):
                if e == len(W) - 1 or np.hypot(*(W[e] - W[keep[-1]])) > 10: keep.append(e); continue
                a, d = W[keep[-1]], W[e + 1] - W[keep[-1]]; L = np.hypot(*d)
                if L > 1e-6 and (np.abs((W[keep[-1]:e + 1] - a) @ np.array([-d[1], d[0]]) / L) > 0.04).any(): keep.append(e)
            strips.append([round(float(np.median(p[:, 2])), 2)] + np.round(W[keep], 2).ravel().tolist())
        ego = []
        for k in range(1, 401):
            t = t0 + 0.05 * k; q = rigid2(O @ B.pose(t)); ego.append([round(q[0], 3), round(q[1], 3), round(float(q[2]), 5), round(float(B.ego_velocity(t)[0][0] * 3.6), 1)])
        for e, w in zip(ego, lane_departure(strips, ego)): e.append(w)
        out.append({'first_cycle': pos * 400 + 1, 'ego': ego, 'strips': strips}); print(P['scenes'][pos][1], len(strips), 'markings', sum(len(s) // 2 for s in strips), 'points', flush=True)
    json.dump({'format': 'FusionInspector/drive-1', 'scene': 'MAN TruckScenes v1.2-mini, 6 scenes', 'frame': 'ground plane, ego pose at the first cycle of the sequence, ISO 8855 [m]',
               'columns': {'ego': ['x', 'y', 'yaw [rad]', 'speed [km/h]', 'lane departure: s until the wheel touches the line, > 0 left, < 0 right, 0 none'], 'strips': ['width', 'x0', 'y0', 'x1', 'y1', '...']}, 'sequences': out}, open(sys.argv[3] + '/drive.json', 'w'), separators=(',', ':'))
    print(os.path.getsize(sys.argv[3] + '/drive.json') // 1000, 'kB')


if __name__ == '__main__': main()
