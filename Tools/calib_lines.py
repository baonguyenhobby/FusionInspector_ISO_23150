"""Online, targetless line-based LiDAR-camera calibration (book "Multi-sensor Fusion for Autonomous
Driving", Section 3.2, Fig. 3.2), used by export_calib.py for the FusionInspector calibration tab.

Same algorithm as MSF_Book_Methods/ch3_calib.py, made self-contained (only Tools/nusc.py needed):
  LiDAR  : current + 2 previous sweeps merged with ego poses (stand-in for NDT local mapping)
           -> range image per sweep -> range jumps along a ring (vertical-line points) and
           across rings (horizontal-line points) -> isolated-point / small-cluster filter,
           ground removal, shape filter (pole-like / wide-flat), range < 40 m
  camera : grayscale + 3x3 Gaussian -> LSD segments -> drop < 8 px (book), keep >= 20 px (ours,
           1600 px image) -> distance transform score maps, coarse width 10 px / fine 4 px,
           local line density removed and clipped at 0 (ours)
  search : Eq. 3.1 score (alpha = 0.65 horizontal vs vertical) summed over a sliding window,
           greedy neighbour search coarse -> fine; rotation only with a +-2.5 deg trust region
           (ours, 32-beam LiDAR in a tree-lined scene); confidence = share of projected line
           points on line areas (> 0.3) in the newest frame
Perturbations and corrections are rotations/translations in the camera-time ego frame
(ISO 8855: x forward, y left, z up), parameter vector (tx, ty, tz, roll, pitch, yaw).
"""
import itertools
import numpy as np
import cv2
from sklearn.cluster import DBSCAN
from nusc import read_lidar

ALPHA = 0.65
NB = np.array([s for s in itertools.product((-1, 0, 1), repeat=6) if any(s)], float)  # 3^6 - 1 = 728
_lsd = cv2.createLineSegmentDetector()


# ---------------------------------------------------------------- geometry
def rot_xyz(r, p, y):
    """R = Rz(yaw) Ry(pitch) Rx(roll), ISO 8855 axes."""
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def se3(x):
    M = np.eye(4); M[:3, :3] = rot_xyz(*x[3:]); M[:3, 3] = x[:3]; return M


def to_h(p):
    return np.hstack([p, np.ones((len(p), 1))])


def apply(P, x):
    """Points as a rig with mounting error x sees them (error moves the points in the ego frame)."""
    return (to_h(P) @ se3(x).T)[:, :3] if len(P) else P


def lidar_in_ego_at(d_lidar, d_target):
    """LiDAR sweep d_lidar (sensor frame) -> ego frame at the time of another sample_data."""
    pts = read_lidar(d_lidar['filename'])
    M = np.linalg.inv(d_target['T_e2g']) @ d_lidar['T_e2g'] @ d_lidar['T_s2e']
    return (to_h(pts[:, :3]) @ M.T)[:, :3], pts


def K_and_Tce(cd):
    return np.array(cd['calib']['camera_intrinsic']), np.linalg.inv(cd['T_s2e'])


def project(P, cd, Tpert):
    K, Tce = K_and_Tce(cd)
    pc = (to_h(P) @ (Tce @ Tpert).T)[:, :3]
    ok = pc[:, 2] > 1.0
    uv = pc[:, :2] / np.maximum(pc[:, 2:3], 1e-6) @ K[:2, :2].T + K[:2, 2]
    return uv, ok


# ---------------------------------------------------------------- camera branch
def preprocess(img):
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    return cv2.GaussianBlur(g, (3, 3), 0)


def image_lines(gray):
    segs = _lsd.detect(gray)[0]
    segs = np.zeros((0, 4)) if segs is None else segs.reshape(-1, 4)
    L = np.hypot(segs[:, 2] - segs[:, 0], segs[:, 3] - segs[:, 1])
    return segs, segs[L >= 8], segs[L >= 20]          # all, >= 8 px (book), >= 20 px (kept)


def line_score_map(shape, segs, width):
    m = np.full(shape[:2], 255, np.uint8)
    for x0, y0, x1, y1 in segs:
        cv2.line(m, (int(x0), int(y0)), (int(x1), int(y1)), 0, 1, cv2.LINE_AA)
    d = cv2.distanceTransform((m > 128).astype(np.uint8), cv2.DIST_L2, 3)
    G = np.exp(-(d / width) ** 2).astype(np.float32)
    return np.maximum(G - cv2.blur(G, (61, 61)), 0)


# ---------------------------------------------------------------- LiDAR branch
def range_image(pts, rings=32, cols=1084):
    x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
    r = np.sqrt(x * x + y * y + z * z)
    c = ((np.arctan2(y, x) + np.pi) / (2 * np.pi) * cols).astype(int) % cols
    ring = pts[:, 4].astype(int)
    R = np.zeros((rings, cols), np.float32); I = -np.ones((rings, cols), int)
    order = np.argsort(-r)
    R[ring[order], c[order]] = r[order]; I[ring[order], c[order]] = order
    return R, I


def boundary_points(pts, jump=0.6, rel=0.08):
    """Foreground side of range jumps. Returns (vertical idx, horizontal idx, R, V mask, H mask)."""
    R, I = range_image(pts)
    valid = R > 1.0
    def edge(a, b, va, vb):
        return va & vb & (b - a > np.maximum(jump, rel * a))
    V = np.zeros_like(valid); H = np.zeros_like(valid)
    for s in (1, -1):
        V |= edge(R, np.roll(R, s, 1), valid, np.roll(valid, s, 1))
    for s in (1, -1):
        vn = np.roll(valid, s, 0)
        if s == 1: vn[0] = False
        else: vn[-1] = False
        H |= edge(R, np.roll(R, s, 0), valid, vn)
    H &= ~V
    return I[V & (I >= 0)], I[H & (I >= 0)], R, V, H


def filter_points(P, eps=0.5, kmin=2, min_cluster=4, ground_z=0.25):
    if len(P) == 0: return np.zeros(0, bool)
    keep = P[:, 2] > ground_z
    idx = np.where(keep)[0]
    if len(idx) == 0: return keep
    lab = DBSCAN(eps=eps, min_samples=kmin + 1).fit_predict(P[idx])
    good = np.zeros(len(idx), bool)
    for l in set(lab) - {-1}:
        m = lab == l
        if m.sum() >= min_cluster: good |= m
    keep[idx] = good
    return keep


def shape_filter(P, vertical):
    if len(P) == 0: return np.zeros(0, bool)
    lab = DBSCAN(eps=0.5, min_samples=3).fit_predict(P); keep = np.zeros(len(P), bool)
    for l in set(lab) - {-1}:
        m = lab == l; Q = P[m]; ext = Q.max(0) - Q.min(0); hz = np.hypot(ext[0], ext[1])
        if vertical and ext[2] > 0.8 and hz < 0.8: keep |= m
        if not vertical and hz > 1.0 and ext[2] < 0.5: keep |= m
    return keep


def build_frame(lid, k, cams, read_img):
    """One calibration frame: LiDAR sweep k (+ k-1, k-2) and the nearest CAM_FRONT image.
    Keeps every intermediate result so that each Fig. 3.2 stage can be shown."""
    d = lid[k]
    cd = min(cams, key=lambda c: abs(c['timestamp'] - d['timestamp']))
    if abs(cd['timestamp'] - d['timestamp']) > 30000:
        return None
    sweeps, Vs, Hs = [], [], []
    for j in (k, k - 1, k - 2):
        pe, pts = lidar_in_ego_at(lid[j], cd)
        vi, hi, R, Vm, Hm = boundary_points(pts)
        sweeps.append(pe); Vs.append(pe[vi]); Hs.append(pe[hi])
        if j == k:
            cur = dict(pe=pe, pts=pts, R=R, Vm=Vm, Hm=Hm)
    Vraw, Hraw = np.vstack(Vs), np.vstack(Hs)
    Vf, Hf = Vraw[filter_points(Vraw)], Hraw[filter_points(Hraw)]
    Vf, Hf = Vf[shape_filter(Vf, True)], Hf[shape_filter(Hf, False)]
    Vf, Hf = Vf[np.linalg.norm(Vf, axis=1) < 40], Hf[np.linalg.norm(Hf, axis=1) < 40]
    img = read_img(cd)
    gray = preprocess(img)
    allsegs, segs8, segs = image_lines(gray)
    return dict(k=k, lidar=d, cam=cd, cur=cur, sweeps=sweeps, Vraw=Vraw, Hraw=Hraw, V=Vf, H=Hf,
                img=img, gray=gray, allsegs=allsegs, segs8=segs8, segs=segs,
                G={w: line_score_map(img.shape, segs, w) for w in (4.0, 10.0)})


# ---------------------------------------------------------------- optimisation
def se3_batch(X):
    X = np.asarray(X, float); r, p, y = X[:, 3], X[:, 4], X[:, 5]
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    M = np.zeros((len(X), 4, 4)); M[:, 3, 3] = 1
    M[:, 0, 0] = cy * cp; M[:, 0, 1] = cy * sp * sr - sy * cr; M[:, 0, 2] = cy * sp * cr + sy * sr
    M[:, 1, 0] = sy * cp; M[:, 1, 1] = sy * sp * sr + cy * cr; M[:, 1, 2] = sy * sp * cr - cy * sr
    M[:, 2, 0] = -sp;     M[:, 2, 1] = cp * sr;                M[:, 2, 2] = cp * cr
    M[:, :3, 3] = X[:, :3]
    return M


def score_batch(frames, params, width):
    """Eq. 3.1 summed over the window, for many candidate parameter vectors at once."""
    Ts = se3_batch(params); out = np.zeros(len(Ts))
    for f in frames:
        K, Tce = K_and_Tce(f['cam']); Gm = f['G'][width]; h, w = Gm.shape
        A = np.einsum('ij,bjk->bik', Tce, Ts)[:, :3, :]
        for P, wt in ((f['H'], ALPHA), (f['V'], 1 - ALPHA)):
            if len(P) == 0: continue
            pc = np.einsum('bij,nj->bni', A, to_h(P))
            z = pc[..., 2]; ok = z > 1.0; zz = np.where(ok, z, 1.0)
            u = (K[0, 0] * pc[..., 0] / zz + K[0, 2]).astype(int)
            v = (K[1, 1] * pc[..., 1] / zz + K[1, 2]).astype(int)
            inb = ok & (u >= 0) & (u < w) & (v >= 0) & (v < h)
            out += wt * (Gm[np.clip(v, 0, h - 1), np.clip(u, 0, w - 1)] * inb).sum(1) / len(P)
    return out


def search(frames, x0, coarse=(0.03, np.radians(0.3)), fine=(0.01, np.radians(0.06)), iters=40,
           rot_only=True, trust=np.radians(2.5)):
    """Greedy neighbour search, coarse (width 10 px) then fine (width 4 px).
    Returns x, final score, trace = [(stage, iteration, score)] incl. the start score of each stage."""
    x = np.array(x0, float); x_start = x.copy(); trace = []
    for stage, ((st, sr), width) in enumerate(((coarse, 10.0), (fine, 4.0))):
        step = np.array([0 if rot_only else st] * 3 + [sr] * 3)
        best = score_batch(frames, [x], width)[0]; trace.append((stage, 0, float(best)))
        for it in range(1, iters + 1):
            cand = x + NB * step
            cand = cand[np.all(np.abs(cand[:, 3:] - x_start[3:]) <= trust, 1)]
            if rot_only: cand = np.unique(cand, axis=0)
            sc = score_batch(frames, cand, width)
            better = np.where(sc > best + 1e-9)[0]
            if len(better) == 0: break
            j = better[0]; x, best = cand[j], sc[j]; trace.append((stage, it, float(best)))
    return x, float(best), trace


def confidence(f, x, width=4.0, thr=0.3):
    tot = on = 0; Gm = f['G'][width]; h, w = Gm.shape
    for P in (f['H'], f['V']):
        if len(P) == 0: continue
        uv, ok = project(P, f['cam'], se3(x))
        u, v = uv[ok, 0].astype(int), uv[ok, 1].astype(int)
        inb = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        tot += inb.sum(); on += (Gm[v[inb], u[inb]] > thr).sum()
    return on / max(tot, 1)
