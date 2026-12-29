"""Export the "Extrinsic calibration" tab data for FusionInspector.

Runs the online line-based LiDAR-camera calibration of the book (Section 3.2, Fig. 3.2) on the
inspector scene (nuScenes scene-0796, LIDAR_TOP + CAM_FRONT) and writes, per calibration update,
one JPEG atlas with the twelve Fig. 3.2 stage pictures plus a JSON file that maps every 50 ms
fusion cycle to the newest update available at that cycle:

    Data/Calibration/calib_data.json            format "FusionInspector/calib-1"
    Data/Calibration/calib_0000.jpg ...         2560 x 1080 atlas, 4 x 3 cells of 640 x 360

Atlas cells (row, column):
    L1 Point cloud      L2 Local mapping     L3 Feature extraction   L4 Filtration       (LiDAR)
    C1 Image            C2 Preprocessing     C3 Line extraction      C4 Filtration       (camera)
    O1 Score map +      O2 Adaptive          E1 Calibrated           E2 Calibration
       start estimate      optimization         extrinsics              history

Scenario (--inject book, default): nuScenes extrinsics are correct, so a mounting error is injected
the way the book's online experiments do it: 1 deg on roll, pitch and yaw from the start, then
+-0.5 deg on a random axis every --step-every updates. The estimate starts at "no error" and each
update searches from the previous estimate; the candidate is applied only if it raises the
window score by >= --gate (5 %). --inject none runs on the true extrinsics (the
estimate should stay near 0).

Usage (from the repo root, nuScenes v1.0-mini under NUSC_ROOT):
    set NUSC_ROOT=C:/data/nuscenes
    python Tools/export_calib.py --out Data/Calibration
"""
import argparse, json, os, sys, time
import numpy as np
import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from nusc import Scene, DATA          # noqa: E402
import calib_lines as cl               # noqa: E402

CW, CH = 640, 360                     # atlas cell
BG = (24, 20, 16)                     # BGR, close to the inspector background
WHITE, DIM = (235, 235, 235), (150, 150, 150)
RED, GREEN, AMBER, CYAN = (76, 73, 242), (60, 170, 20), (18, 127, 199), (200, 200, 0)
AXC = {'roll': (90, 90, 245), 'pitch': (90, 200, 90), 'yaw': (245, 160, 60)}   # BGR per axis
FONT = cv2.FONT_HERSHEY_SIMPLEX

STAGES = [  # key, title, branch, Fig. 3.2 block, tooltip
    ('L1', 'Point cloud', 'lidar', 'Point clouds',
     'Current LIDAR_TOP sweep in the ego frame at camera time, bird\'s-eye view, colour = height.'),
    ('L2', 'Local mapping', 'lidar', 'Local mapping',
     'Current + 2 previous sweeps merged with the ego poses (stand-in for NDT): denser line structure.'),
    ('L3', 'Feature extraction', 'lidar', 'Feature extraction',
     'Range image of the current sweep (front +-90 deg): range jumps along a ring give vertical-line points (green), across rings horizontal-line points (red).'),
    ('L4', 'Filtration', 'lidar', 'Filtration',
     'Isolated points, small clusters and ground removed, then pole-like (vertical) / wide-flat (horizontal) shape filter, range < 40 m.'),
    ('C1', 'Image', 'camera', 'Image',
     'CAM_FRONT image nearest to the LiDAR sweep.'),
    ('C2', 'Preprocessing', 'camera', 'Preprocessing',
     'Grayscale and 3x3 Gaussian blur.'),
    ('C3', 'Line extraction', 'camera', 'Line extraction',
     'LSD line segments: all (grey), >= 8 px (amber, book threshold).'),
    ('C4', 'Filtration', 'camera', 'Filtration',
     'Segments >= 20 px kept; coarse score map = distance transform, width 10 px, local density removed.'),
    ('O1', 'Score map + start estimate', 'optimization', 'Adaptive optimization',
     'Fine score map (width 4 px) over the image with the line points projected with the previous estimate (start of this update).'),
    ('O2', 'Adaptive optimization', 'optimization', 'Adaptive optimization',
     'Eq. 3.1 window score per accepted step: coarse search (width 10 px, 0.3 deg steps), then fine (width 4 px, 0.06 deg).'),
    ('E1', 'Calibrated extrinsics', 'output', 'Calibrated extrinsics',
     'Line points projected with the new estimate: they should sit on the image lines.'),
    ('E2', 'Calibration history', 'output', 'Calibrated extrinsics',
     'Injected mounting error (dark) and estimated error (bright) for roll, pitch, yaw up to this update.'),
]
DIAGRAM = [
    {'title': 'LiDAR branch', 'stages': ['L1', 'L2', 'L3', 'L4']},
    {'title': 'Camera branch', 'stages': ['C1', 'C2', 'C3', 'C4']},
    {'title': 'Adaptive optimization', 'stages': ['O1', 'O2']},
    {'title': 'Calibrated extrinsics', 'stages': ['E1', 'E2']},
]


def cell_rect(key):
    i = [s[0] for s in STAGES].index(key)
    return [(i % 4) * CW, (i // 4) * CH, CW, CH]


# ---------------------------------------------------------------- drawing helpers
def text(im, s, org, scale=0.5, col=WHITE, th=1):
    for dx, dy in ((1, 1), (-1, 1), (1, -1), (-1, -1)):          # dark halo, same glyph advance
        cv2.putText(im, s, (org[0] + dx, org[1] + dy), FONT, scale, (0, 0, 0), th, cv2.LINE_AA)
    cv2.putText(im, s, org, FONT, scale, col, th, cv2.LINE_AA)


def title(im, key, sub=''):
    t = [s for s in STAGES if s[0] == key][0]
    cv2.rectangle(im, (0, 0), (CW, 24), (0, 0, 0), -1)
    text(im, f'{key}  {t[1]}', (8, 17), 0.55, WHITE, 1)
    if sub:
        (w, _), _ = cv2.getTextSize(sub, FONT, 0.45, 1)
        text(im, sub, (CW - w - 8, 17), 0.45, DIM)


def fit_image(img):
    return cv2.resize(img, (CW, CH), interpolation=cv2.INTER_AREA)


S_BEV = CW / 60.0                     # BEV: x in [-5, 55] m to the right, y in [-16.9, 16.9] m


def bev_uv(P):
    return np.c_[(P[:, 0] + 5) * S_BEV, CH / 2 + 12 - P[:, 1] * S_BEV].astype(int)


def bev_base(cd):
    im = np.full((CH, CW, 3), BG, np.uint8)
    for x in range(0, 56, 10):
        u = int((x + 5) * S_BEV); cv2.line(im, (u, 24), (u, CH), (45, 45, 45), 1)
        text(im, f'{x} m', (u + 3, CH - 6), 0.35, DIM)
    # CAM_FRONT field of view wedge
    K = np.array(cd['calib']['camera_intrinsic']); half = np.arctan(800 / K[0, 0])
    o = bev_uv(np.array([[cd['T_s2e'][0, 3], cd['T_s2e'][1, 3], 0]]))[0]
    for s in (1, -1):
        e = bev_uv(np.array([[cd['T_s2e'][0, 3] + 60, cd['T_s2e'][1, 3] + s * 60 * np.tan(half), 0]]))[0]
        cv2.line(im, tuple(o), tuple(e), (70, 70, 70), 1, cv2.LINE_AA)
    cv2.circle(im, tuple(bev_uv(np.zeros((1, 3)))[0]), 4, WHITE, -1)
    return im


def dots(im, uv, col, r=1):
    h, w = im.shape[:2]
    m = (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 24) & (uv[:, 1] < h)
    uv = uv[m]
    if r <= 1:
        im[uv[:, 1], uv[:, 0]] = col
    else:
        for u, v in uv: cv2.circle(im, (int(u), int(v)), r, col, -1, cv2.LINE_AA)


def project_overlay(base, f, x, r=3):
    """Line points of the (disturbed) frame f projected with parameters x, on a 640x360 base."""
    im = base.copy(); sx = CW / f['img'].shape[1]; sy = CH / f['img'].shape[0]
    for P, col in ((f['H'], RED), (f['V'], GREEN)):
        if len(P) == 0: continue
        uv, ok = cl.project(P, f['cam'], cl.se3(x))
        uv = uv[ok] * [sx, sy]
        dots(im, uv.astype(int), col, r)
    return im


def plot_axes(im, rect, xlim, ylim, xlabel, ylabel, yticks):
    x0, y0, w, h = rect
    cv2.rectangle(im, (x0, y0), (x0 + w, y0 + h), (70, 70, 70), 1)
    for yt in yticks:
        v = int(y0 + h - (yt - ylim[0]) / (ylim[1] - ylim[0]) * h)
        cv2.line(im, (x0, v), (x0 + w, v), (45, 45, 45), 1)
        text(im, f'{yt:g}', (x0 - 38, v + 4), 0.38, DIM)
    text(im, xlabel, (x0 + w - 8 * len(xlabel), y0 + h + 22), 0.4, DIM)
    text(im, ylabel, (x0, y0 - 6), 0.4, DIM)
    def to_px(xs, ys):
        xs, ys = np.asarray(xs, float), np.asarray(ys, float)
        u = x0 + (xs - xlim[0]) / (xlim[1] - xlim[0]) * w
        v = y0 + h - (np.clip(ys, ylim[0], ylim[1]) - ylim[0]) / (ylim[1] - ylim[0]) * h
        return np.c_[u, v].astype(np.int32)
    return to_px


# ---------------------------------------------------------------- the twelve cells
def render_atlas(f, wfr, x_prev, x_new, trace, hist, info):
    A = np.full((3 * CH, 4 * CW, 3), BG, np.uint8)
    def put(key, im):
        x0, y0, _, _ = cell_rect(key); A[y0:y0 + CH, x0:x0 + CW] = im

    cur = f['cur']; cd = f['cam']
    # L1 point cloud
    im = bev_base(cd); pe = cur['pe']
    z = np.clip((pe[:, 2] + 1.5) / 5.0, 0, 1)
    cols = cv2.applyColorMap((z * 255).astype(np.uint8).reshape(-1, 1), cv2.COLORMAP_TURBO).reshape(-1, 3)
    uv = bev_uv(pe); m = (uv[:, 0] >= 0) & (uv[:, 0] < CW) & (uv[:, 1] >= 24) & (uv[:, 1] < CH)
    im[uv[m, 1], uv[m, 0]] = cols[m]
    title(im, 'L1', f'{len(pe)} points, sweep {f["k"]}'); put('L1', im)
    # L2 local mapping
    im = bev_base(cd)
    for P, col in zip(f['sweeps'][::-1], ((150, 60, 200), (200, 160, 0), (235, 235, 235))):
        dots(im, bev_uv(P), col)
    title(im, 'L2', f'3 sweeps: {sum(len(p) for p in f["sweeps"])} points')
    text(im, 'white = current, cyan = k-1, magenta = k-2 (ego poses)', (8, 44), 0.4, DIM); put('L2', im)
    # L3 feature extraction: range image (front +-90 deg) and boundary marks
    im = np.full((CH, CW, 3), BG, np.uint8)
    R, Vm, Hm = cur['R'], cur['Vm'], cur['Hm']
    pts = cur['pts']; ring = pts[:, 4].astype(int)
    el = np.arctan2(pts[:, 2], np.hypot(pts[:, 0], pts[:, 1]))
    flip_v = np.mean(el[ring == ring.min()]) < np.mean(el[ring == ring.max()])   # top row = highest beam
    def view(a):
        a = a[:, 271:813][:, ::-1]                       # front +-90 deg, left of the car on the left
        return a[::-1] if flip_v else a
    Rv = view(R); Vv = view(Vm); Hv = view(Hm)
    rc = cv2.applyColorMap((np.clip(Rv / 50, 0, 1) * 255).astype(np.uint8), cv2.COLORMAP_VIRIDIS)
    rc[Rv <= 0] = (30, 30, 30)
    top = cv2.resize(rc, (CW, 150), interpolation=cv2.INTER_NEAREST)
    mk = np.full(Rv.shape + (3,), 60, np.uint8); mk[Rv <= 0] = 25
    mk[Hv] = RED; mk[Vv] = GREEN
    bot = cv2.resize(mk, (CW, 150), interpolation=cv2.INTER_NEAREST)
    top = cv2.resize(top, (CW, 140), interpolation=cv2.INTER_NEAREST); bot = cv2.resize(bot, (CW, 140), interpolation=cv2.INTER_NEAREST)
    im[46:186] = top; im[214:354] = bot
    text(im, 'range image, current sweep, front +-90 deg (colour = range 0-50 m)', (8, 40), 0.4, WHITE)
    text(im, f'range jumps: vertical-line {int(Vm.sum())} (green), horizontal-line {int(Hm.sum())} (red)', (8, 208), 0.4, WHITE)
    title(im, 'L3', f'3 sweeps: {len(f["Vraw"])} V + {len(f["Hraw"])} H'); put('L3', im)
    # L4 filtration
    im = bev_base(cd)
    dots(im, bev_uv(np.vstack([f['Vraw'], f['Hraw']])), (90, 90, 90))
    dots(im, bev_uv(f['H']), RED, 2); dots(im, bev_uv(f['V']), GREEN, 2)
    title(im, 'L4', f'kept {len(f["V"])} V + {len(f["H"])} H')
    text(im, 'grey = removed, red = horizontal, green = vertical', (8, 44), 0.4, DIM); put('L4', im)
    # C1 image
    im = fit_image(f['img']); title(im, 'C1', f'CAM_FRONT, dt to LiDAR {info["dt_ms"]:+.0f} ms'); put('C1', im)
    # C2 preprocessing
    im = cv2.cvtColor(fit_image(f['gray']), cv2.COLOR_GRAY2BGR); title(im, 'C2', 'gray + Gaussian 3x3'); put('C2', im)
    # C3 line extraction
    sx = CW / f['img'].shape[1]
    im = (fit_image(f['img']) * 0.35).astype(np.uint8)
    for s, col, th in ((f['allsegs'], (120, 120, 120), 1), (f['segs8'], AMBER, 1)):
        for x0, y0, x1, y1 in s * sx:
            cv2.line(im, (int(x0), int(y0)), (int(x1), int(y1)), col, th, cv2.LINE_AA)
    title(im, 'C3', f'LSD {len(f["allsegs"])} segments, {len(f["segs8"])} >= 8 px'); put('C3', im)
    # C4 filtration + coarse score map
    G = fit_image((np.clip(f['G'][10.0] / max(f['G'][10.0].max(), 1e-6), 0, 1) * 255).astype(np.uint8))
    im = cv2.cvtColor(G, cv2.COLOR_GRAY2BGR)
    for x0, y0, x1, y1 in f['segs'] * sx:
        cv2.line(im, (int(x0), int(y0)), (int(x1), int(y1)), CYAN, 1, cv2.LINE_AA)
    title(im, 'C4', f'{len(f["segs"])} segments >= 20 px, coarse map w=10 px'); put('C4', im)
    # O1 fine map + projection with the previous estimate
    Gf = fit_image((np.clip(wfr[-1]['G'][4.0] / max(wfr[-1]['G'][4.0].max(), 1e-6), 0, 1) * 255).astype(np.uint8))
    base = (fit_image(f['img']) * 0.4 + cv2.cvtColor(Gf, cv2.COLOR_GRAY2BGR) * 0.6).astype(np.uint8)
    im = project_overlay(base, wfr[-1], x_prev)
    title(im, 'O1', f'start: residual {info["start_err_txt"]}'); put('O1', im)
    # O2 score per accepted step
    im = np.full((CH, CW, 3), BG, np.uint8)
    sc = np.array([t[2] for t in trace]); st = np.array([t[0] for t in trace])
    ylo, yhi = float(sc.min()), float(sc.max()); pad = max((yhi - ylo) * 0.15, 1e-3)
    ylim = (ylo - pad, yhi + pad); yt = np.round(np.linspace(ylim[0], ylim[1], 4), 3)
    tp = plot_axes(im, (70, 50, 540, 240), (0, max(len(trace) - 1, 1)), ylim, 'accepted step', 'window score (Eq. 3.1)', yt)
    pts_ = tp(np.arange(len(sc)), sc)
    for s_, col in ((0, AMBER), (1, CYAN)):
        idx = np.where(st == s_)[0]
        if len(idx): cv2.polylines(im, [pts_[idx]], False, col, 2, cv2.LINE_AA)
        for i in idx: cv2.circle(im, tuple(pts_[i]), 3, col, -1)
    text(im, f'coarse (w=10 px, 0.3 deg): {info["it_coarse"]} steps', (70, 322), 0.42, AMBER)
    text(im, f'fine (w=4 px, 0.06 deg): {info["it_fine"]} steps', (70, 342), 0.42, CYAN)
    text(im, f'window {info["win_n"]}/{info["win"]} frames, 26 rotation neighbours, trust +-2.5 deg', (330, 322), 0.38, DIM)
    title(im, 'O2', f'score {sc[0]:.3f} -> {sc[-1]:.3f}'); put('O2', im)
    # E1 projection with the new estimate
    base = (fit_image(f['img']) * 0.55).astype(np.uint8)
    im = project_overlay(base, wfr[-1], x_new)
    title(im, 'E1', f'residual {info["new_err_txt"]}')
    e = np.degrees(-x_new[3:])
    text(im, f'estimated mounting error: roll {e[0]:+.2f}  pitch {e[1]:+.2f}  yaw {e[2]:+.2f} deg', (8, 46), 0.45, WHITE)
    text(im, f'confidence {info["conf"]:.2f}', (8, 68), 0.45, WHITE)
    if info['accepted']:
        text(im, f'candidate APPLIED (score {100 * info["gain"]:+.1f} %)', (8, 90), 0.45, (80, 220, 80))
    else:
        text(im, f'candidate rejected (score {100 * info["gain"]:+.1f} % < {100 * info["gate"]:g} %): extrinsics kept', (8, 90), 0.45, (60, 180, 255))
    put('E1', im)
    # E2 history
    im = np.full((CH, CW, 3), BG, np.uint8)
    th = np.array([h[0] for h in hist]); tr = np.degrees(np.array([h[1] for h in hist])); es = np.degrees(np.array([h[2] for h in hist]))
    lim = max(2.5, float(np.abs(np.r_[tr.ravel(), es.ravel()]).max()) + 0.3)
    tp = plot_axes(im, (70, 50, 540, 250), (0, info['t_end']), (-lim, lim), 't [s]', 'mounting error [deg]',
                   [v for v in (-3, -2, -1, 0, 1, 2, 3) if abs(v) < lim])
    for j, ax in enumerate(('roll', 'pitch', 'yaw')):
        if info['inject'] != 'none':
            dim = tuple(int(c * 0.5) for c in AXC[ax])
            cv2.polylines(im, [tp(th, tr[:, j])], False, dim, 2, cv2.LINE_AA)
        cv2.polylines(im, [tp(th, es[:, j])], False, AXC[ax], 3, cv2.LINE_AA)
        text(im, ax, (70 + j * 70, 335), 0.45, AXC[ax])
    u = tp([th[-1]], [0])[0][0]; cv2.line(im, (u, 50), (u, 300), WHITE, 1)
    text(im, 'dark = injected, bright = estimated', (300, 335), 0.4, DIM)
    title(im, 'E2', f'update {info["u"]}, t = {th[-1]:.2f} s'); put('E2', im)
    return A


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='Data/Calibration')
    ap.add_argument('--every', type=int, default=4, help='one calibration update every N LiDAR sweeps (4 = 5 Hz)')
    ap.add_argument('--window', type=int, default=9, help='sliding window [updates] (book: 3)')
    ap.add_argument('--inject', choices=('book', 'none'), default='book')
    ap.add_argument('--step-every', type=int, default=20, help='updates between injected 0.5 deg steps')
    ap.add_argument('--seed', type=int, default=3)
    ap.add_argument('--gate', type=float, default=0.05, help='min. relative fine-map score gain to apply a candidate')
    ap.add_argument('--quality', type=int, default=80)
    ap.add_argument('--cycles', type=int, default=393, help='fusion cycles of the inspector data')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    S = Scene(); lid = S.ch['LIDAR_TOP']; cams = S.ch['CAM_FRONT']
    # Same 50 ms tick as Tools/run20.py: first tick = first sensor time stamp rounded up to 50 ms;
    # inspector time t = tick - first tick + 0.05 s, cycle k at t = 0.05 k.
    T0 = np.ceil(min(d['timestamp'] for v in S.ch.values() for d in v) * 1e-6 / 0.05) * 0.05
    rel = lambda ts: ts * 1e-6 - T0 + 0.05
    read_img = lambda d: cv2.imread(DATA + d['filename'])

    rng = np.random.default_rng(a.seed)
    truth = np.zeros(6)
    if a.inject == 'book': truth[3:] = np.radians(1.0)
    est = np.zeros(6); window = []; hist = []; updates = []; t_start = time.time()
    t_end = a.cycles * 0.05
    for k in range(4, len(lid), a.every):
        f = cl.build_frame(lid, k, cams, read_img)
        if f is None: continue
        u = len(updates)
        if a.inject == 'book' and u > 0 and u % a.step_every == 0:
            truth[3 + rng.integers(3)] += np.radians(0.5) * rng.choice([-1, 1])
        window.append(f); window = window[-a.window:]
        if len(window) < a.window: continue                  # wait until the window is full
        # the disturbed rig sees the line points moved by the mounting error
        wfr = [dict(g, H=cl.apply(g['H'], truth), V=cl.apply(g['V'], truth)) for g in window]
        x_prev = est.copy()
        x_cand, best, trace = cl.search(wfr, x_prev)
        # Acceptance gate (ours): online calibration is a monitor, not a constant correction. The
        # candidate replaces the current extrinsics only if it raises the fine-map window score by
        # >= --gate; otherwise window-to-window noise makes the estimate random-walk (roll drifted
        # by > 10 deg without the gate on this scene).
        s_cur, s_cand = cl.score_batch(wfr, [x_prev, x_cand], 4.0)
        gain = s_cand / max(s_cur, 1e-9) - 1.0
        accepted = bool(np.any(np.abs(x_cand - x_prev) > 1e-12)) and gain >= a.gate
        x_new = x_cand if accepted else x_prev
        conf = cl.confidence(wfr[-1], x_new)
        est = x_new
        err_prev = np.degrees(x_prev[3:] + truth[3:]); err_new = np.degrees(x_new[3:] + truth[3:])  # ideal x = -truth
        t_l, t_c = rel(f['lidar']['timestamp']), rel(f['cam']['timestamp'])
        t_avail = max(t_l, t_c)
        hist.append((t_avail, truth[3:].copy(), -x_new[3:].copy()))
        it_c = sum(1 for s in trace if s[0] == 0) - 1; it_f = sum(1 for s in trace if s[0] == 1) - 1
        fmt = lambda e: f'r {e[0]:+.2f} p {e[1]:+.2f} y {e[2]:+.2f} deg'
        info = dict(u=len(updates), dt_ms=(f['cam']['timestamp'] - f['lidar']['timestamp']) / 1000, win=a.window,
                    win_n=len(window), it_coarse=it_c, it_fine=it_f, conf=conf, inject=a.inject, t_end=t_end,
                    start_err_txt=fmt(err_prev), new_err_txt=fmt(err_new), accepted=accepted, gain=gain, gate=a.gate)
        A = render_atlas(f, wfr, x_prev, x_new, trace, hist, info)
        n_acc = sum(1 for up in updates if up['accepted']) + int(accepted)
        name = f'calib_{len(updates):04d}.jpg'
        cv2.imwrite(os.path.join(a.out, name), A, [cv2.IMWRITE_JPEG_QUALITY, a.quality])

        K, Tce = cl.K_and_Tce(f['cam'])
        Tcal = Tce @ cl.se3(x_new)                           # calibrated ego -> camera
        d3 = lambda v: f'{v[0]:+.3f} / {v[1]:+.3f} / {v[2]:+.3f}'
        rows = [
            ['Input', 'LiDAR sweep (LIDAR_TOP)', f'#{k}  t = {t_l:.3f} s'],
            ['Input', 'Camera image (CAM_FRONT)', f't = {t_c:.3f} s  (dt {info["dt_ms"]:+.0f} ms)'],
            ['Input', 'Result available at', f't = {t_avail:.3f} s'],
            ['L1', 'Points in current sweep', str(len(f['cur']['pe']))],
            ['L2', 'Points after local mapping (3 sweeps)', str(sum(len(p) for p in f['sweeps']))],
            ['L3', 'Range-jump points vertical / horizontal', f'{len(f["Vraw"])} / {len(f["Hraw"])}'],
            ['L4', 'Kept line points vertical / horizontal', f'{len(f["V"])} / {len(f["H"])}'],
            ['C1', 'Image size', f'{f["img"].shape[1]} x {f["img"].shape[0]} px'],
            ['C3', 'LSD segments all / >= 8 px', f'{len(f["allsegs"])} / {len(f["segs8"])}'],
            ['C4', 'Segments kept (>= 20 px)', str(len(f['segs']))],
            ['O', 'Sliding window', f'{len(window)} of {a.window} updates'],
            ['O', 'Window score coarse map (w 10 px) start -> end', f'{trace[0][2]:.4f} -> {[s for s in trace if s[0] == 0][-1][2]:.4f}'],
            ['O', 'Window score fine map (w 4 px) start -> end', f'{[s for s in trace if s[0] == 1][0][2]:.4f} -> {best:.4f}'],
            ['O', 'Accepted steps coarse / fine', f'{it_c} / {it_f}'],
            ['O', 'Fine-map score: current -> candidate', f'{s_cur:.4f} -> {s_cand:.4f}  ({100 * gain:+.1f} %)'],
            ['O', f'Decision (gate {100 * a.gate:g} % score gain)', 'APPLIED: extrinsics updated' if accepted else 'kept current extrinsics'],
            ['O', 'Updates applied so far', f'{n_acc} of {len(updates) + 1}'],
            ['E', 'Correction roll / pitch / yaw [deg]', d3(np.degrees(x_new[3:]))],
            ['E', 'Estimated mounting error r / p / y [deg]', d3(np.degrees(-x_new[3:]))],
        ]
        if a.inject == 'book':
            rows += [['E', 'Injected mounting error r / p / y [deg]', d3(np.degrees(truth[3:]))],
                     ['E', 'Residual error r / p / y [deg]', d3(err_new)]]
        else:
            rows += [['E', 'Residual vs nuScenes extrinsics r / p / y [deg]', d3(err_new)]]
        rows += [['E', 'Confidence (share of points on lines)', f'{conf:.2f}']]
        rows += [['E', f'T_cam<-ego row {r + 1}', '  '.join(f'{v:+.4f}' for v in Tcal[r])] for r in range(3)]
        updates.append(dict(t=round(t_avail, 4), image=name, k=k, rows=rows, accepted=accepted,
                            est_deg=np.round(np.degrees(-x_new[3:]), 4).tolist(),
                            truth_deg=np.round(np.degrees(truth[3:]), 4).tolist(),
                            residual_deg=np.round(err_new, 4).tolist(), confidence=round(conf, 4)))
        print(f'update {len(updates) - 1:3d} sweep {k:3d} t {t_avail:6.2f}  residual {fmt(err_new)}  conf {conf:.2f}  '
              f'steps {it_c}/{it_f}  gain {100 * gain:+5.1f} % {"APPLIED" if accepted else "kept"}  {time.time() - t_start:.0f} s', flush=True)

    # cycle -> newest update available at the end of that cycle (-1: none yet)
    cyc = []
    for c in range(1, a.cycles + 1):
        t = 0.05 * c; j = -1
        for i, up in enumerate(updates):
            if up['t'] <= t + 1e-6: j = i
        cyc.append(j)
    res = np.array([u_['residual_deg'] for u_ in updates])
    out = {
        'format': 'FusionInspector/calib-1',
        'scene': 'nuScenes v1.0-mini scene-0796',
        'title': 'Online LiDAR-camera extrinsic calibration (book Section 3.2, Fig. 3.2)',
        'method': (f'Line-based, targetless: LIDAR_TOP (3 merged sweeps) vs CAM_FRONT, Eq. 3.1 score, alpha {cl.ALPHA}, '
                   f'window {a.window} updates (~{20 / a.every:g} Hz), greedy coarse-to-fine rotation search, '
                   f'candidate applied only if the window score rises >= {100 * a.gate:g} %. '
                   + ('Injected mounting error: 1 deg on roll/pitch/yaw, +-0.5 deg steps every '
                      f'{a.step_every * a.every * 0.05:g} s.' if a.inject == 'book' else 'No injected error.')
                   + f' Mean |residual| r/p/y: {np.abs(res).mean(0)[0]:.2f} / {np.abs(res).mean(0)[1]:.2f} / {np.abs(res).mean(0)[2]:.2f} deg.'),
        'atlas_size': [4 * CW, 3 * CH], 'cell_size': [CW, CH],
        'stages': [dict(key=s[0], title=s[1], branch=s[2], block=s[3], tip=s[4], rect=cell_rect(s[0])) for s in STAGES],
        'diagram': DIAGRAM, 'default_stage': 'E1',
        'first_cycle': 1, 'cycle_update': cyc, 'updates': updates,
    }
    json.dump(out, open(os.path.join(a.out, 'calib_data.json'), 'w'), indent=1,
              default=lambda o: o.item() if hasattr(o, 'item') else str(o))
    print('updates', len(updates), 'mean |residual| deg', np.abs(res).mean(0).round(2), 'written to', a.out)


if __name__ == '__main__':
    main()
