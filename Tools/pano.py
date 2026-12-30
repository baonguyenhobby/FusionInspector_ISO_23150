"""360 deg surround panorama of the 6 nuScenes cameras, used by render20.py.

Cylindrical stitch around the ego vehicle (rotation-only model: every camera is treated as if it sat at
the same point, so close objects can show small seams where two cameras overlap). The 360 deg strip is
split into two rows of 180 deg that read like a line of text:
    row 1  azimuth +90 (left)  ->   0 (front)  ->  -90 (right)
    row 2  azimuth +90 (left)  -> 180 (rear)   ->  -90 (right)   (directly below row 1; mirror view, like a rear-view mirror:
           the left side of the car is on the left in both rows, so the rear images appear mirrored)
Azimuth/elevation in the ego frame (ISO 8855: x forward, y left, z up, azimuth counter-clockwise).
"""
import numpy as np
import cv2

# Fused-object / YOLO class colours of the video (BGR)
COL = {'PMOCT_Car': (0, 165, 255), 'PMOCT_Truck': (0, 90, 255), 'PMOCT_Bus': (40, 40, 230), 'PMOCT_OtherVehicle': (225, 225, 225),
       'PMOCT_Pedestrian': (255, 170, 80), 'PMOCT_Bicycle': (255, 110, 190), 'PMOCT_Motorbike': (255, 110, 190)}

PW = 800                        # panel width (the CAM_FRONT tile of the video was 800 x 450)
PPD = PW / 180.0                # pixels per degree, same horizontally and vertically (no stretch)
EL_TOP, EL_BOT = 18.0, -16.0    # elevation band that all 6 cameras cover all the way round [deg]
RH = int(round((EL_TOP - EL_BOT) * PPD))   # row height (151 px)
HEAD = 20                       # caption line
ROW_Y = (HEAD, HEAD + RH)       # rows touch: one continuous view, front half above rear half
PH = HEAD + 2 * RH              # panel height (322 px)
SRC_SCALE = 0.25                # cameras are resampled from 1/4 size (about 5.5 px/deg, close to PPD)
TXT = 1.0                       # text and line scale of captions, labels and boxes
CAMS = ['CAM_FRONT_LEFT', 'CAM_FRONT', 'CAM_FRONT_RIGHT', 'CAM_BACK_RIGHT', 'CAM_BACK', 'CAM_BACK_LEFT']


def configure(pw, el_top, el_bot, src_scale, txt=1.0, head=20):
    """Other panel size / elevation band than the nuScenes default above (used by the TruckScenes video). Call before creating a Rig."""
    global PW, PPD, EL_TOP, EL_BOT, RH, HEAD, ROW_Y, PH, SRC_SCALE, TXT
    PW, EL_TOP, EL_BOT, SRC_SCALE, TXT, HEAD = pw, el_top, el_bot, src_scale, txt, head
    PPD = PW / 180.0; RH = int(round((EL_TOP - EL_BOT) * PPD)); ROW_Y = (HEAD, HEAD + RH); PH = HEAD + 2 * RH


def row_az(row, x):
    """Azimuth [deg] of panel column x in a row."""
    return 90.0 - x / PPD if row == 0 else 90.0 + x / PPD


def az_to_rowx(az):
    """(row, x) of an azimuth [deg]."""
    az = (az + 180.0) % 360.0 - 180.0
    if -90.0 <= az <= 90.0:
        return 0, (90.0 - az) * PPD
    a = az % 360.0                              # 90 .. 270
    return 1, (a - 90.0) * PPD


def el_to_y(row, el):
    return ROW_Y[row] + (EL_TOP - el) * PPD


class Rig:
    """Camera model per channel: K (full resolution) and R (camera -> ego)."""
    def __init__(self, cams):
        self.cams = cams    # name -> dict(K=3x3, R=3x3, w, h)
        self._maps = None

    def maps(self):
        """Remap tables (per camera, per row) from the panel to 1/4-size camera images, with blend weights."""
        if self._maps is not None:
            return self._maps
        self._maps = {}
        xs = np.arange(PW, dtype=np.float32) + 0.5
        ys = np.arange(RH, dtype=np.float32) + 0.5
        X, Y = np.meshgrid(xs, ys)
        for row in (0, 1):
            az = np.radians(row_az(row, X)); el = np.radians(EL_TOP - Y / PPD)
            d = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], -1)   # ego rays
            for name, c in self.cams.items():
                dc = d @ c['R']                         # ego -> camera (R is camera -> ego)
                z = dc[..., 2]
                ok = z > 0.05
                zz = np.where(ok, z, 1.0)
                u = (c['K'][0, 0] * dc[..., 0] / zz + c['K'][0, 2]) * SRC_SCALE
                v = (c['K'][1, 1] * dc[..., 1] / zz + c['K'][1, 2]) * SRC_SCALE
                w, h = c['w'] * SRC_SCALE, c['h'] * SRC_SCALE
                inside = ok & (u >= 0) & (u < w - 1) & (v >= 0) & (v < h - 1)
                # feathered weight: distance to the image border (left/right), so overlaps blend smoothly
                wt = np.where(inside, np.clip(np.minimum(u, w - 1 - u) / (0.12 * w), 0, 1), 0).astype(np.float32)
                if 'az' in c:                           # optional azimuth window (lo, hi) [deg]: cameras far apart must not be blended
                    a = (np.degrees(az) + 180) % 360 - 180; wt = wt * np.clip((a - c['az'][0]) / 2, 0, 1) * np.clip((c['az'][1] - a) / 2, 0, 1); wt = wt.astype(np.float32)
                self._maps[(row, name)] = (u.astype(np.float32), v.astype(np.float32), wt)
        return self._maps

    def compose(self, images):
        """images: name -> BGR image (full resolution). Returns the PW x PH panel without overlays."""
        panel = np.full((PH, PW, 3), 12, np.uint8)
        small = {n: im if SRC_SCALE == 1 else cv2.resize(im, None, fx=SRC_SCALE, fy=SRC_SCALE, interpolation=cv2.INTER_AREA) for n, im in images.items()}
        for row in (0, 1):
            acc = np.zeros((RH, PW, 3), np.float32); wsum = np.zeros((RH, PW), np.float32)
            for n, im in small.items():
                if (row, n) not in self.maps(): continue
                u, v, wt = self.maps()[(row, n)]
                if not wt.any(): continue
                cols = np.flatnonzero(wt.any(0)); a, b = cols[0], cols[-1] + 1     # only the columns this camera covers
                s = cv2.remap(im, u[:, a:b], v[:, a:b], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
                acc[:, a:b] += s.astype(np.float32) * wt[:, a:b, None]; wsum[:, a:b] += wt[:, a:b]
            out = np.where(wsum[..., None] > 1e-3, acc / np.maximum(wsum, 1e-3)[..., None], 25).astype(np.uint8)
            panel[ROW_Y[row]:ROW_Y[row] + RH] = out
        return panel

    def pix_to_pano(self, name, pts, row=None, azc=None):
        """Camera pixels (full res, N x 2) -> panel pixels. All points go to one row (that of azimuth azc,
        default: the first point), with azimuths unwrapped next to azc so x may run past the row end."""
        c = self.cams[name]
        rays = (np.c_[pts, np.ones(len(pts))] @ np.linalg.inv(c['K']).T) @ c['R'].T     # camera -> ego
        az = np.degrees(np.arctan2(rays[:, 1], rays[:, 0]))
        el = np.degrees(np.arctan2(rays[:, 2], np.hypot(rays[:, 0], rays[:, 1])))
        if azc is None: azc = az[0]
        if row is None: row, _ = az_to_rowx(azc)
        ref = azc if row == 0 else azc % 360.0
        au = ref + ((az - ref + 180.0) % 360.0 - 180.0)
        xs = (90.0 - au) * PPD if row == 0 else (au - 90.0) * PPD
        return row, np.c_[xs, el_to_y(row, el)]

    def box_outline(self, name, bbox, n=6):
        """Camera bbox (full-res pixels) -> (row, polygon in panel pixels) along its edges."""
        u0, v0, u1, v1 = bbox
        t = np.linspace(0, 1, n)
        pts = np.r_[np.c_[u0 + (u1 - u0) * t, np.full(n, v0)], np.c_[np.full(n, u1), v0 + (v1 - v0) * t],
                    np.c_[u1 - (u1 - u0) * t, np.full(n, v1)], np.c_[np.full(n, u0), v1 - (v1 - v0) * t]]
        c = self.cams[name]
        cr = (np.array([(u0 + u1) / 2, (v0 + v1) / 2, 1.0]) @ np.linalg.inv(c['K']).T) @ c['R'].T
        return self.pix_to_pano(name, pts, azc=np.degrees(np.arctan2(cr[1], cr[0])))

    def to_camera(self, name, P):
        """Points in that camera's ego frame (N x 3) -> (pixels N x 2, depth N)."""
        c = self.cams[name]
        pc = (P - c['t']) @ c['R']                       # ego -> camera (R is camera -> ego)
        z = pc[:, 2]
        zz = np.where(z > 1e-3, z, 1e-3)
        return np.c_[c['K'][0, 0] * pc[:, 0] / zz + c['K'][0, 2], c['K'][1, 1] * pc[:, 1] / zz + c['K'][1, 2]], z


def outlined(im, t, xy, sc, col, th=1, o=1):
    """Text with a dark outline (same glyph widths: a thicker shadow would shift in newer OpenCV versions)."""
    for dx, dy in ((-o, 0), (o, 0), (0, -o), (0, o), (o, o), (-o, -o)): cv2.putText(im, t, (xy[0] + dx, xy[1] + dy), cv2.FONT_HERSHEY_SIMPLEX, sc, (0, 0, 0), th, cv2.LINE_AA)
    cv2.putText(im, t, xy, cv2.FONT_HERSHEY_SIMPLEX, sc, col, th, cv2.LINE_AA)


def decorate(panel, rig):
    """Row captions, camera names at their optical axes, azimuth ticks."""
    TH = max(1, int(round(TXT * 0.8))); q = lambda v: int(round(v * TXT))
    T = lambda t, xy, sc=0.42, col=(190, 190, 190): cv2.putText(panel, t, xy, cv2.FONT_HERSHEY_SIMPLEX, sc * TXT, col, TH, cv2.LINE_AA)
    T(f'360 deg surround, {len(rig.cams)} cameras    top: left - FRONT - right    bottom: left - REAR - right (mirror view)', (q(6), q(15)), 0.42, (255, 255, 255))
    cv2.line(panel, (0, ROW_Y[1]), (PW - 1, ROW_Y[1]), (20, 20, 20), 1)
    for row in (0, 1):
        y1 = ROW_Y[row] + RH - 1
        for az in range(-180, 181, 30):
            r, x = az_to_rowx(az)
            if r != row or not (0 <= x <= PW): continue
            cv2.line(panel, (int(x), y1 - q(5)), (int(x), y1), (230, 230, 230), TH)
            lab = f'{az:+d}' if az not in (0, 180, -180) else ('0' if az == 0 else '180')
            xy = (int(min(max(x - q(10), 2), PW - q(30))), y1 - q(8))
            outlined(panel, lab, xy, 0.35 * TXT, (230, 230, 230), TH)
    for name, c in rig.cams.items():
        axis = c['R'][:, 2]
        r, x = az_to_rowx(np.degrees(np.arctan2(axis[1], axis[0])) if 'az' not in c else (max(c['az'][0], -66) + min(c['az'][1], 66)) / 2)
        label = name.replace('CAMERA_', '').replace('CAM_', '')
        outlined(panel, label, (int(x) - q(4 * len(label)), ROW_Y[r] + q(14)), 0.38 * TXT, (0, 220, 255), TH)
    return panel


def row_view(panel, row):
    """Drawing surface of one row: lines and text are clipped to that row."""
    return panel[ROW_Y[row]:ROW_Y[row] + RH]


def in_window(rig, name, bbox):
    """Is this box shown on the panel (its centre lies in the azimuth window of its camera)?"""
    c = rig.cams[name]
    if 'az' not in c: return True
    d = c['R'] @ np.linalg.inv(c['K']) @ np.array([(bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2, 1.0]); a = np.degrees(np.arctan2(d[1], d[0])); return c['az'][0] <= a <= c['az'][1]


def draw_boxes(panel, rig, name, dets):
    """YOLO CDI boxes of one camera on the panel (thin). Returns pick rectangles [(det index, x0, y0, x1, y1)]."""
    rects = []
    for i, (u0, v0, u1, v1, cls, conf) in enumerate(dets):
        if not in_window(rig, name, (u0, v0, u1, v1)): continue
        row, poly = rig.box_outline(name, (u0, v0, u1, v1))
        col = COL.get(cls, (200, 200, 200))
        cv2.polylines(row_view(panel, row), [np.round(poly - [0, ROW_Y[row]]).astype(np.int32)], True, col, max(1, int(TXT * 1.2)), cv2.LINE_AA)
        x0, y0 = poly.min(0); x1, y1 = poly.max(0)
        x0, x1 = max(x0, 0.0), min(x1, PW - 1.0); y0, y1 = max(y0, ROW_Y[row]), min(y1, ROW_Y[row] + RH - 1.0)
        if x1 <= x0 or y1 <= y0: continue
        if x1 - x0 > 14 * TXT:
            cv2.putText(row_view(panel, row), f"{cls[6:]} {conf:.0f}%", (int(x0), int(max(y0 - 3 - ROW_Y[row], 9 * TXT))),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.3 * TXT, col, 1, cv2.LINE_AA)
        rects.append((i, round(float(x0), 1), round(float(y0), 1), round(float(x1), 1), round(float(y1), 1)))
    return rects

