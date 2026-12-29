"""Export the shared 3D scene data of the FusionInspector "3D view" (format "FusionInspector/scene3d-1").

Per 50 ms fusion cycle, everything in the ego frame at the cycle tick (ISO 8855: x forward, y left,
z up, origin = nuScenes ego origin, centre of the rear axle on the ground):
  * the newest LIDAR_TOP sweep (time stamp <= tick), moved into the ego frame at the tick with the
    interpolated ego pose, voxel-downsampled and quantised to int16 centimetres + uint8 intensity
  * nuScenes ground-truth boxes, interpolated per instance between the 2 Hz keyframes
Plus the static rig: 6 cameras (pose + intrinsics, for the frustums), 5 radars, the LiDAR, ego size.

Fused objects, radar detections and BEVFusion boxes are NOT stored here: the 3D view draws them from
each data set's inspector_data.json (PMOI, RDI and BEV tables), so they always match the tables.

Output (shared by both data sets, same scene and same 50 ms tick as Tools/run20.py):
    Data/Scene3D/scene3d.json    rig, ground truth, per-cycle point offsets
    Data/Scene3D/points_N.bin    zlib streams of int16 x, y, z [cm] + uint8 intensity per point
                                 (split at cycle boundaries, concatenated in order)

Usage: python Tools/export_scene3d.py --out Data/Scene3D   (NUSC_ROOT = nuScenes root)
"""
import argparse, json, os, sys, zlib, collections
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from nusc import Scene, META, quat_to_R, T, read_lidar     # noqa: E402

CAMS = ['CAM_FRONT', 'CAM_FRONT_RIGHT', 'CAM_BACK_RIGHT', 'CAM_BACK', 'CAM_BACK_LEFT', 'CAM_FRONT_LEFT']
RADARS = ['RADAR_FRONT', 'RADAR_FRONT_LEFT', 'RADAR_FRONT_RIGHT', 'RADAR_BACK_LEFT', 'RADAR_BACK_RIGHT']
EGO_SIZE = [4.084, 1.730, 1.562]          # Renault Zoe (nuScenes data collection vehicle), l w h [m]
EGO_CENTER_X = 4.084 / 2 - 0.657          # ego origin = rear axle; rear overhang 0.657 m


def yaw_of_R(R):
    return float(np.arctan2(R[1, 0], R[0, 0]))


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


class EgoTrack:
    """Ego pose at any time, interpolated between the LIDAR_TOP ego poses (20 Hz)."""
    def __init__(self, sds):
        self.t = np.array([d['timestamp'] * 1e-6 for d in sds])
        self.M = [d['T_e2g'] for d in sds]

    def at(self, t):
        i = int(np.clip(np.searchsorted(self.t, t) - 1, 0, len(self.t) - 2))
        a = float(np.clip((t - self.t[i]) / (self.t[i + 1] - self.t[i]), 0, 1))
        A, B = self.M[i], self.M[i + 1]
        dyaw = (yaw_of_R(B[:3, :3]) - yaw_of_R(A[:3, :3]) + np.pi) % (2 * np.pi) - np.pi
        M = np.eye(4)
        M[:3, :3] = rot_z(a * dyaw) @ A[:3, :3]
        M[:3, 3] = (1 - a) * A[:3, 3] + a * B[:3, 3]
        return M


def rig(scene_tokens):
    """Calibrated sensors of the scene, read from the metadata (works without the image files)."""
    L = lambda n: json.load(open(META + n + '.json'))
    cs = {c['token']: c for c in L('calibrated_sensor')}; sen = {s['token']: s for s in L('sensor')}
    out = {}
    for d in L('sample_data'):
        if d['sample_token'] not in scene_tokens: continue
        c = cs[d['calibrated_sensor_token']]; ch = sen[c['sensor_token']]['channel']
        if ch not in out:
            out[ch] = dict(c, width=d.get('width', 0), height=d.get('height', 0))
    return out


def voxel_keep(P, size):
    """Keep the first point of every voxel (keeps the scan order, which compresses better)."""
    k = np.floor(P[:, :3] / size).astype(np.int64)
    key = (k[:, 0] + 100000) * 10 ** 10 + (k[:, 1] + 100000) * 10 ** 5 + (k[:, 2] + 50000)
    _, first = np.unique(key, return_index=True)
    return np.sort(first)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='Data/Scene3D')
    ap.add_argument('--cycles', type=int, default=393)
    ap.add_argument('--voxel', type=float, default=0.15, help='voxel size for LiDAR downsampling [m]')
    ap.add_argument('--range', type=float, default=70.0, help='max horizontal range [m]')
    ap.add_argument('--chunk-mb', type=float, default=24.0, help='max uncompressed size per points file [MB]')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    S = Scene(); lid = S.ch['LIDAR_TOP']
    T0 = np.ceil(min(d['timestamp'] for v in S.ch.values() for d in v) * 1e-6 / 0.05) * 0.05   # as Tools/run20.py
    ego = EgoTrack(lid)
    lid_t = np.array([d['timestamp'] * 1e-6 for d in lid])

    # ---- rig
    R = rig({s['token'] for s in S.samples})
    def pose(ch):
        c = R[ch]; M = T(c['translation'], c['rotation'])
        return M
    cams = []
    for ch in CAMS:
        if ch not in R: continue
        M = pose(ch); K = np.array(R[ch]['camera_intrinsic'])
        cams.append(dict(name=ch, pos=np.round(M[:3, 3], 4).tolist(),
                         rot=np.round(M[:3, :3], 6).tolist(),           # camera (x right, y down, z forward) -> ego
                         fx=K[0, 0], fy=K[1, 1], cx=K[0, 2], cy=K[1, 2],
                         width=R[ch]['width'] or 1600, height=R[ch]['height'] or 900))
    radars = [dict(name=ch, pos=np.round(pose(ch)[:3, 3], 4).tolist(), yaw=round(yaw_of_R(pose(ch)[:3, :3]), 5))
              for ch in RADARS if ch in R]
    lidar = dict(name='LIDAR_TOP', pos=np.round(pose('LIDAR_TOP')[:3, 3], 4).tolist())

    # ---- ground truth keyframes (global frame) per instance
    keyt = [s['timestamp'] * 1e-6 for s in S.samples]
    inst = collections.defaultdict(dict)        # instance -> {key index: annotation}
    for ki, s in enumerate(S.samples):
        for an in S.ann[s['token']]:
            inst[an['instance_token']][ki] = an

    def gt_at(t, Me2g):
        Mg2e = np.linalg.inv(Me2g); out = []
        j = int(np.searchsorted(keyt, t))             # keyframes j-1 <= t < j
        for tok, ks in inst.items():
            A = ks.get(j - 1); B = ks.get(j)
            if A is not None and B is not None:
                w = (t - keyt[j - 1]) / (keyt[j] - keyt[j - 1])
            elif A is not None and t - keyt[j - 1] <= 0.25:
                B, w = A, 0.0
            elif B is not None and keyt[j] - t <= 0.25:
                A, w = B, 0.0
            else:
                continue
            p = (1 - w) * np.array(A['translation']) + w * np.array(B['translation'])
            ya, yb = yaw_of_R(quat_to_R(A['rotation'])), yaw_of_R(quat_to_R(B['rotation']))
            yaw = ya + w * ((yb - ya + np.pi) % (2 * np.pi) - np.pi)
            pe = Mg2e[:3, :3] @ p + Mg2e[:3, 3]
            if np.hypot(pe[0], pe[1]) > a.range: continue
            ye = yaw + yaw_of_R(Mg2e[:3, :3])
            cat = A['category'].split('.')
            name = cat[1] if cat[0] in ('vehicle', 'human') and len(cat) > 1 else cat[0]
            out.append([name] + [round(float(v), 3) for v in pe] + [round(float(v), 3) for v in A['size'][1::-1]]
                       + [round(float(A['size'][2]), 3), round(float((ye + np.pi) % (2 * np.pi) - np.pi), 4)])
        return out                                   # [class, x, y, z, length, width, height, yaw]

    # ---- per cycle
    blob = bytearray(); cycles = []; n_tot = 0
    for c in range(1, a.cycles + 1):
        tick = T0 + (c - 1) * 0.05
        Me2g = ego.at(tick)
        j = int(np.searchsorted(lid_t, tick + 1e-6) - 1)
        rec = dict(cycle=c, t=round(0.05 * c, 3), offset=n_tot, count=0, lidar_t=None, gt=gt_at(tick, Me2g))
        if j >= 0:
            d = lid[j]; pts = read_lidar(d['filename'])
            M = np.linalg.inv(Me2g) @ d['T_e2g'] @ d['T_s2e']           # sensor -> ego at the tick
            P = pts[:, :3] @ M[:3, :3].T + M[:3, 3]
            keep = (np.hypot(P[:, 0], P[:, 1]) < a.range) & ~((np.abs(P[:, 0] - EGO_CENTER_X) < 2.6) & (np.abs(P[:, 1]) < 1.2))
            P, I = P[keep], pts[keep, 3]
            idx = voxel_keep(P, a.voxel); P, I = P[idx], I[idx]
            q = np.empty(len(P), dtype=[('x', '<i2'), ('y', '<i2'), ('z', '<i2'), ('i', 'u1')])
            q['x'], q['y'], q['z'] = [np.clip(np.round(P[:, k] * 100), -32767, 32767) for k in range(3)]
            q['i'] = np.clip(I, 0, 255).astype(np.uint8)
            blob += q.tobytes(); rec['count'] = len(P); rec['lidar_t'] = round(lid_t[j] - T0 + 0.05, 4); n_tot += len(P)
        cycles.append(rec)
    # Split into files of <= --chunk-mb raw MB at cycle boundaries (keeps every file well below
    # GitHub's 100 MB limit); each file is an independent zlib stream, concatenated in order.
    files = []; start = 0; comp_total = 0
    limit = int(a.chunk_mb * 1e6)
    while start < len(blob):
        end = start
        for c in cycles:
            o = (c['offset'] + c['count']) * 7
            if o - start <= limit and o > end: end = o
        if end == start: end = len(blob)
        name = f'points_{len(files)}.bin'
        comp = zlib.compress(bytes(blob[start:end]), 9)
        open(os.path.join(a.out, name), 'wb').write(comp)
        files.append({'file': name, 'raw_bytes': end - start}); comp_total += len(comp); start = end
    out = {
        'format': 'FusionInspector/scene3d-1', 'scene': 'nuScenes v1.0-mini scene-0796',
        'frame': 'ego frame at the cycle tick, ISO 8855 (x forward, y left, z up) [m], origin = rear axle on the ground',
        'points': {'files': files, 'compression': 'zlib', 'raw_bytes': len(blob), 'stride': 7,
                   'layout': 'int16 x, y, z [cm], uint8 intensity', 'total': n_tot,
                   'voxel_m': a.voxel, 'range_m': a.range},
        'ego': {'size': EGO_SIZE, 'center': [round(EGO_CENTER_X, 3), 0.0, EGO_SIZE[2] / 2]},
        'cameras': cams, 'radars': radars, 'lidar': lidar,
        'gt_columns': ['class', 'x', 'y', 'z', 'length', 'width', 'height', 'yaw'],
        'first_cycle': 1, 'cycles': cycles,
    }
    json.dump(out, open(os.path.join(a.out, 'scene3d.json'), 'w'), separators=(',', ':'),
              default=lambda o: o.item() if hasattr(o, 'item') else str(o))
    print(f'{len(cycles)} cycles, {n_tot} points ({n_tot / len(cycles):.0f}/cycle), '
          f'{len(files)} points_N.bin files, {comp_total / 1e6:.1f} MB (raw {len(blob) / 1e6:.1f} MB)')


if __name__ == '__main__':
    main()
