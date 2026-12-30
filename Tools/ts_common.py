"""Minimal MAN TruckScenes reader (no devkit): tables, poses, PCD files (binary and LZF-compressed).
TS_ROOT = folder that holds v1.2-mini/, samples/ and sweeps/ (default: <NUSC_ROOT>/truckscenes/man-truckscenes)."""
import os, json, bisect, collections, ctypes, subprocess, tempfile, numpy as np

ROOT = os.path.join(os.environ.get('TS_ROOT', os.path.join(os.environ.get('NUSC_ROOT', '.'), 'truckscenes', 'man-truckscenes')), '')
META = os.path.join(ROOT, os.environ.get('TS_VERSION', 'v1.2-mini'), '')
CYC = 0.05
# The 6 scenes of the 2-minute sequence: (scene name, caption). 4 highway + 2 city, 20 s each.
SEQ = [('scene-3195e3bfd1de4f9ba82f874790c7856c-15', 'Highway, overcast'),
       ('scene-13f4b71b1bd04a9e88747ad8f58a3f67-4', 'Highway, evening'),
       ('scene-3f542f89ec5241b6a4e30ca743adcf34-29', 'Highway, roadworks'),
       ('scene-b201f6e737e34c2d87830fc1e2911516-6', 'Highway, rain, dense traffic'),
       ('scene-a6a87db5125846bda72ccfc9931ee153-11', 'City, winter'),
       ('scene-23160c4bff134cdd86b96ee822b4aca9-14', 'City, bridge')]
LIDARS = ['LIDAR_LEFT', 'LIDAR_RIGHT', 'LIDAR_TOP_FRONT', 'LIDAR_TOP_LEFT', 'LIDAR_TOP_RIGHT', 'LIDAR_REAR']
RADARS = ['RADAR_LEFT_FRONT', 'RADAR_RIGHT_FRONT', 'RADAR_LEFT_SIDE', 'RADAR_RIGHT_SIDE', 'RADAR_LEFT_BACK', 'RADAR_RIGHT_BACK']
# The two front cameras are 2.6 m apart and overlap by 100 deg: the left one shows the road ahead, the right one only the far right.
AZ = {'CAMERA_LEFT_FRONT': (-50.0, 75.0), 'CAMERA_RIGHT_FRONT': (-75.0, -48.0)}
# Video layout [px]: BEV on the left, camera panorama (10 px/deg, close to the native 11 px/deg) on the right, legend below it.
VW, VH, BEV_W = 2560, 1040, 760
BEV_S, BEV_CX, BEV_CY = 6.9, 380, 692                 # px/m and ego position: 100 m ahead, 50 m behind, 55 m to each side
PANO = dict(pw=VW - BEV_W, el_top=24.0, el_bot=-18.0, src_scale=1, txt=1.6, head=32)   # elevation band seen all the way round
CAMS = ['CAMERA_LEFT_FRONT', 'CAMERA_RIGHT_FRONT', 'CAMERA_LEFT_BACK', 'CAMERA_RIGHT_BACK']


def quat_to_R(q):
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def T(t, q):
    M = np.eye(4); M[:3, :3] = quat_to_R(q); M[:3, 3] = t; return M


class Tables:
    """All metadata tables, grouped per scene."""
    def __init__(self):
        L = lambda n: json.load(open(META + n + '.json'))
        self.scenes = {s['name']: s for s in L('scene')}
        self.samples = collections.defaultdict(list); s2sc = {}
        for s in L('sample'): self.samples[s['scene_token']].append(s); s2sc[s['token']] = s['scene_token']
        for v in self.samples.values(): v.sort(key=lambda s: s['timestamp'])
        sen = {s['token']: s['channel'] for s in L('sensor')}
        self.calib = {c['token']: dict(c, channel=sen[c['sensor_token']], M=T(c['translation'], c['rotation'])) for c in L('calibrated_sensor')}
        self.data = collections.defaultdict(lambda: collections.defaultdict(list))
        for d in L('sample_data'):
            c = self.calib[d['calibrated_sensor_token']]; d['channel'] = c['channel']; d['calib'] = c
            self.data[s2sc[d['sample_token']]][d['channel']].append(d)
        for sc in self.data.values():
            for v in sc.values(): v.sort(key=lambda d: d['timestamp'])
        ep = sorted(L('ego_pose'), key=lambda e: e['timestamp'])
        self.pt = np.array([e['timestamp'] for e in ep]) * 1e-6
        self.pp = np.array([e['translation'] for e in ep]); q = np.array([e['rotation'] for e in ep])
        self.pq = q
        cat = {c['token']: c['name'] for c in L('category')}; inst = {i['token']: cat[i['category_token']] for i in L('instance')}
        self.ann = collections.defaultdict(list)
        for a in L('sample_annotation'):
            a['category'] = inst[a['instance_token']]; self.ann[a['sample_token']].append(a)

    def pose(self, t):
        """Ego -> global (UTM) at time t [s], linear + normalised quaternion interpolation."""
        i = int(np.clip(np.searchsorted(self.pt, t), 1, len(self.pt) - 1))
        a, b = i - 1, i; w = np.clip((t - self.pt[a]) / max(self.pt[b] - self.pt[a], 1e-6), 0, 1)
        qa, qb = self.pq[a], self.pq[b]
        if qa @ qb < 0: qb = -qb
        q = (1 - w) * qa + w * qb; q /= np.linalg.norm(q)
        return T((1 - w) * self.pp[a] + w * self.pp[b], q)

    def ego_velocity(self, t, h=0.05):
        """Ego velocity in the ego frame [m/s] and yaw rate [rad/s] from the poses."""
        A, B = self.pose(t - h), self.pose(t + h); D = np.linalg.inv(self.pose(t))[:3, :3]
        dR = A[:3, :3].T @ B[:3, :3]
        return D @ ((B[:3, 3] - A[:3, 3]) / (2 * h)), float(np.arctan2(dR[1, 0], dR[0, 0]) / (2 * h))


# ------------------------------------------------------------------ PCD reader
_C = r'''
int lzf_d(const unsigned char*in,unsigned il,unsigned char*out,unsigned ol){const unsigned char*ie=in+il;unsigned char*o=out,*oe=out+ol;
while(in<ie){unsigned c=*in++;if(c<32){c++;if(o+c>oe||in+c>ie)return -1;while(c--)*o++=*in++;}
else{unsigned l=c>>5;unsigned char*r=o-((c&31)<<8)-1;if(l==7){if(in>=ie)return -2;l+=*in++;}if(in>=ie)return -2;r-=*in++;l+=2;if(o+l>oe||r<out)return -3;while(l--)*o++=*r++;}}
return (int)(o-out);}'''
_lib = None


def _lzf(src, n):
    global _lib
    if _lib is None:
        d = tempfile.mkdtemp(); open(d + '/l.c', 'w').write(_C); ext = '.dll' if os.name == 'nt' else '.so'
        try:
            subprocess.check_call([os.environ.get('CC', 'gcc'), '-O2', '-shared', '-fPIC', '-o', d + '/l' + ext, d + '/l.c']); _lib = ctypes.CDLL(d + '/l' + ext)
        except Exception:
            _lib = False
    if _lib:
        out = ctypes.create_string_buffer(n)
        if _lib.lzf_d(src, len(src), out, n) != n: raise ValueError('LZF data corrupt')
        return out.raw
    try:
        import lzf
    except ImportError:
        raise SystemExit('Reading TruckScenes point clouds needs gcc or "pip install python-lzf"')
    return lzf.decompress(src, n)


def read_pcd(fn):
    b = open(ROOT + fn, 'rb').read(); i = b.index(b'\nDATA ') + 6; j = b.index(b'\n', i); kind = b[i:j].decode().strip(); h = {}
    for l in b[:i - 5].decode('ascii', 'ignore').splitlines():
        p = l.split()
        if p: h[p[0]] = p[1:]
    ty = [{'F': 'f', 'U': 'u', 'I': 'i'}[t] + s for t, s in zip(h['TYPE'], h['SIZE'])]; n = int(h['POINTS'][0]); body = b[j + 1:]
    if kind == 'binary':
        a = np.frombuffer(body, dtype=np.dtype(list(zip(h['FIELDS'], ['<' + t for t in ty]))), count=n)
        return {f: a[f] for f in h['FIELDS']}
    cs, us = np.frombuffer(body[:8], '<u4'); raw = _lzf(body[8:8 + int(cs)], int(us)); out = {}; o = 0
    for f, t in zip(h['FIELDS'], ty):
        out[f] = np.frombuffer(raw, '<' + t, n, o); o += n * int(t[1])
    return out


def xyz(p): return np.c_[p['x'], p['y'], p['z']].astype(float)
