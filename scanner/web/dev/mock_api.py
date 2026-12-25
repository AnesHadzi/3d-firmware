#!/usr/bin/env python3
"""Dev mock of the scanner HTTP API (see docs/superpowers/plans/2026-12-08-web-ui.md).

Python 3 stdlib only. Serves web/ at / and a three.js root at /three/.

    python3 web/dev/mock_api.py --three-root /path/to/three [--port 8080]

Open it in two browser tabs to see the "Scanner already in use" card (the owner
lock is keyed by X-Client-Id and expires after 10 s without a request).
"""
import argparse
import json
import math
import mimetypes
import os
import re
import struct
import threading
import time
import zlib
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote, urlparse

LOCK_TIMEOUT = 10.0
NAME_RE = re.compile(r'^[A-Za-z0-9_-]{1,40}$')
MIN_POSES_OK = 5
lock = threading.RLock()


def now_iso():
    return datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')


def stamp():
    return datetime.now().strftime('%Y%m%d-%H%M%S')


# ---------------------------------------------------------------- sample PLY
def make_ply(step, n=2500):
    """Binary little-endian PLY: x y z float, weight float, source uchar (0 = cam0 only, 1 = cam1 only, 2 = both).
    A vase-like surface patch; each step covers a different 70 degree sector."""
    verts = []
    a0 = math.radians(step * 60)
    for i in range(n):
        h = (i * 0.61803398875) % 1.0
        a = a0 + math.radians(70) * ((i * 0.7548776662) % 1.0)
        z = h * 120.0
        r = 35 + 18 * math.sin(h * math.pi * 1.4) - 8 * h * h
        verts.append((r * math.cos(a), r * math.sin(a), z, 0.5 + 0.5 * h, i % 3))
    head = ('ply\nformat binary_little_endian 1.0\nelement vertex %d\n'
            'property float x\nproperty float y\nproperty float z\n'
            'property float weight\nproperty uchar source\nend_header\n' % len(verts)).encode()
    return head + b''.join(struct.pack('<ffffB', *v) for v in verts)


def ply_points(data):
    n = int(re.search(rb'element vertex (\d+)', data).group(1))
    body = data[data.index(b'end_header\n') + 11:]
    return [struct.unpack_from('<ffffB', body, i * 17) for i in range(n)]


# ---------------------------------------------------------------- state

# ---- live preview mock: a grayscale PNG per camera (the page shows any image type), stats that change over time
def _png_gray(w, h, pix):
    raw = b''.join(b'\x00' + bytes(pix(x, y) for x in range(w)) for y in range(h))
    def chunk(t, d):
        return struct.pack('>I', len(d)) + t + d + struct.pack('>I', zlib.crc32(t + d) & 0xffffffff)
    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 0, 0, 0, 0))
            + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))


PREVIEW_IMG = [None, None]


def preview_img(cam):
    if PREVIEW_IMG[cam] is None:
        cx, cy = 136 + cam * 8, 182
        def pix(x, y):
            r = math.hypot(x - cx, y - cy)
            if r < 70:
                return 210 if (x // 12 + y // 12) % 2 else 70   # target in the middle
            return 40 + (y * 60) // 364
        PREVIEW_IMG[cam] = _png_gray(272, 364, pix)
    return PREVIEW_IMG[cam]

class State:
    def __init__(self):
        self.owner = None  # dict(id, ip, agent, since, last)
        self.projects = {
            'vase01': dict(kind='scan', stops=3, modified=now_iso()),
            'gear02': dict(kind='scan', stops=6, modified=now_iso()),
            'calib-20261201-101500': dict(kind='calib', stops=0, modified=now_iso()),
        }
        self.current = 'vase01'
        self.poses = 0
        self.plane_positions = 0
        self.cameras_ok = False
        self.plane_ok = False
        self.report = None
        self.job = dict(name=None, state='idle', exit_code=None, log=[], started_at=None, cancelled=False)
        self.job_token = 0
        self.wifi_country = None
        self.wifi_ssid = None
        self.wifi_saved = []
        self.settings = dict(mode='auto', finish='normal', export_format='ply')
        self.hostname = 'scanner3d'
        self.version = '0.2.0'
        self.update_until = 0
        self.update_last = None
        self.update_log = ''

    # --- owner lock
    def expire(self):
        if self.owner and time.time() - self.owner['last'] > LOCK_TIMEOUT:
            self.owner = None
            if self.job['state'] == 'running':
                self.cancel_job()

    def touch(self, cid, ip, agent, acquire):
        """Returns True if cid is (now) the owner."""
        self.expire()
        if self.owner is None and acquire:
            self.owner = dict(id=cid, ip=ip, agent=agent, since=now_iso(), last=time.time())
            return True
        if self.owner and self.owner['id'] == cid:
            self.owner['last'] = time.time()
            return True
        return False

    # --- fake job
    def start_job(self, name, steps, delay, on_done=None, fail_hw=False):
        self.job_token += 1
        token = self.job_token
        self.job = dict(name=name, state='running', exit_code=None, log=[], started_at=now_iso(), cancelled=False)

        def run():
            for i, line in enumerate(steps):
                time.sleep(delay)
                with lock:
                    if token != self.job_token:
                        return
                    self.job['log'] = (self.job['log'] + [line])[-50:]
            with lock:
                if token != self.job_token:
                    return
                if on_done:
                    on_done()
                self.job['state'] = 'done'
                self.job['exit_code'] = 0
        threading.Thread(target=run, daemon=True).start()

    def cancel_job(self):
        if self.job['state'] == 'running':
            self.job_token += 1
            self.job['state'] = 'failed'
            self.job['exit_code'] = 143
            self.job['cancelled'] = True
            self.job['log'] = (self.job['log'] + ['cancelled', 'scanner off: laser and PWM off'])[-50:]

    def newest(self, kind):
        names = sorted(n for n, p in self.projects.items() if p['kind'] == kind)
        return names[-1] if names else None

    def new_project(self, kind):
        name = ('calib-' if kind == 'calib' else 'plane-') + stamp()
        while name in self.projects:
            name += 'x'
        self.projects[name] = dict(kind=kind, stops=0, modified=now_iso())
        return name

    def project_json(self):
        p = self.projects.get(self.current)
        return dict(name=self.current, stops=p['stops'], kind=p['kind']) if p else None


S = State()


def agent_of(ua):
    os_ = 'macOS' if 'Mac' in ua else 'Windows' if 'Windows' in ua else 'Linux' if 'Linux' in ua else 'unknown OS'
    br = 'Edge' if 'Edg/' in ua else 'Chrome' if 'Chrome' in ua else 'Firefox' if 'Firefox' in ua else 'Safari' if 'Safari' in ua else 'browser'
    return '%s on %s' % (br, os_)


CONFIG = {
    'capture': {'exposure_us': 2000, 'analog_gain': 1.0, 'trigger_hz': 10, 'frames_per_set': 3, 'frame_timeout_ms': 2000},
    'laser_line': {'threshold': 160, 'min_contrast': 2.0, 'peak_method': 'centroid', 'line_axis': 'cols'},
    'cameras': {'ids': ['i2c@88000', 'i2c@80000'], 'width': 1456, 'height': 1088},
    'sessions_dir': '/var/lib/scanner/sessions',
}
SYSTEM = {
    'model': 'Raspberry Pi 5 Model B Rev 1.0 (mock)', 'ram_gb': 8, 'serial': '10000000deadbeef',
    'hostname': 'scanner3d', 'image': 'scanner3d-2026-12-08', 'base': 'Debian GNU/Linux 13 (trixie)',
    'kernel': '6.12.47+rpt-rpi-2712', 'scanner': '0.1.0', 'libcamera': '0.8.0+rpt20261104',
    'opencv': '4.10.0+dfsg-5', 'libgpiod': '2.2.1-2',
}


class Handler(BaseHTTPRequestHandler):
    server_version = 'MockScanner/0'
    protocol_version = 'HTTP/1.1'

    def log_message(self, fmt, *args):
        if '/api/status' not in (args[0] if args else ''):
            super().log_message(fmt, *args)

    # ---- plumbing
    def send_body(self, code, body, ctype, extra=None):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        if self.command != 'HEAD':
            self.wfile.write(body)

    def send_json(self, code, obj):
        self.send_body(code, json.dumps(obj).encode(), 'application/json')

    def err(self, code, msg):
        self.send_json(code, {'error': msg})

    def read_json(self):
        n = int(self.headers.get('Content-Length') or 0)
        if not n:
            return {}
        try:
            v = json.loads(self.rfile.read(n))
            return v if isinstance(v, dict) else {}
        except ValueError:
            return {}

    def do_HEAD(self):
        self.do_GET()

    def do_GET(self):
        self.route('GET')

    def do_POST(self):
        self.route('POST')

    def do_DELETE(self):
        self.route('DELETE')

    # ---- routing
    def route(self, method):
        u = urlparse(self.path)
        path = unquote(u.path)
        if path.startswith('/api/') or path.startswith('/files/'):
            if method == 'POST' and path == '/api/update':   # raw update file
                body = {'_raw': self.rfile.read(int(self.headers.get('Content-Length') or 0))}
            else:
                body = self.read_json() if method == 'POST' else {}
            with lock:
                try:
                    self.api(method, path, parse_qs(u.query), body)
                except KeyError as e:
                    self.err(400, 'missing field %s' % e)
        elif method in ('GET', 'HEAD'):
            self.static(path)
        else:
            self.err(404, 'not found')

    def static(self, path):
        if path.startswith('/three/'):
            root, rel = self.server.three_root, path[len('/three/'):]
        else:
            root, rel = self.server.web_root, path.lstrip('/') or 'index.html'
        if not root:
            return self.err(404, 'no three root (start with --three-root)')
        full = os.path.realpath(os.path.join(root, rel))
        if not full.startswith(os.path.realpath(root) + os.sep) or not os.path.isfile(full):
            return self.err(404, 'not found')
        ctype = mimetypes.guess_type(full)[0] or 'application/octet-stream'
        if full.endswith('.js'):
            ctype = 'text/javascript'
        with open(full, 'rb') as f:
            self.send_body(200, f.read(), ctype)

    def valid_name(self, name):
        return isinstance(name, str) and NAME_RE.match(name) is not None

    def api(self, method, path, q, body):
        cid = self.headers.get('X-Client-Id')
        if not cid:
            return self.err(400, 'X-Client-Id header missing')
        ip = self.client_address[0]
        agent = agent_of(self.headers.get('User-Agent', ''))
        is_status = path == '/api/status' and method == 'GET'
        owner = S.touch(cid, ip, agent, acquire=is_status)

        if is_status:
            return self.status(owner)
        if not owner:
            return self.err(403, 'scanner is in use by another browser')

        parts = path.strip('/').split('/')
        busy = S.job['state'] == 'running'

        def need_idle():
            if busy:
                self.err(409, 'a job is running')
            return not busy

        if path == '/api/scan' and method == 'POST':
            if not need_idle():
                return
            p = S.projects.get(S.current)
            if not p or p['kind'] != 'scan':
                return self.err(400, 'no open scan project')
            mode = body.get('mode')
            if mode not in ('auto', 'detailed', 'quick'):
                return self.err(400, 'bad mode')
            k = p['stops']
            n = {'quick': 1, 'auto': 3, 'detailed': 8}[mode]
            lines = ['stop-set --step %d --n %d' % (k, n)] + ['captured pair %d/%d' % (i + 1, n) for i in range(n)] + ['profile step %d' % k, 'wrote profiles/step%03d.ply' % k]
            name = S.current

            def done():
                if name in S.projects:
                    S.projects[name]['stops'] += 1
                    S.projects[name]['modified'] = now_iso()
            S.start_job('scan', lines, 0.8, done)
            return self.send_json(200, {'ok': True})
        if path == '/api/pose' and method == 'POST':
            if not need_idle():
                return
            S.start_job('pose', ['move: turning 30.0 deg'], 1.0)
            return self.send_json(200, {'ok': True})
        if path == '/api/job/cancel' and method == 'POST':
            S.cancel_job()
            return self.send_json(200, {'ok': True})
        if path == '/api/off' and method == 'POST':
            S.cancel_job()
            S.start_job('off', ['laser off', 'pwm off'], 0.3)
            return self.send_json(200, {'ok': True})
        if path == '/api/hwcheck' and method == 'POST':
            if not need_idle():
                return
            S.start_job('hwcheck', ['cameras: 2 found', 'laser: ok', 'pwm: ok', 'gpio: ok', 'all checks passed'], 0.6)
            return self.send_json(200, {'ok': True})
        if path == '/api/preview/start' and method == 'POST':
            if not need_idle():
                return
            S.job_token += 1
            S.job = dict(name='preview', state='running', exit_code=None, started_at=now_iso(), cancelled=False,
                         log=['preview: exposure %d us, gain %.2f' % (body.get('exp_us', 2000), body.get('gain', 1))])
            S.preview = {'exp_us': body.get('exp_us', 2000), 'gain': body.get('gain', 1), 't0': time.time(), 'saved': None}
            return self.send_json(200, {'ok': True})
        if path == '/api/preview/stop' and method == 'POST':
            if S.job['name'] == 'preview':
                S.cancel_job()
            return self.send_json(200, {'ok': True})
        if path == '/api/preview/settings' and method == 'POST':
            if not (S.job['name'] == 'preview' and busy):
                return self.err(409, 'the preview is not running')
            for k in ('exp_us', 'gain'):
                if k in body:
                    S.preview[k] = body[k]
            if body.get('save'):
                st = time.strftime('%Y%m%d-%H%M%S') + '-123'
                S.preview['saved'] = {'files': [st + '_cam0.png', st + '_cam1.png']}
            return self.send_json(200, {'ok': True})
        if path == '/api/preview/view' and method == 'GET':
            cam = (q.get('cam') or [''])[0]
            if cam not in ('0', '1'):
                return self.err(400, 'cam must be 0 or 1')
            return self.send_body(200, preview_img(int(cam)), 'image/jpeg')
        if path == '/api/preview/stats' and method == 'GET':
            run = S.job['name'] == 'preview' and busy
            pv = getattr(S, 'preview', None)
            stats = None
            if run and pv:
                t = time.time() - pv['t0']
                sh = [900 + 600 * math.sin(t / 3) + 40 * c for c in (0, 1)]
                stats = {'cams': [{'seq': int(t * 8), 'mean': 96.0, 'p99': 820, 'clipped': 0, 'sharpness': x,
                                   'width': 1456, 'height': 1088} for x in sh],
                         'exp_us': pv['exp_us'], 'gain': pv['gain'], 'fps': min(15, 1e6 / (pv['exp_us'] + 2000)),
                         'dt_us': 11.8, 'saved': pv['saved'], 'save_pending': False}
            return self.send_json(200, {'running': run, 'job': S.job, 'stats': stats})
        if path == '/api/preview/file' and method == 'GET':
            name = (q.get('name') or [''])[0]
            return self.send_body(200, preview_img(1 if 'cam1' in name else 0), 'image/png')
        if path == '/api/logs' and method == 'GET':
            text = ''.join('%s scanner-web[1]: mock log line %d\n' % (now_iso(), i) for i in range(50))
            return self.send_body(200, text.encode(), 'text/plain; charset=utf-8')
        if path == '/api/power' and method == 'POST':
            if body.get('action') not in ('reboot', 'shutdown'):
                return self.err(400, 'bad action')
            return self.send_json(200, {'ok': True})
        if path == '/api/network' and method == 'GET':
            wifi_on = S.wifi_country is not None
            return self.send_json(200, {
                'lan': dict(device='eth0', state='connected', connection='Wired connection 1', mac='D8:3A:DD:00:00:01',
                            ipv4=['192.168.1.50/24'], gateway='192.168.1.1', dns=['192.168.1.1']),
                'wifi': dict(device='wlan0', state=('connected' if S.wifi_ssid else 'disconnected') if wifi_on else 'unavailable',
                             connection=S.wifi_ssid, mac='D8:3A:DD:00:00:02', ipv4=['10.0.0.7/24'] if S.wifi_ssid else [],
                             gateway='10.0.0.1' if S.wifi_ssid else None, dns=[], radio=wifi_on, country=S.wifi_country,
                             ssid=S.wifi_ssid, signal=71 if S.wifi_ssid else None, saved=list(S.wifi_saved)),
                'via': 'lan'})
        if path == '/api/wifi/scan' and method == 'GET':
            if S.wifi_country is None:
                return self.err(502, 'Wi-Fi scan failed: Wi-Fi is disabled')
            time.sleep(1.0)
            nets = [dict(ssid='Home', signal=80, secure=True), dict(ssid='Cafe Guest', signal=55, secure=False),
                    dict(ssid='Lab-5G', signal=30, secure=True)]
            for n in nets:
                n['in_use'] = n['ssid'] == S.wifi_ssid
            return self.send_json(200, {'networks': nets})
        if path == '/api/wifi/connect' and method == 'POST':
            ssid, pw = body.get('ssid'), body.get('password') or ''
            if not isinstance(ssid, str) or not ssid:
                return self.err(400, "missing string field 'ssid'")
            if pw and not 8 <= len(pw) <= 63:
                return self.err(400, 'Wi-Fi password must be 8-63 characters (or 64 hex digits)')
            time.sleep(2.0)
            if pw == 'wrongpass1':
                return self.err(502, 'connecting to %s failed: Connection activation failed: Secrets were required, but not provided.' % ssid)
            S.wifi_ssid = ssid
            if ssid not in S.wifi_saved:
                S.wifi_saved.append(ssid)
            return self.send_json(200, {'ok': True})
        if path == '/api/wifi/forget' and method == 'POST':
            name = body.get('name')
            if name not in S.wifi_saved:
                return self.err(404, "no saved Wi-Fi network '%s'" % name)
            S.wifi_saved.remove(name)
            if S.wifi_ssid == name:
                S.wifi_ssid = None
            return self.send_json(200, {'ok': True})
        if path == '/api/wifi/country' and method == 'POST':
            code = str(body.get('code', '')).upper()
            if len(code) != 2 or not code.isalpha():
                return self.err(400, 'country must be a two-letter code such as DE')
            S.wifi_country = code
            return self.send_json(200, {'ok': True})
        if path == '/api/settings' and method == 'GET':
            return self.send_json(200, dict(S.settings, name=S.hostname))
        if path == '/api/settings' and method == 'POST':
            ok = dict(mode=('auto', 'detailed', 'quick'), finish=('normal', 'dark', 'shiny'), export_format=('ply', 'xyz', 'stl', 'obj', '3mf'))
            for k, v in body.items():
                if k not in ok:
                    return self.err(400, "unknown setting '%s'" % k)
                if v not in ok[k]:
                    return self.err(400, "bad value for '%s'" % k)
            S.settings.update(body)
            return self.send_json(200, S.settings)
        if path == '/api/scanner/name' and method == 'POST':
            name = str(body.get('name', '')).lower()
            if not re.fullmatch(r'[a-z0-9]([a-z0-9-]{0,61}[a-z0-9])?', name):
                return self.err(400, 'name must be 1-63 letters, digits or -, not starting or ending with -')
            S.hostname = name
            return self.send_json(200, {'name': name})
        if path == '/api/storage' and method == 'GET':
            projs = [dict(name=n, kind=p['kind'], bytes=(p['stops'] + 1) * 37_000_000, modified=p['modified']) for n, p in S.projects.items()]
            projs.sort(key=lambda p: -p['bytes'])
            return self.send_json(200, dict(total_bytes=31_000_000_000, free_bytes=24_500_000_000, projects=projs))
        if path == '/api/update' and method == 'GET':
            installing = time.time() < S.update_until
            if not installing and S.update_until and S.update_last and S.update_last.get('pending'):
                S.update_last.pop('pending')
                S.update_last['finished_at'] = now_iso()
                if S.update_last['ok']:
                    S.version = S.update_last['version']
                    S.update_log += 'installing scanner %s\ndone\n' % S.version
            last = None if (S.update_last or {}).get('pending') else S.update_last
            return self.send_json(200, dict(version=S.version, installing=installing, last=last, log=S.update_log))
        if path == '/api/update' and method == 'POST':
            raw = body.get('_raw') or b''
            if not raw:
                return self.err(400, 'no update file')
            if b'BAD' in raw:
                return self.err(400, 'signature check failed: not an official scanner update')
            if not need_idle():
                return
            ver = '0.2.1'
            S.update_until = time.time() + 4
            S.update_last = dict(ok=True, version=ver, started_at=now_iso(), pending=True, message='installed scanner ' + ver)
            return self.send_json(200, {'ok': True, 'version': ver, 'installed': S.version})
        if path == '/api/system' and method == 'GET':
            return self.send_json(200, SYSTEM)
        if path == '/api/config' and method == 'GET':
            return self.send_json(200, CONFIG)

        # calibration
        if path == '/api/calib/state' and method == 'GET':
            c, pl = S.newest('calib'), S.newest('plane')
            return self.send_json(200, dict(poses=S.projects[c]['stops'] if c else 0, cameras_ok=S.cameras_ok,
                                            plane_positions=S.projects[pl]['stops'] if pl else 0, plane_ok=S.plane_ok, report=S.report))
        if path == '/api/calib/new' and method == 'POST':
            if not need_idle():
                return
            kind = body.get('kind')
            if kind not in ('calib', 'plane'):
                return self.err(400, 'kind must be calib or plane')
            if kind == 'calib':
                S.cameras_ok = False
                S.report = None
            else:
                S.plane_ok = False
            return self.send_json(200, {'ok': True, 'name': S.new_project(kind)})
        if path == '/api/calib/pose' and method == 'POST':
            if not need_idle():
                return
            name = S.newest('calib') or S.new_project('calib')

            def pose_done():
                S.projects[name]['stops'] += 1
            S.start_job('calib-pose', ['capturing pair', 'detected board corners'], 0.5, pose_done)
            return self.send_json(200, {'ok': True})
        if path == '/api/calib/run' and method == 'POST':
            if not need_idle():
                return
            c = S.newest('calib')
            if not c:
                return self.err(400, 'no calibration project yet')
            if S.projects[c]['stops'] < MIN_POSES_OK:
                return self.err(400, 'need at least %d poses' % MIN_POSES_OK)

            def cal_done():
                S.cameras_ok = True
                S.report = dict(created=now_iso(), rms0=0.31, rms1=0.29, rms_stereo=0.42, baseline_mm=118.4, axis_angle_deg=0.6, plane_rms_mm=None, plane_date=None)
            S.start_job('calib-run', ['loading poses', 'calibrating cam0', 'calibrating cam1', 'stereo', 'wrote calib.json'], 0.6, cal_done)
            return self.send_json(200, {'ok': True})
        if path == '/api/plane/position' and method == 'POST':
            if not need_idle():
                return
            if not S.cameras_ok:
                return self.err(400, 'calibrate cameras first')
            name = S.newest('plane') or S.new_project('plane')

            def pos_done():
                S.projects[name]['stops'] += 1
            S.start_job('plane-position', ['capturing laser frames'], 0.6, pos_done)
            return self.send_json(200, {'ok': True})
        if path == '/api/plane/fit' and method == 'POST':
            if not need_idle():
                return
            pl = S.newest('plane')
            if not pl:
                return self.err(400, 'no plane project yet')
            if S.projects[pl]['stops'] < 3:
                return self.err(400, 'need at least 3 positions')

            def fit_done():
                S.plane_ok = True
                S.report = dict(S.report or {}, plane_rms_mm=0.18, plane_date=now_iso())
            S.start_job('plane-fit', ['fitting plane', 'wrote calib.json'], 0.6, fit_done)
            return self.send_json(200, {'ok': True})

        # projects
        if path == '/api/projects' and method == 'GET':
            return self.send_json(200, [dict(name=n, kind=p['kind'], stops=p['stops'], modified=p['modified']) for n, p in sorted(S.projects.items())])
        if path == '/api/projects' and method == 'POST':
            name = body.get('name')
            if not self.valid_name(name):
                return self.err(400, 'invalid project name')
            if name in S.projects:
                return self.err(400, 'project exists')
            kind = 'calib' if name.startswith('calib-') else 'plane' if name.startswith('plane-') else 'scan'
            S.projects[name] = dict(kind=kind, stops=0, modified=now_iso())
            S.current = name
            return self.send_json(200, {'name': name})
        if path == '/api/project/save' and method == 'POST':
            if S.current not in S.projects:
                return self.err(400, 'no open project')
            S.projects[S.current]['modified'] = now_iso()
            return self.send_json(200, {'ok': True})
        if path == '/api/export' and method == 'GET':
            name = (q.get('project') or [''])[0]
            fmt = (q.get('format') or [''])[0]
            if name not in S.projects:
                return self.err(404, 'no such project')
            if fmt not in ('ply', 'xyz'):
                return self.err(400, 'format must be ply or xyz')
            pts = []
            for k in range(S.projects[name]['stops']):
                pts.extend(ply_points(make_ply(k)))
            if fmt == 'xyz':
                data = ''.join('%.4f %.4f %.4f\n' % p[:3] for p in pts).encode()
                ctype = 'text/plain'
            else:
                head = ('ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n'
                        'property float weight\nproperty uchar source\nend_header\n' % len(pts)).encode()
                data = head + b''.join(struct.pack('<ffffB', *p) for p in pts)
                ctype = 'application/octet-stream'
            return self.send_body(200, data, ctype, {'Content-Disposition': 'attachment; filename="%s.%s"' % (name, fmt)})

        m = re.match(r'^/files/([^/]+)/profiles/step(\d{3})\.ply$', path)
        if m and method == 'GET':
            name, k = m.group(1), int(m.group(2))
            if name not in S.projects or k >= S.projects[name]['stops']:
                return self.err(404, 'not found')
            return self.send_body(200, make_ply(k), 'application/octet-stream')

        if len(parts) >= 3 and parts[:2] == ['api', 'projects']:
            name = parts[2]
            if not self.valid_name(name):
                return self.err(400, 'invalid project name')
            if name not in S.projects:
                return self.err(404, 'no such project')
            action = parts[3] if len(parts) > 3 else None
            if method == 'DELETE' and action is None:
                if not need_idle():
                    return
                del S.projects[name]
                if S.current == name:
                    S.current = None
                return self.send_json(200, {'ok': True})
            if method == 'GET' and action == 'stops':
                return self.send_json(200, ['/files/%s/profiles/step%03d.ply' % (name, k) for k in range(S.projects[name]['stops'])])
            if method == 'POST' and action == 'open':
                S.current = name
                return self.send_json(200, {'ok': True})
            if method == 'POST' and action in ('rename', 'copy'):
                to = body.get('to')
                if not self.valid_name(to) or to in S.projects:
                    return self.err(400, 'invalid or existing project name')
                if action == 'rename':
                    S.projects[to] = S.projects.pop(name)
                else:
                    S.projects[to] = dict(S.projects[name], modified=now_iso())
                if action == 'copy' or S.current == name:
                    S.current = to
                return self.send_json(200, {'name': to})
        self.err(404, 'not found')

    def status(self, owner):
        job = dict(S.job)
        if owner:
            return self.send_json(200, dict(owner=True, in_use=None, job=job,
                                            calib=dict(cameras=S.cameras_ok, plane=S.plane_ok), project=S.project_json(), bench=True, motor=True))
        o = S.owner
        self.send_json(200, dict(owner=False, in_use=dict(ip=o['ip'], agent=o['agent'], since=o['since']),
                                 job=job, calib=None, project=None))


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--bind', default='127.0.0.1')
    ap.add_argument('--web-root', default=os.path.dirname(here))
    ap.add_argument('--three-root', default=None, help='directory with build/three.module.js and examples/jsm (Debian libjs-three)')
    ap.add_argument('--preview-running', action='store_true', help='start with the live preview job running (screenshots)')
    a = ap.parse_args()
    if a.preview_running:
        S.job = dict(name='preview', state='running', exit_code=None, started_at=now_iso(), cancelled=False, log=[])
        S.preview = {'exp_us': 2000, 'gain': 1, 't0': time.time(), 'saved': {'files': ['20261214-101500-042_cam0.png', '20261214-101500-042_cam1.png']}}
    srv = ThreadingHTTPServer((a.bind, a.port), Handler)
    srv.web_root, srv.three_root = a.web_root, a.three_root
    print('mock scanner on http://%s:%d/' % (a.bind, a.port))
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
