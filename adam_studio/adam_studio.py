#!/usr/bin/env python3
"""ADAM Studio: one web page to drive ADAM, make maps, save them on the Pi and switch between them.

A separate add-on. It starts and stops the launch files that already exist in ~/amr_ws and
forwards the page's requests to the team's dashboard server on port 8080. It does not edit
anything inside ~/amr_ws.

  python3 ~/adam_studio/adam_studio.py            start on the last map used
  python3 ~/adam_studio/adam_studio.py roomtest   start on a chosen map

Page: http://<pi>:8090    New maps: ~/adam_maps    PIN: ~/adam_studio/pin.txt
Calibration PIN: ~/adam_studio/calibration_pin.txt (6767 until that file exists)
"""
import collections
import glob
import hmac
import http.client
import json
import math
import os
import re
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
USB = [os.environ.get('ADAM_LIDAR', '/dev/rplidar'), os.environ.get('ADAM_ESP', '/dev/esp32')]
USB_POWER = os.environ.get('ADAM_USB_POWER', '/usr/local/sbin/adam-usb-power')
WS = Path(os.environ.get('ADAM_WS', Path.home() / 'amr_ws'))
OWN = Path(os.environ.get('ADAM_MAPS', Path.home() / 'adam_maps'))
TEAM = WS / 'src/amr_nav/maps'
GRAPHS = Path(os.environ.get('AMR_FLEET_GRAPH_DIR', Path.home() / '.amr_fleet/graphs'))
TEAM_GRAPHS = WS / 'src/amr_fleet/graphs'
PORT = int(os.environ.get('ADAM_PORT', 8090))
UP = 8080                     # the team's dashboard server
LAST = OWN / '.last_map'
LAST_POSES = OWN / 'last_poses.json'
PIN_FILE = HERE / 'pin.txt'
CAL_PIN_FILE = HERE / 'calibration_pin.txt'
CAL_FILE = HERE / 'calibration.json'
NAME = re.compile(r'^[a-z0-9][a-z0-9_-]{0,31}$')


class Refused(Exception):
    pass


# ---------------------------------------------------------------- maps on disk
def maps():
    out = {}
    for d, own in ((TEAM, False), (OWN, True)):
        for y in sorted(d.glob('*.yaml')) if d.is_dir() else []:
            out.setdefault(y.stem, (y, own))
    return out


def places(name):
    for d in (GRAPHS, TEAM_GRAPHS):
        try:
            nodes = json.loads((d / (name + '.json')).read_text())['nodes']
            return sum(n.get('category') not in ('corridor', 'door', 'doorway', 'wait') for n in nodes)
        except (OSError, ValueError, KeyError):
            continue
    return 0


# ---------------------------------------------------------------- calibration
# name: (lowest, highest, original). Metres, m/s, rad/s; angle in degrees.
CAL = {
    'front': (0.05, 0.60, 0.23), 'back': (0.05, 0.60, 0.22), 'width': (0.20, 1.00, 0.590),
    'inflation': (0.10, 1.00, 0.45), 'falloff': (1.0, 30.0, 5.5),
    'stop_front': (0.08, 0.60, 0.22), 'stop_back': (0.08, 0.50, 0.18),
    'stop_side': (0.01, 0.20, 0.03), 'lookahead_stop': (0.5, 3.0, 1.2),
    'speed': (0.10, 0.25, 0.25), 'turn': (0.30, 0.80, 0.65), 'reach': (0.10, 0.40, 0.20), 'angle': (5.0, 45.0, 14.3),
    'wheel': (0.05, 0.30, 0.140), 'track': (0.20, 1.00, 0.470),
}
WHEELS = ('wheel', 'track')


def originals():
    return {k: v[2] for k, v in CAL.items()}


def calibration():
    out = originals()
    try:
        out.update({k: float(v) for k, v in json.loads(CAL_FILE.read_text()).items() if k in CAL})
    except (OSError, ValueError, TypeError, AttributeError):
        pass
    return out


def checked(new):
    """Complete, sensible settings, or a clear refusal."""
    out = calibration()
    for k, v in new.items():
        if k not in CAL:
            continue
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise Refused('One of the values is not a number.')
        lo, hi, _ = CAL[k]
        if not lo - 1e-9 <= v <= hi + 1e-9:
            raise Refused('A value is outside its allowed range.')
        out[k] = round(float(v), 4)
    corner = math.hypot(max(out['front'], out['back']), out['width'] / 2)
    if out['inflation'] < corner - 1e-6:
        raise Refused('The inflation radius must be at least %d mm, the distance to the robot\u2019s farthest corner.'
                      % math.ceil(corner * 1000))
    return out


def nav_settings(text, c):
    """The team's Nav2 settings with the calibrated values put in; only values that were changed are touched."""
    o, h = originals(), c['width'] / 2
    num = r'-?[\d.]+(?:e-?\d+)?'
    todo = []
    if any(c[k] != o[k] for k in ('front', 'back', 'width')):
        todo.append((r'(?m)^(\s*footprint:\s*).*$', "'[[%.4f, %.4f], [%.4f, %.4f], [%.4f, %.4f], [%.4f, %.4f]]'" % (
            c['front'], h, c['front'], -h, -c['back'], -h, -c['back'], h), 2))
    for k, name, want in (('inflation', 'inflation_radius', 2), ('falloff', 'cost_scaling_factor', 2),
                          ('lookahead_stop', 'max_allowed_time_to_collision_up_to_carrot', 1),
                          ('speed', 'max_linear_vel', 1), ('turn', 'rotate_to_heading_angular_vel', 1),
                          ('reach', 'xy_goal_tolerance', 1), ('angle', 'yaw_goal_tolerance', 1)):
        if c[k] != o[k]:
            v = math.radians(c[k]) if k == 'angle' else c[k]
            todo.append((r'(?m)^(\s*%s:\s*)%s' % (name, num), '%.4f' % v, want))
    if any(c[k] != o[k] for k in ('front', 'back', 'width', 'stop_front', 'stop_back', 'stop_side')):
        sy = h + c['stop_side']
        rx_f = c['front'] + min(c['stop_side'], 0.06)
        rx_b = c['back'] + min(c['stop_side'], 0.06)
        fx = c['front'] + c['stop_front']
        bx = c['back'] + c['stop_back']
        todo.append((
            r'(?m)^(\s*rotation:\s*\n\s*points:\s*).*$',
            '"[[%.4f, %.4f], [%.4f, %.4f], [%.4f, %.4f], [%.4f, %.4f]]"' % (rx_f, sy, rx_f, -sy, -rx_b, -sy, -rx_b, sy),
            1,
        ))
        todo.append((
            r'(?m)^(\s*translation_forward:\s*\n\s*points:\s*).*$',
            '"[[%.4f, %.4f], [%.4f, %.4f], [0.1500, %.4f], [0.1500, %.4f]]"' % (fx, sy, fx, -sy, -sy, sy),
            1,
        ))
        todo.append((
            r'(?m)^(\s*translation_backward:\s*\n\s*points:\s*).*$',
            '"[[-0.1500, %.4f], [-0.1500, %.4f], [%.4f, %.4f], [%.4f, %.4f]]"' % (sy, -sy, -bx, -sy, -bx, sy),
            1,
        ))
        todo.append((
            r'(?m)^(\s*stopped:\s*\n\s*points:\s*).*$',
            '"[[%.4f, %.4f], [%.4f, %.4f], [%.4f, %.4f], [%.4f, %.4f]]"' % (c['front'], h, c['front'], -h, -c['back'], -h, -c['back'], h),
            1,
        ))
    if c['speed'] != o['speed']:         # the last limiter before the motors
        todo.append((r'(?m)^(\s*max_velocity:\s*\[)%s' % num, '%.4f' % c['speed'], 1))
    for pat, new, want in todo:
        text, n = re.subn(pat, lambda m, new=new: m.group(1) + new, text)
        if n != want:
            raise Refused('The robot\u2019s navigation settings file has a different layout, so this could not be applied.')
    return text


# ---------------------------------------------------------------- team dashboard on 8080
def port_open():
    with socket.socket() as s:
        s.settimeout(0.3)
        return s.connect_ex(('127.0.0.1', UP)) == 0


def ask(path, body=None, timeout=4):
    c = http.client.HTTPConnection('127.0.0.1', UP, timeout=timeout)
    try:
        if body is None:
            c.request('GET', path)
        else:
            c.request('POST', path, json.dumps(body), {'Content-Type': 'application/json'})
        return json.loads(c.getresponse().read())
    finally:
        c.close()


def _load_last_pose(name):
    if not name:
        return None
    try:
        data = json.loads(LAST_POSES.read_text())
        p = data.get(name)
        if not isinstance(p, dict):
            return None
        x, y, th = float(p['x']), float(p['y']), float(p['theta'])
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(th)):
            return None
        return {'x': x, 'y': y, 'theta': th, 'positionInitialized': True}
    except (OSError, ValueError, KeyError, TypeError):
        return None


def _save_last_pose(name, pos):
    if not name or not isinstance(pos, dict) or not pos.get('positionInitialized'):
        return
    try:
        x, y, th = float(pos['x']), float(pos['y']), float(pos['theta'])
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(th)):
            return
    except (ValueError, KeyError, TypeError):
        return
    try:
        data = json.loads(LAST_POSES.read_text()) if LAST_POSES.is_file() else {}
        if not isinstance(data, dict):
            data = {}
    except (OSError, ValueError):
        data = {}
    prev = data.get(name)
    if isinstance(prev, dict):
        try:
            if (abs(float(prev['x']) - x) < 0.03 and abs(float(prev['y']) - y) < 0.03
                    and abs(math.atan2(math.sin(float(prev['theta']) - th), math.cos(float(prev['theta']) - th))) < 0.04):
                return
        except (ValueError, KeyError, TypeError):
            pass
    data[name] = {'x': round(x, 3), 'y': round(y, 3), 'theta': round(th, 4), 'ts': int(time.time())}
    try:
        OWN.mkdir(exist_ok=True)
        tmp = LAST_POSES.with_suffix('.tmp')
        tmp.write_text(json.dumps(data, indent=2))
        os.replace(tmp, LAST_POSES)
    except OSError:
        pass


# ---------------------------------------------------------------- PS5 DualSense Bluetooth
PS5_ENV_MAC = os.environ.get('ADAM_PS5_MAC', '').strip().upper()
MAC_RE = re.compile(r'([0-9A-Fa-f]{2}(?::[0-9A-Fa-f]{2}){5})')


class PS5Controller:
    """Monitors the paired PS5 DualSense controller and connects automatically by default."""

    def __init__(self):
        self.lock = threading.Lock()
        self.busy = False
        self.auto = True
        self.paired = False
        self.connected = False
        self.js_ready = False
        self.mac = PS5_ENV_MAC
        self.name = 'DualSense Wireless Controller'
        self.note = ''
        self._last_try = 0.0
        self._retry_wait = 12.0
        self._boot_tried = False
        self._has_bt = bool(shutil.which('bluetoothctl'))

    @staticmethod
    def _bt(*args, timeout=6):
        return subprocess.run(
            ['bluetoothctl', *args],
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=timeout,
        )

    def _find_paired(self):
        if PS5_ENV_MAC:
            return PS5_ENV_MAC, self.name
        try:
            r = self._bt('devices', 'Paired', timeout=4)
        except (OSError, subprocess.TimeoutExpired):
            return '', ''
        fallback = ('', '')
        for line in (r.stdout or '').splitlines():
            m = MAC_RE.search(line)
            if not m:
                continue
            mac = m.group(1).upper()
            name = line.split(m.group(1), 1)[1].strip()
            low = name.lower()
            if 'dualsense' in low or 'playstation' in low:
                return mac, name or 'DualSense Wireless Controller'
            if 'wireless controller' in low:
                fallback = (mac, name)
        return fallback

    def refresh(self):
        if not self._has_bt:
            with self.lock:
                self.paired = self.connected = False
                self.js_ready = bool(glob.glob('/dev/input/js*'))
                self.note = 'bluetoothctl is not installed.'
            return
        mac, name = self._find_paired()
        connected = False
        if mac:
            try:
                r = self._bt('info', mac, timeout=4)
                txt = r.stdout or ''
                connected = 'Connected: yes' in txt
                nm = re.search(r'(?m)^\s*Name:\s*(.+)$', txt)
                if nm:
                    name = nm.group(1).strip()
            except (OSError, subprocess.TimeoutExpired):
                pass
        js_ready = bool(glob.glob('/dev/input/js*'))
        with self.lock:
            self.mac = mac
            self.name = name or self.name
            self.paired = bool(mac)
            self.connected = connected
            self.js_ready = js_ready
            if not self.busy:
                if connected and js_ready:
                    self.note = ''
                elif connected:
                    self.note = 'Waiting for joystick input device.'
                elif not mac:
                    self.note = 'No paired PS5 controller found.'
                elif not self.auto:
                    self.note = 'Disconnected (auto-connect paused).'

    def _run_action(self, action):
        with self.lock:
            if self.busy:
                return
            self.busy = True
            mac = self.mac
            if action == 'connect':
                self.auto = True
                self.note = 'Connecting to controller...'
            elif action == 'disconnect':
                self.auto = False
                self.note = 'Disconnecting...'
        try:
            if not self._has_bt:
                with self.lock:
                    self.note = 'bluetoothctl is not installed.'
                return
            if not mac:
                mac, name = self._find_paired()
                with self.lock:
                    self.mac = mac
                    self.name = name or self.name
                    self.paired = bool(mac)
            if not mac:
                with self.lock:
                    self.note = 'No paired PS5 controller found.'
                return
            if action == 'connect':
                self._bt('power', 'on', timeout=4)
                r = self._bt('connect', mac, timeout=12)
                ok = r.returncode == 0 or 'Connection successful' in (r.stdout or '')
                if not ok:
                    with self.lock:
                        self._retry_wait = 60.0
                        self.note = 'Press the PS button to wake it. If it flashes and fails, re-pair with PS + Create.'
                else:
                    with self.lock:
                        self._retry_wait = 12.0
                        self.note = ''
            elif action == 'disconnect':
                self._bt('disconnect', mac, timeout=6)
                with self.lock:
                    self.note = 'Disconnected (auto-connect paused).'
        except (OSError, subprocess.TimeoutExpired):
            with self.lock:
                self.note = 'Controller did not answer. Press the PS button to wake it.'
        finally:
            with self.lock:
                self.busy = False
                self._last_try = time.monotonic()
            self.refresh()

    def request(self, action):
        if action not in ('connect', 'disconnect', 'auto'):
            raise Refused('Unknown controller action.')
        if action == 'auto':
            with self.lock:
                self.auto = True
                self._last_try = 0.0
            return 'auto'
        threading.Thread(target=self._run_action, args=(action,), daemon=True).start()
        return action

    def view(self):
        with self.lock:
            return {
                'paired': self.paired,
                'connected': self.connected,
                'js_ready': self.js_ready,
                'mac': self.mac,
                'name': self.name,
                'busy': self.busy,
                'auto': self.auto,
                'note': self.note,
            }

    def loop(self, closing_fn):
        self.refresh()
        while not closing_fn():
            now = time.monotonic()
            with self.lock:
                wait_s = 0.0 if not self._boot_tried else self._retry_wait
                should_try = (
                    self.auto and self.paired and not self.connected
                    and not self.busy and (now - self._last_try >= wait_s)
                )
            if should_try:
                discovering = False
                if self._has_bt:
                    try:
                        discovering = 'Discovering: yes' in (self._bt('show', timeout=3).stdout or '')
                    except (OSError, subprocess.TimeoutExpired):
                        pass
                if not discovering:
                    with self.lock:
                        self._boot_tried = True
                    self._run_action('connect')
            else:
                self.refresh()
            time.sleep(3.0)


# ---------------------------------------------------------------- the robot program (one at a time)
class Robot:
    """mode: idle, external, starting, nav, mapping, saving, stopping, failed"""

    def __init__(self):
        self.lock = threading.RLock()
        self.job = threading.Lock()      # one start / stop / save at a time
        self.mode, self.map, self.note = 'idle', None, ''
        self.epoch = 0
        self.child = None                # navigation or mapping
        self.base = None                 # LiDAR + motors, started first and kept running between maps
        self.scanning = False
        self.no_wheels = False
        self.tail = collections.deque(maxlen=60)
        self.pose = None                 # where to tell localization the robot is, once it is up
        self.pose_by_hand = False
        self.active = set()
        self.aborted = False
        self.closing = False
        self.restart_base = False
        self.esp_dips = 0
        self.esp_note = ''
        self.imu_ok = None
        self.imu_note = ''
        self.bridge_dead = False
        self.auto_loc = {'state': 'idle', 'hit_rate': None, 'ambiguous': False, 'note': ''}
        self.ps5 = PS5Controller()

    def set(self, mode, note='', **kw):
        with self.lock:
            self.mode, self.note = mode, note
            for k, v in kw.items():
                setattr(self, k, v)
            self.epoch += 1
        print(time.strftime('%H:%M:%S'), mode, self.map or '', note, flush=True)

    def view(self):
        with self.lock:
            m = maps()
            return {
                'mode': self.mode, 'map': self.map, 'note': self.note, 'epoch': self.epoch,
                'log': list(self.tail)[-8:] if self.mode == 'failed' else [],
                'cal': calibration(), 'cal0': originals(),
                'esp': {'dips': self.esp_dips, 'note': self.esp_note, 'imu_ok': self.imu_ok, 'imu_note': self.imu_note},
                'bridge_dead': self.bridge_dead,
                'auto_loc': dict(self.auto_loc),
                'ps5': self.ps5.view(),
                'maps': [{'name': n, 'own': own, 'places': places(n)} for n, (_, own) in sorted(m.items())],
            }

    # -- child processes
    def _run(self, cmd, base=False):
        (HERE / 'logs').mkdir(exist_ok=True)
        if base:
            self.scanning = False
            self.esp_dips = 0
            self.esp_note = ''
            self.imu_ok = None
            self.imu_note = ''
        else:
            self.tail.clear()
            self.active = set()
            self.aborted = self.no_wheels = self.bridge_dead = False
        p = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, start_new_session=True)
        if base:
            self.base = p
        else:
            self.child = p
        threading.Thread(target=self._read, args=(p, base), daemon=True).start()
        return p

    def _read(self, p, base):
        size = 0
        with open(HERE / 'logs' / ('lidar_motors.log' if base else 'last_run.log'), 'wb') as f:
            for raw in p.stdout:
                if size < 5_000_000:       # keep the SD card safe from endless warnings
                    f.write(raw)
                    f.flush()
                    size += len(raw)
                line = raw.decode(errors='replace').rstrip()
                self.tail.append(line[:300])
                if base:
                    if 'current scan mode' in line:
                        self.scanning = True
                    elif 'sllidar' in line and ('[ERROR]' in line or 'process has died' in line):
                        self.scanning = False
                    elif 'imu=ok' in line:
                        self.imu_ok = True
                        self.imu_note = ''
                    elif 'imu=FAIL' in line:
                        self.imu_ok = False
                        self.imu_note = line[line.find('imu=FAIL'):][:48]
                    elif 'ESP32 serial dip detected' in line or 'esp32 reboot detected' in line:
                        self.esp_dips += 1
                        self.esp_note = 'ESP32 reset/dip detected (%d); auto-reconnecting.' % self.esp_dips
                    elif 'ESP32 serial reconnected' in line:
                        self.esp_note = 'ESP32 reconnected after %d dip(s).' % self.esp_dips
                    continue
                if 'from base_footprint to odom did not become available' in line:
                    self.no_wheels = True   # wheel data went missing: restart the motors too next time
                if ('studio_bridge.py' in line or 'vda5050_bridge' in line) and ('process has died' in line or 'AttributeError' in line):
                    self.bridge_dead = True
                if 'Aborting bringup' in line:
                    self.aborted = True
                if 'Managed nodes are active' in line:
                    m = re.search(r'lifecycle_manager_\w+', line)
                    self.active.add(m.group(0) if m else 'manager%d' % len(self.active))
        p.wait()
        if (self.base if base else self.child) is not p or self.closing:
            return
        if base:
            self.base = None
        else:
            self.child = None
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        if self.mode in ('starting', 'nav', 'mapping', 'saving'):
            self.set('failed', 'The LiDAR and motor program stopped by itself.' if base else 'The robot program stopped by itself.')

    def _record_pose(self):
        if self.mode != 'nav' or not self.map or not port_open():
            return
        try:
            st = ask('/api/status', timeout=2)
            pos = (st.get('vda5050', {}).get('visualization') or st.get('vda5050', {}).get('state') or {}).get('agvPosition')
            _save_last_pose(self.map, pos)
        except (OSError, ValueError, KeyError, http.client.HTTPException):
            pass

    def _stop(self, base=False):
        """Stop navigation or mapping; with base=True also the LiDAR and motors."""
        self._record_pose()
        p, self.child = self.child, None
        self._end(p)
        end = time.time() + 5
        while p and port_open() and time.time() < end:
            time.sleep(0.2)
        if base:
            p, self.base = self.base, None
            self.scanning = False
            self._end(p)

    @staticmethod
    def _end(p):
        if p is None:
            return
        for sig, wait, group in ((signal.SIGINT, 15, False), (signal.SIGTERM, 5, True), (signal.SIGKILL, 3, True)):
            if p.poll() is not None:
                break
            try:
                os.killpg(p.pid, sig) if group else p.send_signal(sig)
                p.wait(wait)
            except ProcessLookupError:
                break
            except subprocess.TimeoutExpired:
                continue
        try:
            os.killpg(p.pid, signal.SIGKILL)      # anything the launch left behind
        except ProcessLookupError:
            pass

    @staticmethod
    def _hear(topic, kind, wait=15):
        """True once a message arrives on a topic."""
        p = subprocess.Popen(['ros2', 'topic', 'echo', '--once', topic, kind], stdin=subprocess.DEVNULL,
                             stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, start_new_session=True)
        try:
            return bool(p.communicate(timeout=wait)[0].strip()) and p.returncode == 0
        except subprocess.TimeoutExpired:
            return False
        finally:
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            p.wait()

    def _usb_power(self):
        """Switch the USB sockets off and on: the only thing besides pulling the cables that wakes a
        frozen USB-serial chip. Needs install_usb_fix.sh to have been run once."""
        if not os.path.exists(USB_POWER):
            print('USB power reset is not installed. Run: sudo bash %s/install_usb_fix.sh' % HERE, flush=True)
            return False
        self.set('starting', 'The USB link is frozen. Switching USB power off and on.')
        try:
            r = subprocess.run(['sudo', '-n', USB_POWER], capture_output=True, text=True, timeout=60)
        except (OSError, subprocess.TimeoutExpired) as e:
            print('USB power reset:', e, flush=True)
            return False
        print('USB power reset:', (r.stdout + r.stderr).strip()[-300:], flush=True)
        end = time.time() + 20
        while time.time() < end and not all(os.path.exists(d) for d in USB):
            time.sleep(0.5)
        time.sleep(3)                       # the ESP32 and LiDAR start up
        return r.returncode == 0

    def _hardware(self, fresh=False, power=False):
        """Bring up LiDAR and motors alone and wait until both really send data, before navigation starts."""
        fresh, self.restart_base = fresh or self.restart_base, False
        if self.base and self.base.poll() is None and self.scanning and not fresh:
            return True
        reset, bad = False, ''
        for turn in range(1, 4):
            if self.base:
                p, self.base = self.base, None
                self._end(p)
                time.sleep(2)
            if turn > 1 or power:
                reset = self._usb_power()
            gone = [n for n, d in zip(('LiDAR', 'motor controller (ESP32)'), USB) if not os.path.exists(d)]
            if gone:
                bad = ' and '.join(gone)
                continue
            self.set('starting', 'Starting the LiDAR and motors.' if turn == 1 else
                     'The %s did not answer. Trying again, attempt %d of 3.' % (bad or 'LiDAR', turn))
            p = self._run(self._base_cmd(), base=True)
            end, steady = time.time() + 30, None
            while time.time() < end and self.base is p and not (steady and time.time() - steady > 3):
                steady = (steady or time.time()) if self.scanning else None
                time.sleep(0.2)
            if self.base is not p:
                return False                # it stopped by itself; _read has already said so
            bad = [] if steady else ['LiDAR']
            if not self._hear('/odom', 'nav_msgs/msg/Odometry'):
                bad.append('motor controller (ESP32)')
            if not bad:
                return True
            bad = ' and '.join(bad)
        self.set('failed', 'The %s is not answering%s. Unplug both USB cables for 10 seconds, plug them back in and '
                 'try again.' % (bad, ', even after a USB power reset' if reset else ''))
        return False

    @staticmethod
    def _foreign():
        r = subprocess.run(['pgrep', '-f', 'lib/amr_base/base_node|lib/sllidar_ros2/sllidar_node'],
                           capture_output=True, text=True)
        return port_open() or bool(r.stdout.strip())

    # -- checks
    def _standing_still(self):
        """Refuse to stop the robot program mid-trip, while moving, or while a safety stop is on."""
        if self.mode not in ('nav', 'mapping') or not port_open():
            return None
        st = ask('/api/status')
        v = st.get('vda5050', {}).get('state') or {}
        h = st.get('health') or {}
        if h.get('estop'):
            raise Refused('Release the safety stop first.')
        if v.get('nodeStates') or h.get('waiting_confirmation'):
            raise Refused('A trip is active. Cancel it first.')
        vel = (st['vda5050'].get('visualization') or v).get('velocity') or {}
        if abs(vel.get('vx', 0)) > 0.02 or abs(vel.get('omega', 0)) > 0.05:
            raise Refused('The robot is moving. Wait until it stands still.')
        return (st['vda5050'].get('visualization') or v).get('agvPosition')

    def _begin(self):
        if self.mode == 'external' or (self.child is None and self.base is None and self._foreign()):
            raise Refused('The robot was started in a terminal. Stop it there with Ctrl+C first.')
        if not shutil.which('ros2'):
            raise Refused('ROS is not loaded in the terminal that runs ADAM Studio.')

    def _spawn(self, fn, *a):
        """Run a slow job in the background; the page follows along through /api/studio/state."""
        if not self.job.acquire(blocking=False):
            raise Refused('Still busy with the last request.')

        def go():
            try:
                fn(*a)
            except Exception as e:          # noqa: BLE001 - show any failure on the page
                self.set('failed', str(e))
            finally:
                self.job.release()
        threading.Thread(target=go, daemon=True).start()

    # -- modes
    def use(self, name, pose=None):
        if name not in maps():
            raise Refused('That map does not exist.')
        self._begin()
        self._standing_still()
        self._spawn(self._nav, name, pose)

    @staticmethod
    def _params():
        """Our own copy of the team's Nav2 settings: the calibrated values, and a longer start-up wait. On a
        busy Pi bt_navigator sometimes needs more than the 5 s in the original to find the costmap."""
        c = calibration()
        try:
            text = (WS / 'src/amr_nav/config/nav2_params_pi.yaml').read_text()
        except OSError:
            if c != originals():
                raise Refused('The robot\u2019s navigation settings file was not found, so the calibration cannot be used.')
            return []
        text = re.sub(r'(wait_for_service_timeout:\s*)\d+', r'\g<1>30000', nav_settings(text, c))
        (HERE / 'nav2_params_studio.yaml').write_text(text)
        return ['params_file:=%s' % (HERE / 'nav2_params_studio.yaml')]

    @staticmethod
    def _base_cmd():
        c, o = calibration(), originals()
        if all(c[k] == o[k] for k in WHEELS):
            return ['ros2', 'launch', 'amr_assembly_description', 'bringup.launch.py']
        return ['ros2', 'launch', str(HERE / 'studio_base.launch.py'),
                'wheel_radius:=%.5f' % (c['wheel'] / 2), 'wheel_separation:=%.5f' % c['track']]

    def calibrate(self, new):
        """Save new settings and, if a map is open, open it again with them."""
        if self.mode not in ('nav', 'idle', 'failed'):
            raise Refused({'external': 'The robot was started in a terminal. Stop it there with Ctrl+C first.',
                           'mapping': 'Save or throw away the new map first.'}.get(self.mode, 'Wait until the robot is ready.'))
        old = calibration()
        c = originals() if new.get('reset') else checked(new)
        try:
            nav_settings((WS / 'src/amr_nav/config/nav2_params_pi.yaml').read_text(), c)
        except OSError:
            raise Refused('The robot\u2019s navigation settings file was not found.')
        if c == old:
            return 'same'
        pose = self._standing_still()
        if self.job.locked():
            raise Refused('Still busy with the last request.')
        tmp = CAL_FILE.with_suffix('.tmp')
        tmp.write_text(json.dumps(c, indent=2))
        os.replace(tmp, CAL_FILE)
        if any(c[k] != old[k] for k in WHEELS):
            self.restart_base = True
        if self.mode != 'nav':
            self.set(self.mode, self.note)
            return 'saved'
        self._spawn(self._nav, self.map, pose)
        return 'restarting'

    @staticmethod
    def odometry():
        """What the wheels say about the position, without any correction from the map."""
        try:
            r = subprocess.run(['ros2', 'topic', 'echo', '--once', '--field', 'pose.pose', '/odom', 'nav_msgs/msg/Odometry'],
                               stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=15)
            x, y, _, _, _, z, w = [float(v) for v in re.findall(r'(?m)^\s*[xyzw]:\s*(\S+)', r.stdout)[:7]]
        except (subprocess.TimeoutExpired, ValueError):
            raise Refused('No wheel data from the motors.')
        return {'x': x, 'y': y, 'yaw': 2 * math.atan2(z, w)}

    def _nav(self, name, pose, power=False):
        yaml = maps()[name][0]
        if pose is None:
            pose = _load_last_pose(name)
        for turn in range(1, 4):
            self.set('stopping', 'Stopping the robot program.')
            self._stop()
            self.map, self.pose, self.pose_by_hand = name, pose, False
            if not self._hardware(fresh=power or self.no_wheels, power=power):
                return
            self.set('starting', 'Starting navigation. This takes about a minute.' if turn == 1 else
                     'Navigation did not start. Trying again, attempt %d of 3.' % turn, map=name, pose=pose, pose_by_hand=False)
            power = False
            p = self._run(['ros2', 'launch', str(HERE / 'studio_nav.launch.py'), 'map:=%s' % yaml,
                           'map_id:=%s' % name] + self._params())
            end = time.time() + 150
            while time.time() < end and self.child is p and not self.aborted:
                if self.active and port_open():
                    self.set('starting', 'Auto-locating on the map.', map=name)
                    self._auto_locate_on_start()
                    OWN.mkdir(exist_ok=True)
                    LAST.write_text(name)
                    self.set('nav')
                    return
                time.sleep(0.3)
            if self.child is not p:
                return                      # it crashed; _read has already said so
        self.set('failed', 'Navigation did not start after 3 tries. Restart the Pi and try again.')

    def _auto_locate_on_start(self):
        """Auto-locate by matching the live LiDAR scan against the map walls by default.
        Tries a fast snap near the last known pose first, then falls back to whole-map search."""
        pin = read_pin(PIN_FILE, '1234')
        headers = {'Content-Type': 'application/json', 'X-Pin': pin}
        def call(path, body, timeout=20):
            c = http.client.HTTPConnection('127.0.0.1', UP, timeout=timeout)
            try:
                c.request('POST', path, json.dumps(body), headers)
                return json.loads(c.getresponse().read())
            finally:
                c.close()

        self.auto_loc = {'state': 'running', 'hit_rate': None, 'ambiguous': False, 'note': 'Matching scan to map...'}
        deadline = time.time() + 14.0
        q = self.pose
        while time.time() < deadline and not self.pose_by_hand and not self.closing:
            # 1. Try fast local snap around last saved / carried-over pose
            if q:
                try:
                    res = call('/api/localize/snap', {
                        'x': q['x'], 'y': q['y'], 'theta': q['theta'],
                        'radius': 1.5, 'yaw_window_deg': 60.0,
                        'apply': True, 'min_hit_rate': 0.50,
                    }, timeout=12)
                    if res.get('ok') and res.get('applied'):
                        hr = float(res.get('hit_rate', 0.0))
                        amb = bool(res.get('ambiguous', False))
                        note = 'Auto-located near last spot (%d%% wall match)%s.' % (
                            round(hr * 100), ' — check red scan' if amb else '')
                        self.auto_loc = {'state': 'ok', 'hit_rate': hr, 'ambiguous': amb, 'note': note}
                        print(time.strftime('%H:%M:%S'), 'auto_loc', note, flush=True)
                        return
                    if not res.get('ok') and 'No fresh LiDAR' in str(res.get('error', '')):
                        time.sleep(0.8)
                        continue
                except (OSError, ValueError, KeyError, http.client.HTTPException):
                    time.sleep(0.8)
                    continue

            # 2. Fall back to whole-map global scan match
            try:
                res = call('/api/localize/global', {'apply': True, 'min_hit_rate': 0.55}, timeout=20)
                if res.get('ok') and res.get('applied'):
                    hr = float(res.get('hit_rate', 0.0))
                    amb = bool(res.get('ambiguous', False))
                    note = 'Auto-located on whole map (%d%% wall match)%s.' % (
                        round(hr * 100), ' — similar spot found, check red scan' if amb else '')
                    self.auto_loc = {'state': 'ok', 'hit_rate': hr, 'ambiguous': amb, 'note': note}
                    print(time.strftime('%H:%M:%S'), 'auto_loc', note, flush=True)
                    return
                if res.get('ok'):
                    # Weak global match; keep last pose if available
                    hr = float(res.get('hit_rate', 0.0))
                    note = 'Weak auto-locate (%d%% match). Use Set position if off.' % round(hr * 100)
                    self.auto_loc = {'state': 'weak', 'hit_rate': hr, 'ambiguous': True, 'note': note}
                    print(time.strftime('%H:%M:%S'), 'auto_loc', note, flush=True)
                    if q:
                        self._tell_pose()
                    return
            except (OSError, ValueError, KeyError, http.client.HTTPException):
                pass
            time.sleep(0.8)

        if self.pose_by_hand:
            self.auto_loc = {'state': 'manual', 'hit_rate': None, 'ambiguous': False, 'note': 'Position set manually.'}
            return
        self.auto_loc = {'state': 'weak', 'hit_rate': None, 'ambiguous': True, 'note': 'Auto-locate timed out. Use Auto-locate or Set position.'}
        if q:
            self._tell_pose()

    def _tell_pose(self):
        """Repeat where the robot stands until it reports that spot; early messages can get lost on a busy Pi."""
        q, good = self.pose, 0
        for _ in range(15):
            if not q or self.pose_by_hand or good > 1:
                return
            try:
                if not good:
                    ask('/api/vda5050/instant_action', {'actionType': 'initPosition', 'parameters': {
                        'x': q['x'], 'y': q['y'], 'theta': q['theta'], 'mapId': self.map}})
                time.sleep(1)
                now = ask('/api/status')['vda5050']['visualization']['agvPosition']
                near = now['positionInitialized'] and abs(now['x'] - q['x']) + abs(now['y'] - q['y']) < 0.4
                good = good + 1 if near else 0
            except (OSError, ValueError, KeyError, http.client.HTTPException):
                time.sleep(1)

    def reconnect(self):
        """The LiDAR or motors went quiet: reset their USB power and open the same map again. Skips the
        standing-still check, because without wheel data the last speed on record never changes."""
        if self.mode not in ('nav', 'failed') or self.map not in maps():
            raise Refused('Open a map first.')
        self._begin()
        pose = None
        try:
            st = ask('/api/status')
            if (st.get('health') or {}).get('estop'):
                raise Refused('Release the safety stop first.')
            pose = (st['vda5050'].get('visualization') or {}).get('agvPosition')
            ask('/api/vda5050/instant_action', {'actionType': 'cancelOrder', 'parameters': {}})
        except (OSError, ValueError, KeyError, http.client.HTTPException):
            pass
        self._spawn(self._nav, self.map, pose, True)

    def new_map(self):
        if self.mode == 'mapping':
            raise Refused('A new map is already being made.')
        self._begin()
        self._standing_still()
        self._spawn(self._mapping)

    def _mapping(self):
        back = self.map
        self.set('stopping', 'Stopping navigation.')
        self._stop()
        self.map, self.pose, self.back = None, None, back
        if not self._hardware(fresh=True):      # restarting the motors makes this spot (0, 0) of the new map
            return
        self.set('starting', 'Starting the mapping program.')
        p = self._run(['ros2', 'launch', str(HERE / 'studio_mapping.launch.py')])
        end = time.time() + 90
        while time.time() < end and self.child is p:
            try:
                if (ask('/api/status').get('map_info') or {}).get('source') == 'ros_topic':
                    self.set('mapping')
                    return
            except (OSError, ValueError, http.client.HTTPException):
                pass
            time.sleep(1)
        if self.child is p:
            self.set('failed', 'No map arrived from the LiDAR. Check that it is spinning and plugged in.')

    def save_map(self, title):
        name = re.sub(r'[^a-z0-9]+', '_', str(title).lower()).strip('_')[:32]
        if not NAME.match(name):
            raise Refused('Give the map a name with letters or numbers.')
        if name in maps():
            raise Refused('A map called %s already exists. Pick another name.' % name)
        if self.mode != 'mapping':
            raise Refused('No new map is being made.')
        pose = self._standing_still()
        self._spawn(self._save, name, pose)
        return name

    def _save(self, name, pose):
        self.set('saving', 'Saving the map.')
        tmp = OWN / '.saving'
        shutil.rmtree(tmp, ignore_errors=True)
        tmp.mkdir(parents=True)
        why = ''
        try:
            r = subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(tmp / name),
                                '--ros-args', '-p', 'save_map_timeout:=15.0', '-p', 'map_subscribe_transient_local:=true'],
                               capture_output=True, text=True, timeout=45)
            why = (r.stdout + r.stderr)[-300:]
        except subprocess.TimeoutExpired:
            why = 'timed out'
        pgm, yml = tmp / (name + '.pgm'), tmp / (name + '.yaml')
        if not (pgm.is_file() and yml.is_file() and pgm.stat().st_size > 100):
            print(why, flush=True)
            # nothing is lost: mapping keeps running, so the operator can press Save again
            self.set('mapping' if self.child else 'failed', 'The map was not saved. Try again in a few seconds.')
            return
        os.replace(pgm, OWN / pgm.name)
        os.replace(yml, OWN / yml.name)
        shutil.rmtree(tmp, ignore_errors=True)
        g = GRAPHS / (name + '.json')
        if not g.exists():               # the spot where mapping began is (0, 0): use it as the base
            g.parent.mkdir(parents=True, exist_ok=True)
            g.write_text(json.dumps({'map_id': name, 'edges': [], 'nodes': [{
                'id': 'dock', 'name': 'Base', 'category': 'dock', 'x': 0.0, 'y': 0.0, 'yaw': 0.0,
                'tolerance_xy': 0.25, 'wait_s': 0.0, 'description': 'Where mapping started'}]}, indent=2))
        self._nav(name, pose)

    def discard(self):
        if self.mode != 'mapping':
            raise Refused('No new map is being made.')
        self._standing_still()
        back = getattr(self, 'back', None)
        self._spawn(self._nav, back, None) if back in maps() else self._spawn(self._idle)

    def _idle(self):
        self.set('stopping', 'Stopping the robot program.')
        self._stop(base=True)
        self.set('idle', map=None)

    def stop(self):
        if self.mode == 'external':
            raise Refused('The robot was started in a terminal. Stop it there with Ctrl+C.')
        self._standing_still()
        self._spawn(self._idle)

    def delete(self, name):
        m = maps().get(name)
        if not m:
            raise Refused('That map does not exist.')
        if not m[1]:
            raise Refused('This map belongs to the robot workspace and is protected.')
        if name == self.map:
            raise Refused('This map is in use. Switch to another map first.')
        bin_ = OWN / 'deleted'
        bin_.mkdir(exist_ok=True)
        stamp = time.strftime('_%Y%m%d_%H%M%S')
        for ext in ('.yaml', '.pgm'):
            if (OWN / (name + ext)).exists():
                os.replace(OWN / (name + ext), bin_ / (name + stamp + ext))
        if (GRAPHS / (name + '.json')).exists():
            os.replace(GRAPHS / (name + '.json'), bin_ / (name + stamp + '.json'))
        self.set(self.mode, self.note)

    # -- notice a robot started from a terminal, so the two never fight over the hardware
    def watch(self):
        ticks = 0
        while not self.closing:
            time.sleep(2)
            ticks += 1
            if ticks % 5 == 0 and self.mode == 'nav':
                self._record_pose()
            if self.child is None and self.base is None and not self.job.locked():
                if self.mode == 'external' and not port_open():
                    self.set('idle', map=None)
                elif self.mode in ('idle', 'failed') and port_open():
                    self.set('external')

    def close(self, *_):
        if self.closing:
            return
        self.closing = True
        print('Stopping the robot. Please wait.', flush=True)
        self._stop(base=True)
        os._exit(0)


R = Robot()
bad_pin = threading.Lock()


def read_pin(f, first):
    try:
        return f.read_text().strip() or first
    except OSError:
        return first


def pin_ok(given, path, body):
    """The calibration PIN opens everything; the operator PIN opens everything except calibration."""
    def same(p):
        return hmac.compare_digest(given.encode(), p.encode())
    cal = path in ('/api/studio/calibrate', '/api/studio/odometry') or (path == '/api/studio/pin' and body.get('for') == 'calibration')
    return same(read_pin(CAL_PIN_FILE, '6767')) or (not cal and same(read_pin(PIN_FILE, '1234')))


def clear_trip():
    """The team's trip program gets stuck when a goal replaces another one, so end the old trip first."""
    try:
        if not (ask('/api/status')['vda5050'].get('state') or {}).get('nodeStates'):
            return
        ask('/api/vda5050/instant_action', {'actionType': 'cancelOrder', 'parameters': {}})
        time.sleep(2)
    except (OSError, ValueError, KeyError, http.client.HTTPException):
        pass


def needs_pin(path, body):
    if (path.startswith('/api/studio/') or path.startswith('/api/localize/')
            or path in ('/api/teleop', '/api/graph', '/api/navigate/pose', '/api/vda5050/order')):
        return True
    return path == '/api/vda5050/instant_action' and body.get('actionType') in ('clearEStop', 'initPosition')


# ---------------------------------------------------------------- web server
class Web(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, *a):
        pass

    def out(self, code, data, kind='application/json'):
        b = data if isinstance(data, bytes) else json.dumps(data).encode()
        self.send_response(code)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(b)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(b)

    def forward(self, method, body=None, timeout=10):
        c = http.client.HTTPConnection('127.0.0.1', UP, timeout=timeout)
        try:
            c.request(method, self.path, body, {'Content-Type': 'application/json'} if body is not None else {})
            r = c.getresponse()
            kind = r.getheader('Content-Type', 'application/octet-stream')
            if not kind.startswith('text/event-stream'):
                return self.out(r.status, r.read(), kind)
        except (OSError, http.client.HTTPException):
            c.close()
            return self.out(503, {'ok': False, 'error': 'the robot program is not running'})
        try:                                            # live stream: pass on as it arrives
            self.send_response(200)
            self.send_header('Content-Type', kind)
            self.send_header('Cache-Control', 'no-cache')
            self.send_header('Connection', 'close')
            self.end_headers()
            self.close_connection = True
            while True:
                b = r.read1(65536)
                if not b:
                    break
                self.wfile.write(b)
                self.wfile.flush()
        except (OSError, http.client.HTTPException):
            pass
        finally:
            c.close()

    def do_GET(self):
        p = self.path.split('?')[0]
        if p == '/api/studio/state':
            return self.out(200, R.view())
        if p.startswith('/api/'):
            return self.forward('GET')
        if p in ('/', '/index.html'):
            return self.out(200, (HERE / 'index.html').read_bytes(), 'text/html; charset=utf-8')
        self.out(404, {'error': 'not found'})

    def do_POST(self):
        p = self.path.split('?')[0]
        raw = self.rfile.read(min(int(self.headers.get('Content-Length') or 0), 2_000_000))
        try:
            body = json.loads(raw or b'{}')
            if not isinstance(body, dict):
                raise ValueError
        except ValueError:
            return self.out(400, {'ok': False, 'error': 'bad request'})
        if needs_pin(p, body) and not pin_ok(self.headers.get('X-Pin', ''), p, body):
            with bad_pin:
                time.sleep(1)                           # slows down guessing
            return self.out(403, {'ok': False, 'error': 'wrong PIN'})
        if p.startswith('/api/studio/'):
            try:
                do = p[len('/api/studio/'):]
                if do == 'pin':
                    res = None
                elif do == 'use':
                    res = R.use(str(body.get('map')))
                elif do == 'new':
                    res = R.new_map()
                elif do == 'save':
                    res = R.save_map(body.get('name', ''))
                elif do == 'discard':
                    res = R.discard()
                elif do == 'calibrate':
                    res = R.calibrate(body)
                elif do == 'odometry':
                    res = R.odometry()
                elif do == 'reconnect':
                    res = R.reconnect()
                elif do == 'ps5':
                    res = R.ps5.request(str(body.get('action', 'connect')))
                elif do == 'stop':
                    res = R.stop()
                elif do == 'delete':
                    res = R.delete(str(body.get('map')))
                else:
                    return self.out(404, {'ok': False, 'error': 'not found'})
                return self.out(200, {'ok': True, 'result': res})
            except Refused as e:
                return self.out(409, {'ok': False, 'error': str(e)})
            except (OSError, ValueError, KeyError, AttributeError, http.client.HTTPException):
                return self.out(503, {'ok': False, 'error': 'the robot did not answer. Try again.'})
        if R.mode in ('mapping', 'saving', 'starting', 'stopping') and (p.startswith('/api/navigate/') or p.startswith('/api/localize/') or p in ('/api/graph', '/api/vda5050/order')):
            return self.out(409, {'ok': False, 'error': 'navigation is not running'})
        if body.get('actionType') == 'initPosition' or p.startswith('/api/localize/'):
            R.pose_by_hand = True
        if R.mode == 'external' and p.startswith('/api/navigate/'):
            clear_trip()                                # started from a terminal: the team's own trip program
        self.forward('POST', raw, timeout=20 if p.startswith('/api/localize/') else 10)


def main():
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda *_: threading.Thread(target=R.close).start())
    try:
        web = ThreadingHTTPServer(('0.0.0.0', PORT), Web)
    except OSError:
        sys.exit('Port %d is in use. ADAM Studio is probably already running.' % PORT)
    web.daemon_threads = True
    print('ADAM Studio: open http://%s:%d in a browser' % (socket.gethostname(), PORT), flush=True)
    want = sys.argv[1] if len(sys.argv) > 1 else (LAST.read_text().strip() if LAST.is_file() else '')
    if R._foreign():
        R.set('external')
    elif want:
        try:
            R.use(want)
        except Refused as e:
            R.set('failed', str(e))
    threading.Thread(target=R.watch, daemon=True).start()
    threading.Thread(target=R.ps5.loop, args=(lambda: R.closing,), daemon=True).start()
    threading.Thread(target=web.serve_forever, daemon=True).start()
    while True:
        time.sleep(3600)


if __name__ == '__main__':
    main()
