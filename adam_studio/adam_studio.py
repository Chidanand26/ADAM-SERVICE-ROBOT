#!/usr/bin/env python3
"""ADAM Studio: one web page to drive ADAM, make maps, save them on the Pi and switch between them.

A separate add-on. It starts and stops the launch files that already exist in ~/amr_ws and
forwards the page's requests to the team's dashboard server on port 8080. It does not edit
anything inside ~/amr_ws.

  python3 ~/adam_studio/adam_studio.py            start on the last map used
  python3 ~/adam_studio/adam_studio.py roomtest   start on a chosen map

Page: http://<pi>:8090    New maps: ~/adam_maps    PIN: ~/adam_studio/pin.txt
"""
import collections
import hmac
import http.client
import json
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
WS = Path(os.environ.get('ADAM_WS', Path.home() / 'amr_ws'))
OWN = Path(os.environ.get('ADAM_MAPS', Path.home() / 'adam_maps'))
TEAM = WS / 'src/amr_nav/maps'
GRAPHS = Path(os.environ.get('AMR_FLEET_GRAPH_DIR', Path.home() / '.amr_fleet/graphs'))
TEAM_GRAPHS = WS / 'src/amr_fleet/graphs'
PORT = int(os.environ.get('ADAM_PORT', 8090))
UP = 8080                     # the team's dashboard server
LAST = OWN / '.last_map'
PIN_FILE = HERE / 'pin.txt'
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
        self.tail = collections.deque(maxlen=60)
        self.pose = None                 # where to tell localization the robot is, once it is up
        self.pose_by_hand = False
        self.active = set()
        self.aborted = False
        self.closing = False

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
                'maps': [{'name': n, 'own': own, 'places': places(n)} for n, (_, own) in sorted(m.items())],
            }

    # -- child processes
    def _run(self, cmd, base=False):
        (HERE / 'logs').mkdir(exist_ok=True)
        if base:
            self.scanning = False
        else:
            self.tail.clear()
            self.active = set()
            self.aborted = False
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
                    continue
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

    def _stop(self, base=False):
        """Stop navigation or mapping; with base=True also the LiDAR and motors."""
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

    def _hardware(self, fresh=False):
        """Bring up LiDAR and motors alone and wait for real scanning, while the Pi is not busy
        with anything else. Starting them together with Nav2 made the LiDAR time out."""
        if self.base and self.base.poll() is None and self.scanning and not fresh:
            return True
        for turn in range(1, 4):
            if self.base:
                p, self.base = self.base, None
                self._end(p)
                time.sleep(2)
            self.set('starting', 'Starting the LiDAR and motors.' if turn == 1 else
                     'The LiDAR did not answer. Trying again, attempt %d of 3.' % turn)
            p = self._run(['ros2', 'launch', 'amr_assembly_description', 'bringup.launch.py'], base=True)
            end, steady = time.time() + 30, None
            while time.time() < end and self.base is p:
                steady = (steady or time.time()) if self.scanning else None
                if steady and time.time() - steady > 3:
                    return True
                time.sleep(0.2)
            if self.base is not p:
                return False                # it stopped by itself; _read has already said so
        self.set('failed', 'The LiDAR is not answering. Unplug its USB cable for 10 seconds, plug it back in and try again.')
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
        """Our own copy of the team's Nav2 settings with a longer start-up wait. On a busy Pi
        bt_navigator sometimes needs more than the 5 s in the original to find the costmap."""
        try:
            src = (WS / 'src/amr_nav/config/nav2_params_pi.yaml').read_text()
            new, n = re.subn(r'(wait_for_service_timeout:\s*)\d+', r'\g<1>30000', src)
            if n:
                (HERE / 'nav2_params_studio.yaml').write_text(new)
                return ['params_file:=%s' % (HERE / 'nav2_params_studio.yaml')]
        except OSError:
            pass
        return []

    def _nav(self, name, pose):
        yaml = maps()[name][0]
        for turn in range(1, 4):
            self.set('stopping', 'Stopping the robot program.')
            self._stop()
            self.map, self.pose, self.pose_by_hand = name, pose, False
            if not self._hardware():
                return
            self.set('starting', 'Starting navigation. This takes about a minute.' if turn == 1 else
                     'Navigation did not start. Trying again, attempt %d of 3.' % turn, map=name, pose=pose, pose_by_hand=False)
            p = self._run(['ros2', 'launch', 'amr_fleet', 'pi_robot.launch.py', 'map:=%s' % yaml,
                           'launch_dashboard:=true', 'launch_bringup:=false'] + self._params())
            end = time.time() + 150
            while time.time() < end and self.child is p and not self.aborted:
                if self.active and port_open():
                    self._tell_pose()
                    time.sleep(1.0)
                    self._tell_pose()
                    OWN.mkdir(exist_ok=True)
                    LAST.write_text(name)
                    self.set('nav')
                    return
                time.sleep(0.3)
            if self.child is not p:
                return                      # it crashed; _read has already said so
        self.set('failed', 'Navigation did not start after 3 tries. Restart the Pi and try again.')

    def _tell_pose(self):
        q = self.pose
        if not q or self.pose_by_hand:
            return
        try:
            ask('/api/vda5050/instant_action', {'actionType': 'initPosition', 'parameters': {
                'x': q['x'], 'y': q['y'], 'theta': q['theta'], 'mapId': self.map}})
        except (OSError, ValueError):
            pass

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
        while not self.closing:
            time.sleep(2)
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


def pin():
    try:
        return PIN_FILE.read_text().strip() or '1234'
    except OSError:
        return '1234'


def needs_pin(path, body):
    if path.startswith('/api/studio/') or path in ('/api/teleop', '/api/graph', '/api/navigate/pose', '/api/vda5050/order'):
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

    def forward(self, method, body=None):
        c = http.client.HTTPConnection('127.0.0.1', UP, timeout=10)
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
        if needs_pin(p, body) and not hmac.compare_digest(self.headers.get('X-Pin', '').encode(), pin().encode()):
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
        if R.mode in ('mapping', 'saving', 'starting', 'stopping') and (p.startswith('/api/navigate/') or p in ('/api/graph', '/api/vda5050/order')):
            return self.out(409, {'ok': False, 'error': 'navigation is not running'})
        if body.get('actionType') == 'initPosition':
            R.pose_by_hand = True
        self.forward('POST', raw)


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
    threading.Thread(target=web.serve_forever, daemon=True).start()
    while True:
        time.sleep(3600)


if __name__ == '__main__':
    main()
