#!/usr/bin/env python3
"""The app: put in a robot's CAD, check what was found, put in the code, run its autons. sh sim3d/app.sh starts it.

A small web server for this computer only (127.0.0.1). The page is index.html beside this file; the work is done by the same
tools as the command line: tools/build_any.py, run_any.py, study.py. One job runs at a time."""
import argparse
import json
import os
import re
import subprocess
import sys
import threading
import time
import urllib.parse
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

APP = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.dirname(APP)
ROOT = os.path.dirname(SIM)
sys.path.insert(0, os.path.join(SIM, 'tools'))
import run_any

ROBOTS, CAD, OUT = run_any.ROBOTS, os.path.join(SIM, 'cad', 'added'), os.path.join(SIM, 'out', 'app')
CAD_TYPES = ('.step', '.stp', '.glb')
MOST_BYTES = 2 * 1024 ** 3
slug = lambda name: re.sub(r'[^a-z0-9]+', '_', name.lower()).strip('_')[:60]


class Refused(Exception):
    pass


# ---------------------------------------------------------------------------------------------------------------
# Jobs: one at a time, each a program of tools/ whose lines the page shows as they come

class Job:
    count = 0

    def __init__(self, what, robot, steps):
        Job.count += 1
        self.id, self.what, self.robot, self.steps = Job.count, what, robot, steps
        self.lines, self.state, self.result, self.process, self.started = [], 'working', None, None, time.time()

    def run(self):
        try:
            self.result = self.steps(self)
            self.state = 'done' if self.state == 'working' else self.state
        except (Refused, SystemExit) as e:
            self.lines.append(str(e))
            self.state = 'failed' if self.state == 'working' else self.state
        except Exception as e:                          # a fault of the app's own: say what, and keep serving
            self.lines.append('%s: %s' % (type(e).__name__, e))
            self.state = 'failed' if self.state == 'working' else self.state

    def tool(self, name, *args, env=None):
        """Runs one of tools/ to its end, its lines going to the page. Returns what it printed."""
        self.process = subprocess.Popen([sys.executable, '-I', '-u', os.path.join(SIM, 'tools', name), *args], cwd=ROOT, env=env, stdin=subprocess.DEVNULL,
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors='replace')
        said = []
        for line in self.process.stdout:
            said.append(line.rstrip())
            self.lines.append(line.rstrip())
        if self.process.wait() and self.state == 'working':
            raise Refused('It stopped before it finished.')
        if self.state != 'working':
            raise Refused('Stopped.')
        return '\n'.join(said)

    def stop(self):
        if self.state == 'working':
            self.state = 'stopped'
            if self.process and self.process.poll() is None:
                self.process.terminate()

    def json(self, since=0):
        return {'id': self.id, 'what': self.what, 'robot': self.robot, 'state': self.state, 'lines': self.lines[since:], 'upto': len(self.lines),
                'result': self.result, 'seconds': round(time.time() - self.started, 1)}


jobs, lock = {}, threading.Lock()


def start(what, robot, steps):
    with lock:
        if any(j.state == 'working' for j in jobs.values()):
            raise Refused('Something is already running. Wait for it, or stop it.')
        j = Job(what, robot, steps)
        jobs[j.id] = j
    threading.Thread(target=j.run, daemon=True).start()
    return j


# ---------------------------------------------------------------------------------------------------------------
# What the page can ask for

def folder_of(name):
    if not re.fullmatch(r'[a-z0-9_]{1,60}', name or ''):
        raise Refused('No robot called that.')
    folder = os.path.join(ROBOTS, name)
    if not os.path.isdir(folder):
        raise Refused('No robot called "%s".' % name)
    return folder


def load(path, default=None):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return default


def save(path, data):
    part = path + '.part'
    with open(part, 'w') as f:
        json.dump(data, f, indent=1)
    os.replace(part, path)


def robots():
    out = []
    if os.path.isdir(ROBOTS):
        for n in sorted(os.listdir(ROBOTS)):
            m = load(os.path.join(ROBOTS, n, 'map.json'))
            if m:
                out.append({'name': n, 'source': m['source'], 'kg': m['kg'], 'motors': len(m['motors']), 'built': os.path.getmtime(os.path.join(ROBOTS, n, 'map.json'))})
    return sorted(out, key=lambda r: -r['built'])


def robot(name):
    folder = folder_of(name)
    kept = load(os.path.join(folder, 'app.json'), {})
    kept.setdefault('code', (load(os.path.join(folder, 'wiring.json')) or {}).get('code') or ROOT)
    kept.setdefault('starts', {})
    return {'name': name, 'map': load(os.path.join(folder, 'map.json')), 'fixes': load(os.path.join(folder, 'fixes.json'), {}), 'wiring': load(os.path.join(folder, 'wiring.json')),
            'app': kept, 'routes': routes(kept['code'])}


def routes(code):
    """Start positions, for a code folder that lists them as sim3d/routes.txt does"""
    out = {}
    path = os.path.join(os.path.expanduser(code), 'sim3d', 'routes.txt')
    if os.path.exists(path):
        for line in open(path, errors='replace'):
            if '|' in line and not line.startswith('#'):
                name, at = line.strip().split('|', 1)
                out[name.strip()] = at.strip()
    return out


def keep(folder, **what):
    path = os.path.join(folder, 'app.json')
    kept = load(path, {})
    for k, v in what.items():
        kept[k] = {**kept.get(k, {}), **v} if isinstance(v, dict) else v
    save(path, kept)


def build(name, cad):
    if not os.path.exists(cad or ''):
        raise Refused('The CAD file this robot was built from isn\'t there any more: %s. Put it in again.' % cad)
    return start('build', name, lambda job: job.tool('build_any.py', cad, '--name', name) and {'robot': name})


def code_folder(path):
    path = os.path.abspath(os.path.expanduser((path or '').strip()))
    if not os.path.exists(os.path.join(path, 'include', 'main.h')) or not os.path.isdir(os.path.join(path, 'src')):
        raise Refused('%s isn\'t a PROS project: it needs src/ and include/main.h.' % path)
    return path


def check(name, code):
    folder, code = folder_of(name), code_folder(code)

    def steps(job):
        job.tool('run_any.py', folder, '--check', '--code', code)
        keep(folder, code=code)
        return {'wiring': load(os.path.join(folder, 'wiring.json')), 'routes': routes(code)}
    return start('check', name, steps)


def run_args(q):
    at = re.fullmatch(r'\s*(-?[\d.]+)\s*,\s*(-?[\d.]+)\s*,\s*(-?[\d.]+)\s*', q.get('start') or '')
    if not at:
        raise Refused('Where the robot starts: X, Y, HEADING (inches from the middle of the field, degrees).')
    args = [str(q.get('auton') or 'autonomous').lstrip('-'), '--start', ','.join(at.groups())]
    if q.get('time'):
        args += ['--time', '%g' % float(q['time'])]
    return args


def run_env(q):
    """The auton speed asked for on the page (nothing: as the code has it)"""
    if not q.get('speed'):
        return None
    return {**os.environ, 'SIM3D_AUTON_SPEED': '%g' % float(q['speed'])}


def run(q, how):
    folder, code = folder_of(q.get('robot')), code_folder(q.get('code'))
    args, env = run_args(q), run_env(q)
    keep(folder, code=code, starts={args[0]: args[2]})
    os.makedirs(OUT, exist_ok=True)

    def steps(job):
        if how == 'run':
            page = '%s-%s.html' % (q['robot'], slug(args[0]) or 'auton')
            text = job.tool('run_any.py', folder, *args, '--code', code, '--out', os.path.join(OUT, page), env=env)
            at = text.find(' after ')
            return {'page': '/out/%s?%d' % (page, time.time()), 'text': text[text.rfind('\n', 0, at) + 1:] if at > 0 else text}
        if how == 'spread':
            text = job.tool('study.py', 'spread', folder, *args, '--code', code, '--runs', str(max(4, min(40, int(q.get('runs') or 12)))), env=env)
            return {'text': text[text.rfind(' runs with the'):] if ' runs with the' in text else text}
        text = job.tool('study.py', 'compare', folder, *args, '--code', code, '--log', added(q.get('log')), *(['--fit'] if q.get('fit') else []), env=env)
        return {'text': text[max(0, text.find('As simulated now')):], 'fixes': load(os.path.join(folder, 'fixes.json'), {})}
    return start(how, q['robot'], steps)


def added(name):
    path = os.path.join(CAD, os.path.basename(name or ''))
    if not name or not os.path.exists(path):
        raise Refused('Put in the log first.')
    return path


TYPES = {'.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8', '.json': 'application/json'}


class Handler(BaseHTTPRequestHandler):
    server_version, protocol_version = 'sim3d', 'HTTP/1.1'

    def log_message(self, *a):
        pass

    def answer(self, code, body, kind='application/json'):
        if not isinstance(body, bytes):
            body = json.dumps(body).encode()
        self.send_response(code)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.end_headers()
        self.wfile.write(body)

    def allowed(self):
        """Only this computer's own page. Another website open in the browser can reach 127.0.0.1 too, but not with this
        Host, and it can't send the X-Sim3d header here without asking first (which nothing answers)."""
        port = self.server.server_address[1]
        ok = self.headers.get('Host') in ('127.0.0.1:%d' % port, 'localhost:%d' % port)
        if self.command == 'POST':
            ok = ok and self.headers.get('X-Sim3d') == '1'
        if not ok:
            self.close_connection = True
            self.answer(403, {'error': 'Not from here.'})
        return ok

    def file(self, top, name):
        path = os.path.realpath(os.path.join(top, name))
        if not path.startswith(os.path.realpath(top) + os.sep) or not os.path.isfile(path) or os.path.splitext(path)[1] not in TYPES:
            return self.answer(404, {'error': 'Not found.'})
        with open(path, 'rb') as f:
            self.answer(200, f.read(), TYPES[os.path.splitext(path)[1]])

    def do_GET(self):
        if not self.allowed():
            return
        url = urllib.parse.urlparse(self.path)
        path, q = urllib.parse.unquote(url.path), dict(urllib.parse.parse_qsl(url.query))
        try:
            if path == '/':
                return self.file(APP, 'index.html')
            if path == '/three.min.js':
                return self.file(os.path.join(SIM, '.deps', 'three'), 'three.min.js')
            if path == '/api/robots':
                now = [j for j in jobs.values() if j.state == 'working']
                return self.answer(200, {'robots': robots(), 'job': now[0].json() if now else None})
            if path == '/api/robot':
                return self.answer(200, robot(q.get('name')))
            if path == '/api/job':
                j = jobs.get(int(q.get('id') or 0))
                return self.answer(200, j.json(int(q.get('since') or 0))) if j else self.answer(404, {'error': 'No such job.'})
            if path.startswith('/drawing/'):
                return self.file(folder_of(path[9:].removesuffix('.js')), 'robot-render.js')
            if path.startswith('/out/'):
                return self.file(OUT, path[5:])
            self.answer(404, {'error': 'Not found.'})
        except Refused as e:
            self.answer(400, {'error': str(e)})
        except (ValueError, KeyError) as e:
            self.answer(400, {'error': 'That request doesn\'t make sense: %s' % e})

    def do_POST(self):
        if not self.allowed():
            return
        url = urllib.parse.urlparse(self.path)
        q = dict(urllib.parse.parse_qsl(url.query))
        size = int(self.headers.get('Content-Length') or 0)
        try:
            if url.path == '/api/add':                  # a CAD file or a run log: its bytes are the body
                name = re.sub(r'[^A-Za-z0-9._ -]+', '_', os.path.basename(q.get('name') or ''))[-100:].lstrip('.')
                end = os.path.splitext(name)[1].lower()
                if end not in CAD_TYPES + ('.csv',) or not 0 < size < MOST_BYTES:
                    self.close_connection = True
                    raise Refused('That is a %s file. Export the whole robot as STEP (.step) and put that in.' % (end or 'nameless'))
                os.makedirs(CAD, exist_ok=True)
                path = os.path.join(CAD, name)
                part = '%s.%d.part' % (path, threading.get_ident())
                with open(part, 'wb') as f:
                    left = size
                    while left:
                        chunk = self.rfile.read(min(left, 1 << 20))
                        if not chunk:
                            break
                        f.write(chunk)
                        left -= len(chunk)
                if left:
                    os.remove(part)
                    raise Refused('The file didn\'t arrive whole. Try again.')
                os.replace(part, path)
                if end == '.csv':
                    return self.answer(200, {'log': name})
                return self.answer(200, build(slug(os.path.splitext(name)[0]) or 'robot', path).json())
            if size > 1 << 20:
                self.close_connection = True
                raise Refused('Too much.')
            q = json.loads(self.rfile.read(size) or b'{}')
            if url.path == '/api/build':                # with the person's corrections
                folder = folder_of(q.get('robot'))
                if not isinstance(q.get('fixes'), dict):
                    raise Refused('No corrections in that.')
                old = load(os.path.join(folder, 'map.json')) or {}
                if any(j.state == 'working' for j in jobs.values()):
                    raise Refused('Something is already running. Wait for it, or stop it.')
                save(os.path.join(folder, 'fixes.json'), q['fixes'])
                return self.answer(200, build(q['robot'], old.get('cad')).json())
            if url.path == '/api/motors':               # which port is which motor: no need to build again
                folder = folder_of(q.get('robot'))
                fixes = load(os.path.join(folder, 'fixes.json'), {})
                fixes['motors'] = q.get('motors') or {}
                save(os.path.join(folder, 'fixes.json'), fixes)
                return self.answer(200, check(q['robot'], q.get('code')).json())
            if url.path == '/api/check':
                return self.answer(200, check(q.get('robot'), q.get('code')).json())
            if url.path in ('/api/run', '/api/spread', '/api/compare'):
                return self.answer(200, run(q, url.path[5:]).json())
            if url.path == '/api/stop':
                j = jobs.get(int(q.get('id') or 0))
                if j:
                    j.stop()
                return self.answer(200, {'ok': True})
            self.answer(404, {'error': 'Not found.'})
        except Refused as e:
            self.answer(400, {'error': str(e)})
        except (ValueError, KeyError, TypeError) as e:
            self.answer(400, {'error': 'That request doesn\'t make sense: %s' % e})


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--port', type=int, default=8901)
    ap.add_argument('--no-open', action='store_true', help='don\'t open the browser')
    a = ap.parse_args()
    server = None
    for port in range(a.port, a.port + 20):
        try:
            server = ThreadingHTTPServer(('127.0.0.1', port), Handler)
            break
        except OSError:
            continue
    if not server:
        sys.exit('No free port near %d.' % a.port)
    server.daemon_threads = True
    at = 'http://127.0.0.1:%d/' % server.server_address[1]
    print('The robot simulator is at %s  (Ctrl-C here stops it)' % at, flush=True)
    if not a.no_open:
        webbrowser.open(at)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        for j in jobs.values():
            j.stop()


if __name__ == '__main__':
    main()
