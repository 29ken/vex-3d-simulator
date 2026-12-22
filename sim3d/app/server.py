#!/usr/bin/env python3
"""The app: put in a robot's CAD (or use V4's model), put in the code, run its autons, change any number and what is on the
field, and run them again. sh sim3d/app.sh starts it.

A small web server for this computer only (127.0.0.1). The page is index.html beside this file; the work is done by the same
tools as the command line: tools/build_any.py, run_any.py, study.py. One job runs at a time."""
import argparse
import json
import math
import os
import re
import signal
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
import field
import run_any

ROBOTS, CAD, OUT = run_any.ROBOTS, os.path.join(SIM, 'cad', 'added'), os.path.join(SIM, 'out', 'app')
CAD_TYPES = ('.step', '.stp', '.glb')
MOST_BYTES = 2 * 1024 ** 3
RUNS_KEPT = 12                                          # replays kept for each robot (about 4 MB each)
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
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors='replace', start_new_session=True)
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
                try:
                    os.killpg(self.process.pid, signal.SIGTERM)      # it and the simulator it runs
                except ProcessLookupError:
                    pass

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

def from_cad(name):
    folder = folder_of(name)
    if name == run_any.V4:
        raise Refused('V4\'s own model is built by tools/build-robot.py, not here.')
    return folder


def folder_of(name):
    if not re.fullmatch(r'[a-z0-9_]{1,60}', name or ''):
        raise Refused('No robot called that.')
    if name == run_any.V4:
        return field.MODEL
    folder = os.path.join(ROBOTS, name)
    if not os.path.isdir(folder):
        raise Refused('No robot called "%s".' % name)
    return folder


def kept_in(name):
    """Where the app keeps what it knows about a robot (V4's model is in git, so not there)"""
    folder = os.path.join(ROBOTS, name) if name == run_any.V4 else folder_of(name)
    os.makedirs(folder, exist_ok=True)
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
        for n in sorted(set(os.listdir(ROBOTS)) - {run_any.V4}):
            m = load(os.path.join(ROBOTS, n, 'map.json'))
            if m:
                out.append({'name': n, 'source': m['source'], 'kg': m['kg'], 'motors': len(m['motors']), 'built': os.path.getmtime(os.path.join(ROBOTS, n, 'map.json'))})
    return [{'name': run_any.V4}] + sorted(out, key=lambda r: -r['built'])


def robot(name):
    folder = folder_of(name)
    kept = load(os.path.join(kept_in(name), 'app.json'), {})
    kept.setdefault('code', (load(os.path.join(folder, 'wiring.json')) or {}).get('code') or ROOT)
    kept.setdefault('starts', {})
    kept['runs'] = [r for r in kept.get('runs', []) if os.path.exists(os.path.join(OUT, r['file']))]
    return {'v4': name == run_any.V4, 'settings': settings(name), 'pieces': field.pieces(), 'goals': field.GOALS, 'name': name, 'map': load(os.path.join(folder, 'map.json')), 'fixes': load(os.path.join(folder, 'fixes.json'), {}), 'wiring': load(os.path.join(folder, 'wiring.json')),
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


def settings(name):
    """The numbers this robot has, each with the value it has if nobody changes it (settings.json; for a robot from its CAD,
    what was found there and what was fitted to a real run)"""
    v4, folder = name == run_any.V4, folder_of(name)
    rows = [dict(s) for s in load(os.path.join(SIM, 'settings.json'))['settings'] if s.get('robots', 'both') in ('both', 'v4' if v4 else 'cad')]
    if v4:
        return rows
    m, fixes = load(os.path.join(folder, 'map.json')), load(os.path.join(folder, 'fixes.json'), {})
    if not m.get('lifts'):
        rows = [s for s in rows if s['group'] != 'Lift']
    if not m.get('bends'):
        rows = [s for s in rows if s['name'] != 'SIM3D_BEND']
    known = {'SIM3D_ROBOT_KG': (m['kg'], 'its weight in the CAD')}
    if m.get('lifts'):
        known['SIM3D_LIFT_IN_PER_DEG'] = (m['lifts'][0]['in_per_deg'], 'its CAD')
    for k, v in (fixes.get('measured') or {}).items():
        if v is not None and k in run_any.MEASURED:
            known[run_any.MEASURED[k]] = (v, 'fitted to a real run')
    for s in rows:
        if s['name'] in known and known[s['name']][0]:
            s['value'], s['from'] = known[s['name']]
            s['min'], s['max'] = min(s['min'], s['value'] * 0.5), max(s['max'], s['value'] * 1.5)
    return rows


def changed_numbers(name, given):
    """The numbers a person changed, checked: {name: value}, without those that are as they start"""
    if not isinstance(given or {}, dict):
        raise Refused('The numbers are {name: value}.')
    rows, out = {s['name']: s for s in settings(name)}, {}
    for k, v in (given or {}).items():
        s = rows.get(k)
        if not s:
            raise Refused('This robot has no number called %s.' % k)
        if 'choices' in s:
            if v not in [c[0] for c in s['choices']]:
                raise Refused('%s can\'t be "%s".' % (s['label'], v))
        elif isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not s['least'] <= v <= s['most']:
            raise Refused('%s: a number from %g to %g.' % (s['label'], s['least'], s['most']))
        if v != s['value']:
            out[k] = v
    at = lambda k: out.get(k, rows[k]['value'])
    if 'SIM3D_CLAW_OPEN_DEG' in rows and at('SIM3D_CLAW_OPEN_DEG') <= at('SIM3D_CLAW_SHUT_DEG'):
        raise Refused('The claw\'s arms have to open further than they shut.')
    return out


def changed_field(given):
    try:
        return field.checked(given or {})
    except field.Wrong as e:
        raise Refused(str(e))


def keep_changes(q):
    """What a person changed on the page: the numbers, the field, and the sets of both they named"""
    name, what = q.get('robot'), {}
    folder_of(name)
    if 'settings' in q:
        what['settings'] = changed_numbers(name, q['settings'])
    if 'field' in q:
        what['field'] = changed_field(q['field'])
        save(os.path.join(kept_in(name), 'field.json'), what['field'])
    if 'sets' in q:
        if not isinstance(q['sets'], dict) or len(q['sets']) > 50:
            raise Refused('At most 50 sets.')
        what['sets'] = {str(k)[:60]: {'settings': changed_numbers(name, (v or {}).get('settings')), 'field': changed_field((v or {}).get('field'))} for k, v in q['sets'].items()}
    replace(kept_in(name), **what)
    return {'ok': True}


def replace(folder, **what):
    with lock:
        path = os.path.join(folder, 'app.json')
        save(path, {**load(path, {}), **what})


def came_of(result):
    """A run's results (<replay>.json) in a few words, for the list of runs"""
    events = result.get('events', [])
    halves = {}
    for g in result['goals']:
        for colour, n in g['shown'].items():
            halves[colour] = halves.get(colour, 0) + n
    return {'took': sum(' took ' in e and ' preload ' not in e for e in events), 'halves': halves,
            'toggles': [[t['wall'], t['up'], t['seated']] for t in result['toggles'] if t['changes']], 'off': result['maxError'] if result.get('codeStart') else None, 'off_at': result['maxErrorAt'], 'seconds': result['seconds']}


def add_run(name, entry):
    path = os.path.join(kept_in(name), 'app.json')
    with lock:
        data = load(path, {})
        runs = [entry] + data.get('runs', [])
        data['runs'] = runs[:RUNS_KEPT]
        save(path, data)
    for old in runs[RUNS_KEPT:]:
        for end in ('.html', '.json', '.field.json'):
            f = os.path.join(OUT, os.path.basename(old['file'])[:-5] + end)
            if os.path.exists(f):
                os.remove(f)


def keep(folder, **what):
    """Adds to what is kept about a robot (app.json)"""
    path = os.path.join(folder, 'app.json')
    with lock:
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
        said = job.tool('run_any.py', folder, '--check', '--code', code)
        if name == run_any.V4:                          # no ports to match: only which autons there are
            autons = re.findall(r'^  (\S.*?) *$', said, re.M)
            keep(kept_in(name), code=code, autons=autons)
            return {'autons': autons}
        keep(kept_in(name), code=code)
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


def run_env(q, numbers, field_file):
    """What was changed on the page, as the simulator's options"""
    env = {**os.environ, **{k: str(v) for k, v in numbers.items()}}
    if q.get('speed'):
        env['SIM3D_AUTON_SPEED'] = '%g' % float(q['speed'])
    if field_file:
        env['SIM3D_FIELD'] = field_file
    return env


def run(q, how):
    folder, code = folder_of(q.get('robot')), code_folder(q.get('code'))
    name, args = q['robot'], run_args(q)
    numbers, things = changed_numbers(name, q.get('settings')), changed_field(q.get('field'))
    keep(kept_in(name), code=code, starts={args[0]: args[2]})
    os.makedirs(OUT, exist_ok=True)
    stem = '%s-%s-%x' % (name, slug(args[0]) or 'auton', time.time_ns() // 1000000)
    field_file = os.path.join(OUT, stem + '.field.json') if any(things.values()) else None
    if field_file:
        save(field_file, things)
    env = run_env(q, numbers, field_file)

    def steps(job):
        done = False
        try:
            out = one(job)
            done = how == 'run'
            return out
        finally:
            if not done:                                # stopped, failed, or only looked at: nothing of it is kept
                for f in os.listdir(OUT):
                    if f.startswith(stem + '.'):
                        os.remove(os.path.join(OUT, f))

    def one(job):
        if how == 'run':
            page = stem + '.html'
            text = job.tool('run_any.py', folder, *args, '--code', code, '--out', os.path.join(OUT, page), env=env)
            result = load(os.path.join(OUT, stem + '.json'))
            if not result or not os.path.exists(os.path.join(OUT, page)):
                raise Refused('The run left no results.')
            entry = {'file': page, 'auton': args[0], 'start': args[2], 'time': q.get('time') or None, 'speed': q.get('speed') or None, 'when': time.time(),
                     'settings': numbers, 'field': things, 'came': came_of(result)}
            add_run(name, entry)
            at = text.find(' after ')
            return {'page': '/out/' + page, 'run': entry, 'text': text[text.rfind('\n', 0, at) + 1:] if at > 0 else text}
        if how == 'spread':
            text = job.tool('study.py', 'spread', folder, *args, '--code', code, '--runs', str(max(4, min(40, int(q.get('runs') or 12)))), env=env)
            return {'text': text[text.rfind(' runs with the'):] if ' runs with the' in text else text}
        text = job.tool('study.py', 'compare', folder, *args, '--code', code, '--log', added(q.get('log')), *(['--fit'] if q.get('fit') else []), env=env)
        return {'text': text[max(0, text.find('As simulated now')):], 'fixes': load(os.path.join(folder, 'fixes.json'), {})}
    return start(how, name, steps)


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
                called = slug(os.path.splitext(name)[0]) or 'robot'
                return self.answer(200, build('v4_cad' if called == run_any.V4 else called, path).json())
            if size > 1 << 20:
                self.close_connection = True
                raise Refused('Too much.')
            q = json.loads(self.rfile.read(size) or b'{}')
            if url.path == '/api/keep':
                return self.answer(200, keep_changes(q))
            if url.path == '/api/build':                # with the person's corrections
                folder = from_cad(q.get('robot'))
                if not isinstance(q.get('fixes'), dict):
                    raise Refused('No corrections in that.')
                old = load(os.path.join(folder, 'map.json')) or {}
                if any(j.state == 'working' for j in jobs.values()):
                    raise Refused('Something is already running. Wait for it, or stop it.')
                save(os.path.join(folder, 'fixes.json'), q['fixes'])
                return self.answer(200, build(q['robot'], old.get('cad')).json())
            if url.path == '/api/motors':               # which port is which motor: no need to build again
                folder = from_cad(q.get('robot'))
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
    signal.signal(signal.SIGTERM, signal.default_int_handler)            # stopped another way: as Ctrl-C, so a run stops too
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        for j in jobs.values():
            j.stop()


if __name__ == '__main__':
    main()
