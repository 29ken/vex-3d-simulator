#!/usr/bin/env python3
"""The numbers and the field that can be changed (settings.json, tools/field.py), against the engine and through the app.
Under a minute.

  sim3d/.deps/venv/bin/python -I sim3d/tests/test_settings.py"""
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(SIM, 'tools'))
import field
import run_any
import study

bad = 0


def ok(what, good, got=''):
    global bad
    bad += not good
    print('%s  %s%s' % ('ok  ' if good else 'FAIL', what, '' if good else '   (got: %s)' % (got,)), flush=True)


with open(os.path.join(SIM, 'settings.json')) as f:
    rows = json.load(f)['settings']
numbers = {s['name']: s for s in rows if 'choices' not in s}
source = ''.join(open(os.path.join(SIM, p)).read() for p in ('engine3d.cpp', 'any-robot.h'))
ok('the engine knows every name in settings.json', not [s['name'] for s in rows if '"%s"' % s['name'] not in source], [s['name'] for s in rows if '"%s"' % s['name'] not in source])
ok('every slider holds its own value and stays within what can be typed', all(s['least'] <= s['min'] <= s['value'] <= s['max'] <= s['most'] for s in numbers.values()))

tmp = tempfile.mkdtemp(prefix='sim3d-test-')
program = run_any.build(run_any.ROOT, v4=True)
clean = {k: v for k, v in os.environ.items() if not k.startswith('SIM3D_')}


def run(name, seconds, things=None, **env):
    e = {**clean, **env, 'SIM3D_SAMPLES': os.path.join(tmp, name + '.csv')}
    if things:
        e['SIM3D_MODEL_DIR'] = field.make(field.MODEL, things)
    r = subprocess.run([program, 'Red Left 4', '--start', '-62.61,-4.86,90', '--time', str(seconds), '--out', os.path.join(tmp, name + '.html')], cwd=run_any.ROOT, env=e, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    path = os.path.join(tmp, name + '.json')
    if not os.path.exists(path):
        raise SystemExit(r.stdout[-1500:])
    page = open(os.path.join(tmp, name + '.html')).read()
    names = [p[0] for p in json.loads(re.search(r'"pieces":(\[\[.*?\]\]),', page).group(1))]
    first = json.loads('[' + re.search(r'"samples":\[\[[^\[]*\[((?:\[[^\]]*\],?)*)\]', page).group(1) + ']')
    return json.load(open(path)), {names[p[0]]: p[1:4] for p in first}, open(os.path.join(tmp, name + '.csv')).read(), page


other = {k: round(s['value'] * 1.1 + 0.01, 5) for k, s in numbers.items() if s.get('robots') != 'cad'}
things = {'remove': ['cup59', 'pin40'], 'move': {'cup47': [30, -40]}, 'add': [{'kind': 'pin', 'colours': ['blue', 'red'], 'x': 0, 'y': -40}, {'kind': 'cup', 'up': 'gray', 'x': 10, 'y': -40}, {'kind': 'block', 'x': 40, 'y': 0, 'size': [10, 12, 14], 'turn': 90}]}
with ThreadPoolExecutor(max_workers=4) as ex:
    jobs = [ex.submit(run, 'plain', 1.5), ex.submit(run, 'again', 1.5), ex.submit(run, 'other', 0.3, None, **{k: str(v) for k, v in other.items()}), ex.submit(run, 'field', 0.3, things)]
    plain, again, changed, moved = [j.result() for j in jobs]
used = plain[0]['settings']
off = {k: (s['value'], used.get(k)) for k, s in numbers.items() if s.get('robots') != 'cad' and (k not in used or abs(used[k] - s['value']) > 0.001 * max(abs(s['value']), 0.001))}
ok('settings.json says what the engine uses when nothing is set', not off, off)
off = {k: (v, changed[0]['settings'].get(k)) for k, v in other.items() if abs(changed[0]['settings'].get(k, 1e9) - v) > 1e-3 * max(1, abs(v))}
ok('each number set is the one used', not off, off)
ok('the robot weighs what it is told to', abs(float(re.search(r'"robotKg":([\d.]+)', changed[3]).group(1)) - other['SIM3D_ROBOT_KG']) < 0.002)
ok('the same run twice is the same', plain[2] == again[2])
ok('the goals are where tools/field.py has them', all(any(abs(g['x'] - h['x']) < 0.02 and abs(g['y'] - h['y']) < 0.02 and abs(g['top'] - h['top']) < 0.02 for h in field.GOALS) for g in plain[0]['goals']) and len(field.GOALS) == len(plain[0]['goals']))
at = moved[1]
near = lambda p, x, y, z: p and abs(p[0] - x) < 0.1 and abs(p[1] - y) < 0.1 and abs(p[2] - z) < 0.1
ok('pieces taken off are gone', 'cup59' not in at and 'pin40' not in at and 'cup59' in plain[1])
ok('a piece moved is where it was put', near(at.get('cup47'), 30, -40, 3.24), at.get('cup47'))
ok('a pin and a cup added stand where they were put', near(at.get('pinadd0'), 0, -40, 3.25) and near(at.get('cupadd1'), 10, -40, 3.24), (at.get('pinadd0'), at.get('cupadd1')))
ok('and a block', '"blocks":[[40.000,0.000,7.000,10.000,12.000,14.000,-1.5708]]' in moved[3], re.search(r'"blocks":.{80}', moved[3]).group(0))
ok('no changes: the model itself', field.make(field.MODEL, {}) == field.MODEL)
for what, wrong in (('an unknown piece', {'remove': ['pin99']}), ('text for a place', {'add': [{'kind': 'pin', 'x': '1', 'y': 0}]}), ('a colour there isn\'t', {'add': [{'kind': 'pin', 'x': 1, 'y': 0, 'colours': ['"/>', 'red']}]}), ('a place off the field', {'move': {'pin02': [500, 0]}})):
    try:
        field.make(field.MODEL, wrong)
        ok('refuses ' + what, False)
    except field.Wrong:
        ok('refuses ' + what, True)
os.environ['SIM3D_GRIP'] = '0.7'
ok('"How sure is it?" leaves alone a number that was set', 'SIM3D_GRIP' not in study.unknowns(field.MODEL) and 'SIM3D_SIDE_GRIP' in study.unknowns(field.MODEL))
del os.environ['SIM3D_GRIP']

# Through the app, on V4's own model. What the app keeps about V4 is put back after
kept, saved = os.path.join(run_any.ROBOTS, 'v4'), os.path.join(tmp, 'kept')
if os.path.isdir(kept):
    shutil.copytree(kept, saved)
out = os.path.join(SIM, 'out', 'app')
before = set(os.listdir(out)) if os.path.isdir(out) else set()
server = subprocess.Popen([sys.executable, '-I', '-u', os.path.join(SIM, 'app', 'server.py'), '--no-open', '--port', '8970'], stdout=subprocess.PIPE, text=True, env=clean)
BASE = re.search(r'http://[\d.]+:\d+', server.stdout.readline()).group(0)


def ask(url, data=None):
    r = urllib.request.Request(BASE + url, data=None if data is None else json.dumps(data).encode(), headers={'X-Sim3d': '1'})
    try:
        with urllib.request.urlopen(r, timeout=60) as f:
            return f.status, json.loads(f.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def wait(j):
    while j['state'] == 'working':
        time.sleep(0.1)
        j = ask('/api/job?id=%d&since=0' % j['id'])[1]
    return j


try:
    shutil.rmtree(kept, ignore_errors=True)
    v4 = ask('/api/robot?name=v4')[1]
    ok('the app has V4\'s own model, its numbers and the field\'s 73 pieces', v4['v4'] and len(v4['pieces']) == 73 and {s['name'] for s in v4['settings']} == {s['name'] for s in rows if s.get('robots') != 'cad'})
    ok('refuses a number out of range', ask('/api/keep', {'robot': 'v4', 'settings': {'SIM3D_GRIP': 99}})[0] == 400)
    ok('refuses a name that isn\'t a number of the simulator\'s', ask('/api/keep', {'robot': 'v4', 'settings': {'PATH': 1}})[0] == 400)
    what = {'robot': 'v4', 'code': run_any.ROOT, 'auton': 'Red Left 4', 'start': '-62.61,-4.86,90', 'time': 0.3, 'settings': {'SIM3D_GRIP': 0.7, 'SIM3D_SIDE_GRIP': 0.2}, 'field': things}
    code, j = ask('/api/run', {**what, 'time': 15})
    time.sleep(1.5)
    ask('/api/stop', {'id': j['id']})
    time.sleep(0.5)
    left = subprocess.run(['pgrep', '-f', 'out/app/v4-red_left_4'], stdout=subprocess.PIPE, text=True).stdout.split()
    ok('stopping a run stops the simulator too', wait(ask('/api/job?id=%d' % j['id'])[1])['state'] == 'stopped' and not left, left)
    j = wait(ask('/api/run', what)[1])
    entry = (j['result'] or {}).get('run', {})
    ok('runs with what was changed, and says so', j['state'] == 'done' and entry['settings'] == {'SIM3D_GRIP': 0.7} and entry['field']['remove'] == ['cup59', 'pin40'], j['lines'][-4:])
    real = json.load(open(os.path.join(out, entry['file'][:-5] + '.json')))
    ok('and the engine used it', real['settings']['SIM3D_GRIP'] == 0.7, real['settings']['SIM3D_GRIP'])
    ask('/api/keep', {'robot': 'v4', 'settings': {'SIM3D_GRIP': 0.7}, 'field': things, 'sets': {'mine': {'settings': {'SIM3D_GRIP': 0.8}, 'field': {}}}})
    app = ask('/api/robot?name=v4')[1]['app']
    ok('keeps the changes, the sets and the run for next time', app['settings'] == {'SIM3D_GRIP': 0.7} and len(app['field']['add']) == 3 and app['sets']['mine']['settings'] == {'SIM3D_GRIP': 0.8} and len(app['runs']) == 1)
finally:
    server.terminate()
    server.wait()
    shutil.rmtree(kept, ignore_errors=True)
    if os.path.isdir(saved):
        shutil.copytree(saved, kept)
    for f in set(os.listdir(out)) - before if os.path.isdir(out) else ():
        if f.startswith('v4-'):
            os.remove(os.path.join(out, f))
    shutil.rmtree(tmp)
print('\n%s' % ('all passed' if not bad else '%d FAILED' % bad))
sys.exit(bool(bad))
