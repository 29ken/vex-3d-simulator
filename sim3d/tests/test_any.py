#!/usr/bin/env python3
"""Any robot, from its CAD file to its auton, through the app as a person uses it: a second robot (make_robot.py: a four-bar
arm, an intake, nothing like V4) and a plain PROS project for it (code_b). Each number checked is worked out by hand from the
gears and wheels. About a minute.

  sim3d/.deps/venv/bin/python -I sim3d/tests/test_any.py"""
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

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(SIM, 'tools'))
NAME = 'test_robot_b_%d' % os.getpid()
bad = 0


def ok(what, good, got=''):
    global bad
    bad += not good
    print('%s  %s%s' % ('ok  ' if good else 'FAIL', what, '' if good else '   (got: %s)' % (got,)), flush=True)


def ask(url, data=None, kind='application/json', headers=None):
    r = urllib.request.Request(BASE + url, data=data, headers={**({'X-Sim3d': '1', 'Content-Type': kind} if data is not None else {}), **(headers or {})})
    try:
        with urllib.request.urlopen(r, timeout=60) as f:
            return f.status, f.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


def job(answer):
    code, body = answer
    j = json.loads(body)
    if code != 200:
        return {'state': 'refused', 'lines': [j.get('error')], 'result': None}
    lines = j['lines']
    while j['state'] == 'working':
        time.sleep(0.3)
        j = json.loads(ask('/api/job?id=%d&since=0' % j['id'])[1])
        lines = j['lines']
    return {**j, 'lines': lines}


tmp = tempfile.mkdtemp(prefix='sim3d-test-')
cad = os.path.join(tmp, NAME + '.glb')
subprocess.run([sys.executable, '-I', os.path.join(HERE, 'make_robot.py'), cad], check=True, stdout=subprocess.DEVNULL)
server = subprocess.Popen([sys.executable, '-I', '-u', os.path.join(SIM, 'app', 'server.py'), '--no-open', '--port', '8960'], stdout=subprocess.PIPE, text=True)
BASE = re.search(r'http://[\d.]+:\d+', server.stdout.readline()).group(0)
added = [os.path.join(SIM, 'cad', 'added', NAME + '.glb'), os.path.join(SIM, 'cad', 'added', NAME + '.csv')]
try:
    # Who it answers
    ok('refuses another website\'s address', ask('/api/robots', headers={'Host': 'example.com'})[0] == 403)
    ok('refuses a request another page could send', ask('/api/stop', b'{}', headers={'X-Sim3d': ''})[0] == 403)
    ok('serves nothing outside its folders', ask('/out/..%2f..%2froutes.txt')[0] == 404)
    ok('refuses a file that isn\'t CAD', ask('/api/add?name=robot.f3d', b'x')[0] == 400)

    # The CAD
    j = job(ask('/api/add?name=%s.glb' % NAME, open(cad, 'rb').read(), 'application/octet-stream'))
    ok('builds the robot from its CAD', j['state'] == 'done', j['lines'][-3:])
    m = json.loads(ask('/api/robot?name=' + NAME)[1])['map']
    joints = {x['label']: x for x in m['joints']}
    drive = [x for x in m['motors'] if x['role'] == 'drive']
    ok('4 drive motors, 2 a side, geared 36 : 60', len(drive) == 4 and sum(x['side'] == 'left' for x in drive) == 2 and all(abs(abs(x['turns']) - 60 / 36) < 1e-6 for x in drive), drive)
    ok('drive wheels 3.25 in', all(abs(w['radius'] - 1.625) < 0.01 for w in m['wheels']), m['wheels'])
    arm = [x for x in m['motors'] if 'arm' in x['joints']]
    ok('2 motors on the arm, 84 : 12', len(arm) == 2 and all(abs(abs(x['joints']['arm']) - 7) < 1e-6 for x in arm), arm)
    ok('a four-bar: the intake stays level as the arm goes up', all(abs(r[1].get('intake', 0) + r[1].get('arm', 0)) < 0.002 for t in m['moves'] if t['joint'] == 'arm' for r in t['rows']))
    intake = [x for x in m['motors'] if x['watts'] == 5.5]
    ok('a 5.5 W motor on the intake, chained 24 : 12', len(intake) == 1 and abs(abs(list(intake[0]['joints'].values())[0]) - 0.5) < 1e-6, intake)
    ok('its drawing', ask('/drawing/%s.js' % NAME)[1][:20].startswith(b'// Written by'))

    # A correction, kept when it is built again
    lo, hi = joints['Arm']['range']
    j = job(ask('/api/build', json.dumps({'robot': NAME, 'fixes': {'total_kg': 6.0, 'joints': {'Arm': {'range': [lo, 60]}}}}).encode()))
    m = json.loads(ask('/api/robot?name=' + NAME)[1])['map']
    top = {x['label']: x for x in m['joints']}['Arm']['range'][1]
    ok('builds again with a person\'s corrections', j['state'] == 'done' and abs(m['kg'] - 6.0) < 0.02 and 58 < top <= 60, (m['kg'], top))

    # The code
    code = os.path.join(HERE, 'code_b')
    j = job(ask('/api/check', json.dumps({'robot': NAME, 'code': code}).encode()))
    ok('reads a plain PROS project', j['state'] == 'done', j['lines'][-6:])
    w = j['result']['wiring']
    port = {x['port']: next(y for y in m['motors'] if y['id'] == x['motor']) for x in w['wires']}
    ok('ports 1 and 2 on the left wheels, 3 and 4 on the right', all(port[p]['side'] == s for p, s in ((1, 'left'), (2, 'left'), (3, 'right'), (4, 'right'))))
    ok('ports 8 and 9 on the arm, 5 on the intake', 'arm' in port[8]['joints'] and 'arm' in port[9]['joints'] and port[5]['watts'] == 5.5)
    ok('nothing wrong with its ports\' signs', not any('Check on the robot' in n for n in w['notes']), w['notes'])

    # The auton
    j = job(ask('/api/run', json.dumps({'robot': NAME, 'code': code, 'auton': 'autonomous', 'start': '-40,0,90'}).encode()))
    ok('runs its auton', j['state'] == 'done', j['lines'][-6:])
    text = '\n'.join(j['lines'])
    said = [float(v) for v in re.findall(r'CHECK (?:drove|arm|intake) (-?[\d.]+)', text)]
    ended = re.search(r'Robot ended at\s+x\s+(-?[\d.]+)\s+y\s+(-?[\d.]+)\s+heading\s+(-?[\d.]+)', text)
    x, y, heading = (float(v) for v in ended.groups())
    ok('drives forward, straight', x > -40 + 18 and abs(y) < 1 and abs(heading - 90) < 2, (x, y, heading))
    ok('as far as its wheels turned, less their slip', 0 <= said[0] - (x + 40) < 0.06 * said[0], (said[0], x + 40))
    ok('lifts its arm to 45 deg and puts it down', abs(said[1] - 45) < 1.5 and abs(said[3]) < 1.5, said)
    ok('spins its intake at under a 5.5 W motor\'s 200 rpm', 120 < said[2] < 200, said[2])
    page = ask(j['result']['page'])
    ok('and there is a replay', page[0] == 200 and b'"anyRobot":true' in page[1])

    # Beside a real run's log (here: a made-up one, 1 in to the side)
    rows = 't,x,y,heading\n' + ''.join('%.2f,%.3f,1.0,90\n' % (t / 20, -40 + min(20.5, max(0, t / 20 - 1) * 12)) for t in range(140))
    open(added[1], 'w').write(rows)
    j = job(ask('/api/compare', json.dumps({'robot': NAME, 'code': code, 'auton': 'autonomous', 'start': '-40,0,90', 'log': NAME + '.csv'}).encode()))
    ok('compares a run with a log', j['state'] == 'done' and 'beside the real log' in j['result']['text'], j['lines'][-4:])
finally:
    server.terminate()
    server.wait()
    shutil.rmtree(tmp)
    shutil.rmtree(os.path.join(SIM, 'robots', NAME), ignore_errors=True)
    for f in added:
        if os.path.exists(f):
            os.remove(f)
    out = os.path.join(SIM, 'out', 'app')
    for f in os.listdir(out) if os.path.isdir(out) else []:
        if f.startswith(NAME):
            os.remove(os.path.join(out, f))
print('\n%s' % ('all passed' if not bad else '%d FAILED' % bad))
sys.exit(bool(bad))
