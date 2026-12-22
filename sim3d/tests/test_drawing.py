#!/usr/bin/env python3
"""The replay's drawing of V4 moves with the robot: every part of the drawing that follows a moving part finds it in the replay
(one that doesn't stays where it was when the lift goes up), and the claw goes up with the lift. Under a minute.

  python3 sim3d/tests/test_drawing.py [REPLAY.html]     (without one, it runs Red Left 4)"""
import json
import os
import re
import subprocess
import sys
import tempfile

SIM = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
bad = 0


def ok(what, good, got=''):
    global bad
    bad += not good
    print('%s  %s%s' % ('ok  ' if good else 'FAIL', what, '' if good else '   (got: %s)' % (got,)), flush=True)


def replay(path):
    page = open(path).read()
    start = page.rfind('SIM = {', 0, page.index('"samples":[')) + len('SIM = ')
    return json.JSONDecoder().raw_decode(page[start:])[0]


with tempfile.TemporaryDirectory() as folder:
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(folder, 'run.html')
    if len(sys.argv) < 2:
        subprocess.run(['sh', os.path.join(SIM, 'run-sim3d.sh'), 'Red Left 4', '--start', '-62.61,-4.86,90', '--time', '3', '--out', path],
                       stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
    sim = replay(path)
drawing = open(os.path.join(SIM, 'model', 'robot-render.js')).read()
follows = set(re.findall(r'"type":"body","body":"(\w+)"', drawing)) - {'robot'}
ok('the drawing has parts that move', len(follows) > 5, sorted(follows))
ok('the replay moves every one of them', follows <= set(sim['mech']), 'left behind: ' + ', '.join(sorted(follows - set(sim['mech']))))
ok('both claw rollers have their speed and marked spoke', len(sim['rollers']) == 2, sim['rollers'])
top = max(sim['samples'], key=lambda s: s[8])
up = {n: top[19][7 * k + 2] for k, n in enumerate(sim['mech']) if n in ('carriage', 'arm_l', 'arm_r', 'roller_l', 'roller_r')}
ok('the lift goes up in this run', top[8] > 2, top[8])
ok('and the claw, its arms and its wheels go up with it', len(up) == 5 and all(abs(z - top[8]) < 0.1 for z in up.values()), (top[8], up))
print('\nall passed' if not bad else '\n%d FAILED' % bad)
sys.exit(bool(bad))
