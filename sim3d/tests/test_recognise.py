"""Checks the recogniser (sim3d/tools/recognise.py) against V4's hand-made map (sim3d/tools/build-robot.py's assign()):
the same robot, every part put in the same moving body, from the STEP file alone.

  sim3d/.deps/venv/bin/python -I sim3d/tests/test_recognise.py [sim3d/cad/v4-export.step]

Needs V4's CAD, which isn't in git: a STEP export of it, and sim3d/cad/robot-v4-mesh.json (skips what isn't there)."""
import collections
import importlib.util
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.normpath(os.path.join(HERE, '..', 'tools'))
CAD = os.path.normpath(os.path.join(HERE, '..', 'cad'))
sys.path.insert(0, TOOLS)
import cadread
import recognise

fails = []


def check(ok, what):
    print(('ok    ' if ok else 'FAIL  ') + what)
    if not ok:
        fails.append(what)


def hand_map():
    """Each part's place and moving body in the hand-made map: [(centre, size, body)]"""
    spec = importlib.util.spec_from_file_location('build_robot', os.path.join(TOOLS, 'build-robot.py'))
    b = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(b)
    cad = b.Cad(os.path.join(CAD, 'robot-v4-mesh.json'), os.path.join(CAD, 'robot-v4-mesh.bin'))
    out = []
    for p in cad.parts:
        if not b.assign(p) or 'Chain Link' in p.path:
            continue
        body = p.follow
        if p.spin_to and p.spin_to[0] == 'ratchet_axle' and body == 'robot':
            body = 'ratchet motor shaft'
        if p.phys == 'claw_shaft' or (p.spin_to and p.spin_to[0] == 'claw_shaft'):
            body = 'pivot l' if p.centre[0] < 0 else 'pivot r'
        out.append((p.centre, p.hi - p.lo, body, p.path.split('+')[-1]))
    return out


def main():
    step = sys.argv[1] if len(sys.argv) > 1 else os.path.join(CAD, 'v4-export.step')
    if not os.path.exists(step):
        print('skipped: no V4 CAD at %s' % step)
        return
    robot = recognise.read(step)
    by = {G.name: G for G in robot.groups}

    # The frame: the same as the one V4's code uses (the hand map's: x = -x, y = 3.75 - y of the CAD)
    want = np.array([[-1, 0, 0, 0], [0, -1, 0, 3.75], [0, 0, 1, 0], [0, 0, 0, 1.0]])
    check(np.abs(robot.X - want).max() < 0.01, "the robot's frame is the code's to 0.01 in (off by %.4f)" % np.abs(robot.X - want).max())

    # Every part, against the hand map: which recognised body has each hand-made body's parts
    if os.path.exists(os.path.join(CAD, 'robot-v4-mesh.json')):
        from scipy.spatial import cKDTree
        hand = hand_map()
        C = np.array([np.r_[c, s * 0.5] for c, s, _, _ in hand])
        tree = cKDTree(C)
        votes, rows = collections.defaultdict(collections.Counter), []
        for G in robot.groups:
            for i in G.members:
                u = robot.units[i]
                if u.kind == 'chain':
                    continue
                d, k = tree.query(np.r_[(u.lo + u.hi) / 2, (u.hi - u.lo) * 0.5])
                if d < 0.06:                    # (a bought assembly is one part here and many there: no match)
                    votes[G.name][hand[k][2]] += 1
                    rows.append((G.name, hand[k][2], hand[k][3], u.kind))
        mine = {g: v.most_common(1)[0][0] for g, v in votes.items()}
        # The drive's own shafts and compound gears are 'robot' (not moving) in the hand map: finer here, not wrong
        # Two known differences where the hand map isn't the better answer: a wheel's axle bolt (it turns with the
        # wheel there, stays still here: no difference to how the robot moves), and the front distance sensor, which
        # the CAD screws to the claw mount (the hand map leaves it on the robot when the lift goes up)
        def known(g, h, name, kind):
            return (g == 'chassis' and h.startswith('wheel_') and kind in ('screw', 'nut', 'washer', 'spacer')) or \
                   (g == 'V4 Roller Claw' and h == 'robot' and kind in ('screw', 'nut'))
        wrong = [r for r in rows if mine[r[0]] != r[1] and not known(*r)]
        real = [r for r in wrong if r[3] not in ('spacer', 'washer')]
        check(len(rows) > 900, '%d parts matched with the hand map' % len(rows))
        check(len(wrong) <= 0.02 * len(rows), '%.1f%% of them in the same moving body (%d not, %d of those more than a spacer or washer)' % (
            100 * (1 - len(wrong) / len(rows)), len(wrong), len(real)))
        for g, h, name, kind in real:
            print('        %-34s here in "%s", by hand in "%s"' % (name[:34], g, h))

    # What moves, and what drives it
    def find(pattern):
        return [G for G in robot.groups if re.search(pattern, G.name, re.I)]
    slides = [G for G in robot.groups if G.joint and G.joint['type'] == 'slide']
    check(len(slides) == 3 and slides[1].parent is slides[0] and slides[2].parent is slides[1], 'a lift of 3 stages, each on the last')
    arms = find(r'arm$')
    check(len(arms) == 2 and all(a.parent is slides[2] and a.joint['type'] == 'hinge' for a in arms), 'two claw arms that swing on the lift\'s last stage')
    check(all(G.parent in arms for G in find('roller L|roller R')), 'a roller on each arm')
    drive = [m for m in robot.motors if m['role'] == 'drive']
    speeds = sorted({round((200 if m['watts'] < 6 else 600) * r) for m in drive for _, r in m['wheels']})
    check(sorted(m['watts'] for m in drive) == [5.5, 5.5, 11, 11, 11, 11], 'the drive: four 11 W motors and two 5.5 W')
    check(speeds == [450], 'every drive motor turns its wheel at 450 rpm, blue 11 W and geared-up 5.5 W alike: %s' % speeds)
    check({w['side'] for m in drive for w, _ in m['wheels']} == {'left', 'right'} and all(len(m['wheels']) >= 1 for m in drive), 'both sides driven')
    lift = [m for m in robot.motors if m['role'] == 'lift']
    check(len(lift) == 2 and lift[0]['faces'] == -lift[1]['faces'], 'two motors on the winch, facing opposite ways')
    toggle = find('toggle')
    check(len(toggle) == 1 and any(toggle[0] is G and abs(abs(r) - 0.5) < 1e-9 for m in robot.motors for G, r in m['drives']), 'the toggle flaps turn at half their motor\'s speed')
    claw = [m for m in robot.motors if any('roller' in G.name for G, _ in m['drives'])]
    r = {G.name: x for G, x in claw[0]['drives']} if claw else {}
    rollers = [v for k, v in r.items() if 'roller claw roller' in k]
    check(len(rollers) == 2 and sorted(rollers) == [-2.0, 2.0], 'the claw motor turns the rollers at twice its speed, opposite ways: %s' % rollers)
    check(bool(claw) and claw[0]['body'].joint['point'][0] < 0, "the claw motor is on the robot-left pivot")
    check(not robot.loops, 'no linkage loops (V4 has none)')
    check(any(l['type'] == 'ratchet' for l in robot.links), 'the ratchet')
    check(not robot.idle, 'nothing that turns is left without a motor')


main()
print('\n%s' % ('all passed' if not fails else '%d FAILED' % len(fails)))
sys.exit(1 if fails else 0)
