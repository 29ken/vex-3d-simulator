"""Works out which motor in the robot's CAD each of the code's ports is, and which way it really turns.

The code says which ports it uses, which are reversed and which are the drive (the simulator's build of it answers
--ports). Its names (LIFT_LEFT, a file called claw.cpp, a comment that says 5.5W) say what each is for, and so do the
CAD's (a shaft in "V4 Winch", a body called "Intake"). Names that mean the same thing are matched; what is left over is
matched by elimination and marked as a guess, for the person to check in the app.

Which way: a V5 motor's + turns its shaft counterclockwise, seen from the shaft's end (VEX's motor documentation,
api.vex.com). With where the CAD has the motor and whether the code reverses its port, that says which way each
mechanism really goes. Two exceptions, each checked and reported:
  - The drive is taken as driving the way the code means. A robot whose drive ports are reversed wrong would be found
    out in its first second of driving, so the CAD disagreeing is a warning, not what is simulated.
  - A string's lift is taken as + = up, since the CAD can't show which way the string winds."""
import json
import os
import re

import numpy as np

MEANINGS = [
    {'lift', 'winch', 'cascade', 'elevator', 'spool', 'drum', 'dr4b', 'fourbar', 'string'},
    {'arm', 'bar', 'fourbar', 'lift', 'swing', 'wallstake', 'ladybrown', 'pivot', 'dumper', 'tilter'},
    {'claw', 'clamp', 'grip', 'gripper', 'grab', 'grabber', 'pincher', 'jaw'},
    {'intake', 'roller', 'rollers', 'flex', 'conveyor', 'indexer', 'outtake', 'hood', 'belt', 'feeder'},
    {'toggle', 'flap', 'flaps', 'flapper', 'flipper', 'flip', 'spinner'},
    {'ratchet', 'pawl'},
    {'catapult', 'cata', 'puncher', 'punch', 'flywheel', 'shooter', 'launcher', 'slapper', 'kicker'},
    {'climb', 'hang', 'hanger', 'climber', 'pto'},
    {'drive', 'chassis', 'drivetrain', 'base', 'wheel', 'wheels'},
]
NOISE = {'motor', 'motors', 'port', 'shaft', 'pros', 'the', 'and', 'of', 'v', 'v4', 'v5', 'hs', 'ls', 'cut', 'in', 'mg', 'group', 'main', 'config', 'robot',
         'src', 'cpp', 'hpp', 'include', 'gear', 'gears', 'compound', 'axle', 'sub', 'const', 'int'}


def words(text):
    text = re.sub(r'([a-z])([A-Z])', r'\1 \2', text)
    return {w for w in re.split(r'[^a-z0-9]+', text.lower()) if w and not w.isdigit() and w not in NOISE}


def code_names(code):
    """What the code calls each port: {port: {'names': words, 'watts': 5.5 or 11 or None, 'group': how many share its name}}"""
    texts = {}
    for top in ('include', 'src'):
        for folder, dirs, files in os.walk(os.path.join(code, top)):
            dirs[:] = [d for d in dirs if d not in ('pros', 'rw', 'okapi', 'liblvgl', 'lemlib')]
            for f in files:
                if f.endswith(('.h', '.hpp', '.c', '.cpp')) and f not in ('api.h',):
                    texts[os.path.join(folder, f)] = open(os.path.join(folder, f), errors='replace').read()
    value, note = {}, {}
    for path, text in texts.items():
        for m in re.finditer(r'^[^\n/]*?\b(\w+)\s*=\s*(-?\d+)\s*;[ \t]*(//[^\n]*)?|^\s*#define\s+(\w+)\s+\(?(-?\d+)\)?[ \t]*(//[^\n]*)?', text, re.M):
            name, v, c = (m.group(1), m.group(2), m.group(3)) if m.group(1) else (m.group(4), m.group(5), m.group(6))
            value[name] = int(v)
            note[name] = c or ''
    out = {}

    def number(e):
        e = e.strip()
        m = re.fullmatch(r'(-?)\s*(?:\w+::)*(\w+)', e)
        if not m:
            return None, ''
        if re.fullmatch(r'\d+', m.group(2)):
            return int(m.group(2)), ''
        return (abs(value[m.group(2)]), m.group(2)) if m.group(2) in value else (None, '')
    for path, text in texts.items():
        stem = os.path.splitext(os.path.basename(path))[0]
        for m in re.finditer(r'\bMotor(?:Group|_Group)?\s+(\w+)\s*(?:=\s*(?:pros::)?Motor(?:Group|_Group)?\s*)?[({]([^;]*?)[)}]\s*;[ \t]*(//[^\n]*)?', text):
            var, inside, comment = m.group(1), m.group(2), m.group(3) or ''
            listed = re.match(r'\s*\{([^}]*)\}', inside)
            args = listed.group(1).split(',') if listed else [inside.split(',')[0]]
            got = [number(a) for a in args]
            for port, const in got:
                if port and port <= 21:
                    e = out.setdefault(port, {'names': set(), 'watts': None, 'group': 1})
                    e['names'] |= words(var) | words(const) | (words(stem) if stem not in ('main', 'config', 'rw-config', 'devices', 'robot') else set())
                    e['group'] = max(e['group'], len(got))
                    text2 = comment + ' ' + note.get(const, '')
                    if re.search(r'5\.5\s*W', text2):
                        e['watts'] = 5.5
                    elif re.search(r'\b11\s*W', text2):
                        e['watts'] = 11
    return out


def alike(a, b):
    """How much two sets of words mean the same thing"""
    score = 3.0 * len((a & b) - {'left', 'right'})
    for group in MEANINGS:
        if a & group and b & group and not (a & b & group):
            score += 1.5
    for side, other in (('left', 'right'), ('right', 'left')):
        if side in a:
            score += 0.5 if side in b else -0.5 if other in b else 0
    return score


def wire(robot, says, names, fixes=None):
    """robot: map.json. says: the code's own --ports answer. names: code_names(). -> (wires, notes): wires is
    [{'motor', 'port', 'sign', 'how', ...}], sign the way the simulator turns it for the code's +."""
    fixes = (fixes or {}).get('motors') or {}
    notes, wires = [], {}
    made = {m['port']: m for m in says['motors']}
    motors = {m['id']: m for m in robot['motors']}
    free = dict(made)
    for mid, f in fixes.items():
        if mid in motors and f.get('port') is not None:
            port = abs(int(f['port']))
            wires[mid] = {'port': port or None, 'how': 'set by hand'}
            free.pop(port, None)

    # The drive: the code's own left and right (or, if it doesn't say, ports named that way)
    for side in ('left', 'right'):
        ports = [p for p in says[side] if p in free]
        if not says[side]:
            ports = [p for p in free if side in names.get(p, {}).get('names', ()) and names[p]['names'] & (MEANINGS[8] | {'dt', 'front', 'back', 'middle', 'mid', 'side'})
                     and not names[p]['names'] & set().union(*MEANINGS[:8])]
        ids = [m for m in motors.values() if m['role'] == 'drive' and m['side'] == side and m['id'] not in wires]
        for p in list(ports):                           # a port the code says is a 5.5 W goes on one
            w = names.get(p, {}).get('watts')
            hit = next((m for m in ids if m['watts'] == w), None)
            if hit and w:
                wires[hit['id']] = {'port': p, 'how': 'drive'}
                ids.remove(hit)
                ports.remove(p)
                free.pop(p, None)
        for m in list(ids):
            if ports:
                p = ports.pop(0)
                wires[m['id']] = {'port': p, 'how': 'drive'}
                ids.remove(m)
                free.pop(p, None)
        if ports:
            notes.append('The code\'s %s drive has %d motor%s more than the CAD: port %s turns nothing.' % (side, len(ports), 's' * (len(ports) > 1), ', '.join(map(str, ports))))
            for p in ports:
                free.pop(p, None)
        for m in ids:
            notes.append('The CAD\'s %s drive has a %g W motor (%s) with no port in the code.' % (side, m['watts'], m['body']))

    # Everything else by what it is called
    ids = [m for m in motors.values() if m['role'] != 'drive' and m['id'] not in wires]
    ports = sorted(free)
    if ids and ports:
        from scipy.optimize import linear_sum_assignment
        S = np.zeros((len(ids), len(ports)))
        for i, m in enumerate(ids):
            w = set().union(*[words(t) for t in m['words'] + m['moves']])
            mates = sum(o['joints'].keys() == m['joints'].keys() for o in motors.values() if o['role'] != 'drive')
            for k, p in enumerate(ports):
                n = names.get(p, {'names': set(), 'watts': None, 'group': 1})
                S[i, k] = alike(w, n['names']) + (0.6 if n['group'] == mates and mates > 1 else 0) + (
                    0 if not n['watts'] else 1.0 if n['watts'] == m['watts'] else -1.0)
        for i, k in zip(*linear_sum_assignment(-S)):
            m, p = ids[i], ports[k]
            known = names.get(p, {}).get('names', set())
            wires[m['id']] = {'port': p, 'how': 'by name' if S[i, k] >= 1.4 else 'a guess', 'names': sorted(known)}
            if S[i, k] < 1.4:
                notes.append('Port %d (%s) was put on the motor that turns "%s" only because nothing fits better: check it.' % (
                    p, ' '.join(sorted(known)) or 'no name found', ', '.join(m['moves'])))
            free.pop(p, None)
    for m in motors.values():
        if m['role'] != 'drive' and m['id'] not in wires:
            notes.append('Nothing in the code runs the motor that turns "%s": it stays still.' % ', '.join(m['moves']))
    for p in sorted(free):
        notes.append('Port %d (%s) is in the code, but no motor in the CAD is left for it.' % (p, ' '.join(sorted(names.get(p, {}).get('names', []))) or 'no name found'))

    # Which way
    real = {}
    for mid, w in wires.items():
        m = motors[mid]
        if not w['port']:
            w['sign'] = 1
            continue
        reversed_ = made.get(w['port'], {}).get('reversed', False)
        physical = -1 if reversed_ else 1
        turns = m['turns'] if m['role'] == 'drive' else (next(iter(m['joints'].values())) if m['joints'] else 1.0)
        real[mid] = physical * float(np.sign(turns))
        if m['role'] == 'drive' or m['role'] == 'lift':
            w['sign'] = int(np.sign(turns))
            w['why'] = 'drives the way the code means' if m['role'] == 'drive' else '+ raises the lift'
        elif m['guessed']:
            w['sign'] = int(np.sign(m['locks'] or turns))
            w['why'] = '+ pushes through the ratchet' if m['locks'] else 'a guess: the CAD has no motor there'
        else:
            w['sign'] = physical
            w['why'] = 'from where the CAD has it' + (', and its port is reversed' if reversed_ else '')
        if fixes.get(mid, {}).get('flip'):
            w['sign'] = -w['sign']
            w['why'] = 'turned round by hand'
    drive = {k: v for k, v in real.items() if motors[k]['role'] == 'drive'}
    if drive:
        back = [k for k, v in drive.items() if v < 0]
        if len(back) == len(drive):
            notes.append('Check on the robot: by the CAD\'s gears and VEX\'s motor directions, every drive port looks reversed (the robot would drive '
                         'backward). The simulator drives it the way the code means.')
        elif back:
            notes.append('Check on the robot: by the CAD\'s gears and VEX\'s motor directions, port%s %s would push against the rest of the drive. '
                         'The simulator drives them all the way the code means.' % ('s' * (len(back) > 1), ', '.join(str(wires[k]['port']) for k in back)))
    for joint in {j for m in motors.values() for j in m['joints']}:
        on = [k for k in real if joint in motors[k]['joints'] and motors[k]['role'] != 'drive' and not motors[k]['guessed']]
        if len({real[k] for k in on}) > 1:
            notes.append('Check on the robot: the motors on ports %s turn the same thing (%s), but by the CAD and the ports\' signs they push against each other.' % (
                ' and '.join(str(wires[k]['port']) for k in on), ', '.join(motors[on[0]]['moves'])))
    return [{'motor': k, **wires[k]} for k in motors if k in wires], notes


def check_numbers(robot, says):
    """The code's own numbers for the robot against the CAD's."""
    notes = []
    wheels = {s: [w for w in robot['wheels'] if w['side'] == s] for s in ('left', 'right')}
    track = np.mean([w['at'][0] for w in wheels['right']]) - np.mean([w['at'][0] for w in wheels['left']])
    if says['track'] and abs(says['track'] - track) > 0.15:
        notes.append('The code says the drive is %.2f in wide; the CAD\'s wheels are %.2f in apart.' % (says['track'], track))
    drive = [m for m in robot['motors'] if m['role'] == 'drive']
    if says['inches_per_turn'] and drive:
        rpm = {m['port']: m['rpm'] for m in says['motors']}
        code_rpm = max([rpm.get(p, 0) for p in says['left'] + says['right']] + [0])
        big = [m for m in drive if m['watts'] > 8] or drive
        cad = 2 * np.pi * np.mean([w['radius'] for w in robot['wheels']]) / abs(big[0]['turns'])
        if big[0]['watts'] < 8 and code_rpm:
            cad *= 200 / code_rpm
        if abs(says['inches_per_turn'] - cad) / cad > 0.01:
            notes.append('The code says the robot rolls %.3f in per motor turn; the CAD\'s wheels and gears make it %.3f in (%+.1f%%). The simulator uses the CAD\'s.' % (
                says['inches_per_turn'], cad, 100 * (says['inches_per_turn'] / cad - 1)))
    for s in says['sensors']:
        if not (s['x'] or s['y']):
            continue
        near = min((np.hypot(c['at'][0] - s['x'], c['at'][1] - s['y']) for c in robot['sensors'] if re.search('distance', c['name'], re.I)), default=None)
        if near is not None and near > 1.0:
            notes.append('The code\'s distance sensor on port %d is at (%.2f, %.2f); the nearest one in the CAD is %.1f in from there.' % (s['port'], s['x'], s['y'], near))
    return notes


def not_simulated(code):
    """What the code uses that this simulator has nothing behind"""
    text = ''
    for top in ('include', 'src'):
        for folder, dirs, files in os.walk(os.path.join(code, top)):
            dirs[:] = [d for d in dirs if d not in ('pros', 'rw', 'okapi', 'liblvgl', 'lemlib')]
            for f in files:
                if f.endswith(('.h', '.hpp', '.c', '.cpp')) and f != 'api.h':
                    t = open(os.path.join(folder, f), errors='replace').read()
                    text += re.sub(r'//[^\n]*|/\*.*?\*/', '', t, flags=re.S)
    notes = []
    for pattern, what in ((r'\b(?:Pneumatics|DigitalOut|ADIDigitalOut)\s+\w+\s*[({=]', 'pneumatics: the code\'s cylinders are switched, but nothing on the robot moves with them'),
                          (r'\bRotation\s+\w+\s*[({=]', 'rotation sensors: they don\'t follow the shafts they are on, so code that steers by one won\'t work here'),
                          (r'\bOptical\s+\w+\s*[({=]', 'optical sensors: they see nothing')):
        if re.search(pattern, text):
            notes.append('Not simulated: ' + what + '.')
    return notes


def write(path, wires):
    with open(path, 'w') as f:
        f.write('# Which code port is on which motor of the CAD (mechanisms.txt), and its sign: -1 if the code\'s + is the motor\'s -.\n'
                '# Written by sim3d/tools/wire.py for one code folder; change it in the app, or in fixes.json.\n')
        for w in wires:
            if w['port']:
                f.write('port %s %d %d\n' % (w['motor'], w['port'], w['sign']))
