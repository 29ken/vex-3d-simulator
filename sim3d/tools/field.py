#!/usr/bin/env python3
"""Changes what is on the simulated field without touching sim3d/model: Cups and Pins added, moved or taken off, and solid
blocks put down (a parked robot, say). The app's "What is on the field" uses it; so does any command, with SIM3D_FIELD:

  SIM3D_FIELD=my-field.json sh sim3d/run-sim3d.sh "Red Left 4" --start -62.61,-4.86,90

my-field.json (inches from the middle of the field; every part is optional):
  {"remove": ["cup06"],                                          names: sim3d/model/pieces.txt
   "move":   {"pin02": [40, -23.5]},                             [x, y] or [x, y, how much higher]
   "add":    [{"kind": "pin", "colours": ["yellow", "red"], "x": 0, "y": -40, "bottom": 0},      colours: bottom half, top half
              {"kind": "cup", "up": "clear", "x": 0, "y": -50},                                   up: its clear or its gray half
              {"kind": "block", "x": 40, "y": 40, "size": [15, 15, 12], "turn": 45}]}             width, length, height; degrees clockwise

  python3 field.py MODEL_FOLDER my-field.json      makes the changed model, and prints its folder"""
import hashlib
import json
import math
import os
import re
import shutil
import sys

SIM = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODEL = os.path.join(SIM, 'model')
MADE = os.path.join(SIM, 'build', 'field')
COLOURS = ('red', 'blue', 'yellow')
HALF = {'pin': 3.25, 'cup': 3.24}                       # from a piece's middle to its end (engine3d.cpp)
MOST_ADDED = 40
# The goals: their middles and how high their tops are (from the engine; tests/test_settings.py checks them)
GOALS = [
    {'name': 'centre goal', 'x': 0, 'y': 0, 'top': 8.77},
    *({'name': 'blue goal', 'x': x, 'y': y, 'top': 3.25} for x, y in ((23.55, 47.09), (47.09, 23.55))),
    *({'name': 'red goal', 'x': x, 'y': y, 'top': 3.25} for x, y in ((-23.55, -47.09), (-47.09, -23.55))),
    *({'name': 'black goal', 'x': x, 'y': y, 'top': 5.77} for x, y in ((47.09, -23.55), (23.55, -47.09), (-23.55, 47.09), (-47.09, 23.55))),
]
BODY = re.compile(r'    <body name="(\w+)" pos="([^"]+)" quat="([^"]+)"[^>]*>.*?\n    </body>\n', re.S)


class Wrong(ValueError):
    pass


def number(v, lo, hi, what):
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not lo <= v <= hi:
        raise Wrong('%s: a number from %g to %g, not %s.' % (what, lo, hi, v))
    return float(v)


def pieces():
    """What the field starts with: [{name, kind, colours, x, y, bottom}] (without the preload)"""
    with open(os.path.join(MODEL, 'pieces.txt')) as f:
        rows = [line.split() for line in f if line.strip() and not line.startswith('#')]
    with open(os.path.join(MODEL, 'pieces.xml')) as f:
        at = {m.group(1): ([float(v) for v in m.group(2).split()], [float(v) for v in m.group(3).split()]) for m in BODY.finditer(f.read())}
    out = []
    for name, kind, low, high in rows:
        if name == 'preload' or '_ml' in name:  # the preload and the match loads (pin_ml*, cup_ml*) start off the field
            continue
        (x, y, z), (w, a, b, c) = at[name]
        up = 1 - 2 * (a * a + b * b) / (w * w + a * a + b * b + c * c)      # its axis, up or down
        lying = abs(up) < 0.7
        colours = [high, low] if up < 0 else [low, high]
        axis = [2 * (a * c + w * b), 2 * (b * c - w * a)]                   # and which way it lies, toward its colour(+z)
        out.append({'name': name, 'kind': kind, 'colours': [low, high] if lying else colours, 'axis': [round(v, 3) for v in axis], 'x': round(x, 3), 'y': round(y, 3), 'bottom': 0 if lying else round(z - HALF[kind], 3), 'lying': lying})
    return out


def checked(changes):
    """The changes with every value looked at, or Wrong"""
    if not isinstance(changes, dict) or set(changes) - {'remove', 'move', 'add'}:
        raise Wrong('The field\'s changes are {"remove": [...], "move": {...}, "add": [...]}.')
    names = {p['name'] for p in pieces()}
    remove, move, add = changes.get('remove') or [], changes.get('move') or {}, changes.get('add') or []
    if not isinstance(remove, list) or not isinstance(move, dict) or not isinstance(add, list) or len(add) > MOST_ADDED:
        raise Wrong('remove and add are lists (at most %d added), move is {name: [x, y]}.' % MOST_ADDED)
    for n in [*remove, *move]:
        if n not in names:
            raise Wrong('There is no piece called %s on the field (sim3d/model/pieces.txt has their names).' % n)
    out = {'remove': sorted(set(remove)), 'move': {}, 'add': []}
    for n, to in move.items():
        if not isinstance(to, list) or len(to) not in (2, 3):
            raise Wrong('%s moves to [x, y], or [x, y, how much higher].' % n)
        out['move'][n] = [number(to[0], -72, 72, n + '\'s x'), number(to[1], -72, 72, n + '\'s y'), number(to[2] if len(to) == 3 else 0, -30, 60, n + '\'s height')]
    for a in add:
        if not isinstance(a, dict) or a.get('kind') not in ('pin', 'cup', 'block'):
            raise Wrong('What is added is a pin, a cup or a block.')
        new = {'kind': a['kind'], 'x': number(a.get('x'), -72, 72, 'x'), 'y': number(a.get('y'), -72, 72, 'y'), 'bottom': number(a.get('bottom') or 0, 0, 60, 'the height of its bottom')}
        if a['kind'] == 'pin':
            c = a.get('colours') or ['yellow', 'yellow']
            if not isinstance(c, list) or len(c) != 2 or any(x not in COLOURS for x in c):
                raise Wrong('A pin\'s colours: two of %s.' % ', '.join(COLOURS))
            new['colours'] = c
        elif a['kind'] == 'cup':
            if a.get('up', 'clear') not in ('clear', 'gray'):
                raise Wrong('A cup has its clear or its gray half up.')
            new['up'] = a.get('up', 'clear')
        else:
            size = a.get('size') or [15, 15, 12]
            if not isinstance(size, list) or len(size) != 3:
                raise Wrong('A block\'s size: [width, length, height].')
            new['size'] = [number(v, 0.5, 72, 'a block\'s size') for v in size]
            new['turn'] = number(a.get('turn') or 0, -360, 360, 'a block\'s turn')
        out['add'].append(new)
    return out


def make(folder, changes):
    """A copy of a model folder (links, but for the pieces) with the changes. Returns its path; no changes: the folder itself."""
    folder, changes = os.path.abspath(folder), checked(changes)
    if not any(changes.values()):
        return folder
    with open(os.path.join(MODEL, 'pieces.xml')) as f:
        xml = f.read()
    with open(os.path.join(MODEL, 'pieces.txt')) as f:
        rows = f.read().splitlines()
    with open(os.path.join(folder, 'world.xml')) as f:
        world = f.read()
    key = hashlib.sha256(json.dumps([folder, changes, xml, rows, world], sort_keys=True).encode()).hexdigest()[:16]
    made = os.path.join(MADE, key)
    if os.path.isdir(made):
        return made
    blocks = {m.group(1): m for m in BODY.finditer(xml)}
    like = {'pin': blocks['pin00'].group(0), 'cup': blocks['cup22'].group(0)}

    def placed(body, name, pos, quat=None):
        body = re.sub(r'<body name="\w+" pos="[^"]+"', '<body name="%s" pos="%.6g %.6g %.6g"' % (name, *pos), body, count=1).replace(' sleep="init"', '', 1)
        return re.sub(r' quat="[^"]+"', ' quat="%s"' % quat, body, count=1) if quat else body

    def change(m):
        name = m.group(1)
        if name in changes['remove']:
            return ''
        if name in changes['move']:
            x, y, higher = changes['move'][name]
            return placed(m.group(0), name, (x, y, float(m.group(2).split()[2]) + higher))
        return m.group(0)
    xml = BODY.sub(change, xml)
    rows = [r for r in rows if not r.strip() or r.split()[0] not in changes['remove']]
    new = []
    for i, a in enumerate(changes['add']):
        if a['kind'] == 'block':
            w, l, h = a['size']
            new.append('    <geom name="block%d" type="box" pos="%.6g %.6g %.6g" size="%.6g %.6g %.6g" euler="0 0 %.6g" contype="1" conaffinity="70" group="0" rgba=".45 .47 .52 1"/>\n'
                       % (i, a['x'], a['y'], a['bottom'] + h / 2, w / 2, l / 2, h / 2, -a['turn']))
            continue
        name = '%sadd%d' % (a['kind'], i)
        # A hair above where it goes, so it settles there
        new.append(placed(like[a['kind']], name, (a['x'], a['y'], a['bottom'] + HALF[a['kind']] + 0.02), '1 0 0 0' if a.get('up') != 'gray' else '0 1 0 0'))
        rows.append('%s %s %s' % (name, a['kind'], ' '.join(a['colours']) if a['kind'] == 'pin' else 'gray clear'))
    if '  </worldbody>' not in xml:
        raise SystemExit('sim3d/model/pieces.xml isn\'t as tools/build-field.py writes it.')
    xml = xml.replace('  </worldbody>', ''.join(new) + '  </worldbody>')
    # The world, from the same files by their full paths, but for the pieces
    full = lambda p: os.path.normpath(os.path.join(folder, p))
    world = re.sub(r'meshdir="([^"]+)"', lambda m: 'meshdir="%s"' % full(m.group(1)), world)
    world = re.sub(r'<include file="([^"]+)"', lambda m: '<include file="%s"' % (os.path.join(made, 'pieces.xml') if m.group(1).endswith('pieces.xml') else full(m.group(1))), world)
    part = '%s.%d' % (made, os.getpid())
    shutil.rmtree(part, ignore_errors=True)
    os.makedirs(part)
    for name in os.listdir(folder):
        if name not in ('world.xml', 'pieces.xml', 'pieces.txt'):
            os.symlink(os.path.join(folder, name), os.path.join(part, name))
    for name, text in (('world.xml', world), ('pieces.xml', xml), ('pieces.txt', '\n'.join(rows) + '\n')):
        with open(os.path.join(part, name), 'w') as f:
            f.write(text)
    try:
        os.replace(part, made)
    except OSError:                                     # another run made it meanwhile
        shutil.rmtree(part, ignore_errors=True)
    # The last 30 are kept
    for old in sorted((os.path.join(MADE, n) for n in os.listdir(MADE)), key=os.path.getmtime)[:-30]:
        shutil.rmtree(old, ignore_errors=True)
    return made


def asked(folder):
    """The model folder for a run: with SIM3D_FIELD's changes, if it is set"""
    path = os.environ.get('SIM3D_FIELD')
    if not path:
        return folder
    try:
        with open(path) as f:
            return make(folder, json.load(f))
    except (OSError, ValueError) as e:
        raise SystemExit('SIM3D_FIELD=%s: %s' % (path, e))


if __name__ == '__main__':
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    os.environ['SIM3D_FIELD'] = sys.argv[2]
    print(asked(sys.argv[1]))
