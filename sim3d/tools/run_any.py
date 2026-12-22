#!/usr/bin/env python3
"""Runs a code folder's autons on a robot built from its CAD (sim3d/tools/build_any.py). sh sim3d/run-any.sh is this.

  sh sim3d/run-any.sh ROBOT "Auton Name" --start X,Y,HEADING [--code FOLDER] [the simulator's options]
  sh sim3d/run-any.sh ROBOT --check [--code FOLDER]     which port is which motor, and what to check; runs nothing

ROBOT: one built from its CAD, or v4 for V4's hand-made model (sim3d/model).

--code: a PROS project (default: this one). Its src/ and include/ are compiled for this computer with stand-ins for
PROS's headers (sim/pros), as sim3d/run-sim3d.sh does for V4. With RW-Template its autons run by name; any other
project runs autonomous(). Compiled files are kept (sim3d/build/any), so only what changed is compiled again."""
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import auton_speed  # noqa: E402 (beside this file)
import field  # noqa: E402
ROOT = os.path.normpath(os.path.join(HERE, '..', '..'))
ROBOTS = os.path.join(ROOT, 'sim3d', 'robots')
BUILD = os.path.join(ROOT, 'sim3d', 'build', 'any')
V4 = 'v4'                                               # the name of V4's hand-made model, which isn't in robots/


def digest(*chunks):
    h = hashlib.sha256()
    for c in chunks:
        h.update(c if isinstance(c, bytes) else str(c).encode())
        h.update(b'\0')
    return h.hexdigest()[:20]


def read(path):
    with open(path, 'rb') as f:
        return f.read()


def files_under(top, ends):
    for folder, dirs, names in os.walk(top):
        dirs.sort()
        for n in sorted(names):
            if n.endswith(ends):
                yield os.path.join(folder, n)


def compiler():
    out = subprocess.run(['sh', '-c', '. sim/find-compiler.sh; echo "CXX=$CXX"; echo "FLAGS=$CXXFLAGS"'], cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True).stdout
    cxx = re.search(r'^CXX=(.+)$', out, re.M)
    if not cxx:
        raise SystemExit(out or 'No C++ compiler found.')
    return cxx.group(1), (re.search(r'^FLAGS=(.*)$', out, re.M) or [None, ''])[1].split()


def build(code, say=print, v4=False):
    """Compiles a code folder with the engine. Returns the program's path. v4: with V4's ports from its config.hpp, to run
    its hand-made model (sim3d/model) as sim3d/run-sim3d.sh does."""
    code = os.path.abspath(code)
    if not os.path.isdir(os.path.join(code, 'src')) or not os.path.exists(os.path.join(code, 'include', 'main.h')):
        raise SystemExit('%s isn\'t a PROS project: it needs src/ and include/main.h.' % code)
    if not os.path.exists(os.path.join(ROOT, 'sim3d', '.deps', 'mujoco', 'VERSION')):
        raise SystemExit('MuJoCo isn\'t downloaded yet. Run this once first:  sh sim3d/setup.sh')
    rw = os.path.exists(os.path.join(code, 'include', 'rw', 'api.h'))
    cxx, flags = compiler()
    # The project's headers, with PROS's own replaced by the simulator's stand-ins
    headers = sorted(files_under(os.path.join(code, 'include'), ('.h', '.hpp', '.ipp', '.inc')))
    engine = [os.path.join(ROOT, p) for p in ('sim/sim-hooks.h', 'sim/sim-engine.h', 'sim/drive-model.h', 'sim/pros/pros-sim.h', 'sim3d/any-robot.h')]
    engine += sorted(files_under(os.path.join(ROOT, 'sim', 'rw'), ('.h', '.hpp')))
    key = digest(read(__file__), read(auton_speed.__file__), auton_speed.wanted(), cxx, flags, rw, *[os.path.relpath(h, code) + digest(read(h)) for h in headers], *[digest(read(h)) for h in engine if os.path.exists(h)])
    inc = os.path.join(BUILD, 'include-' + key)
    if not os.path.isdir(inc):
        tmp = '%s.%d' % (inc, os.getpid())
        shutil.rmtree(tmp, ignore_errors=True)
        os.makedirs(os.path.join(tmp, 'pros', 'pros'))
        for h in headers:
            rel = os.path.relpath(h, os.path.join(code, 'include'))
            stand_in = rel == 'api.h' or rel.startswith('pros' + os.sep)
            if stand_in and os.path.basename(rel) not in ('error.h', 'colors.h', 'colors.hpp'):
                to, text = os.path.join(tmp, 'pros', rel), b'#include "pros-sim.h"\n'
            else:
                to, text = os.path.join(tmp, 'pros' if stand_in else 'include', rel), read(h)
            os.makedirs(os.path.dirname(to), exist_ok=True)
            open(to, 'wb').write(text)
        for h in ['api.h'] + [os.path.relpath(f, os.path.join(ROOT, 'include')) for f in files_under(os.path.join(ROOT, 'include', 'pros'), ('.h', '.hpp'))]:
            to = os.path.join(tmp, 'pros', h)           # any of PROS's that the project doesn't have a copy of
            if not os.path.exists(to):
                os.makedirs(os.path.dirname(to), exist_ok=True)
                as_is = os.path.basename(h) in ('error.h', 'colors.h', 'colors.hpp')
                open(to, 'wb').write(read(os.path.join(ROOT, 'include', h)) if as_is else b'#include "pros-sim.h"\n')
        os.makedirs(os.path.join(tmp, 'include'), exist_ok=True)
        with open(os.path.join(tmp, 'speed-flags'), 'w') as f:
            f.write(' '.join(auton_speed.apply(os.path.join(tmp, 'include'))))
        try:
            os.replace(tmp, inc)
        except OSError:                                 # another run made it meanwhile
            shutil.rmtree(tmp, ignore_errors=True)
    mujoco = os.path.join(ROOT, 'sim3d', '.deps', 'mujoco')
    args = ['-std=gnu++20', '-O2', '-w', *flags, *read(os.path.join(inc, 'speed-flags')).decode().split(), '-DRW_SIM_PROS', *([] if v4 else ['-DSIM3D_ANY_ROBOT']), '-I', inc + '/include', '-I', inc + '/include/rw', '-I', inc + '/pros',
            '-I', ROOT + '/sim/pros', '-I', ROOT + '/sim', '-I', mujoco + '/include', '-pthread']
    sources = [s for s in files_under(os.path.join(code, 'src'), ('.cpp', '.cc', '.c')) if os.sep + os.path.join('src', 'rw') + os.sep not in s]
    if rw:
        sources += sorted(files_under(os.path.join(ROOT, 'sim', 'rw'), ('.cpp',))) + [os.path.join(ROOT, 'sim', 'sim-main.cpp')]
    else:
        sources += [os.path.join(ROOT, 'sim3d', 'plain-main.cpp')]
    sources += [os.path.join(ROOT, 'sim3d', 'engine3d.cpp')]
    objects, jobs = [], []
    os.makedirs(os.path.join(BUILD, 'obj'), exist_ok=True)
    for s in sources:
        o = os.path.join(BUILD, 'obj', '%s-%s.o' % (os.path.splitext(os.path.basename(s))[0], digest(key, v4, read(s))))
        objects.append(o)
        if not os.path.exists(o):
            jobs.append((s, o))
    program = os.path.join(BUILD, 'sim-' + digest(*[os.path.basename(o) for o in objects]))
    if os.path.exists(program):
        return program
    if jobs:
        say('Compiling the code (%d files)...' % len(jobs))
        from concurrent.futures import ThreadPoolExecutor

        def one(job):
            s, o = job
            part = '%s.%d.o' % (o, os.getpid())
            r = subprocess.run([cxx, *args, '-I', os.path.dirname(s), '-c', s, '-o', part], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            if r.returncode == 0:
                os.replace(part, o)
            return s, r.returncode, r.stdout
        with ThreadPoolExecutor(max_workers=max(1, min(4, (os.cpu_count() or 2) - 2))) as ex:
            bad = [(s, text) for s, rc, text in ex.map(one, jobs) if rc]
        if bad:
            raise SystemExit('The code didn\'t compile for the simulator:%s\n\n' % brain_only(''.join(t for _, t in bad)) + '\n'.join('%s\n%s' % (os.path.relpath(s, code), t[-3000:]) for s, t in bad[:3]))
    part = '%s.%d' % (program, os.getpid())
    r = subprocess.run([cxx, *objects, '-L', mujoco + '/lib', '-lmujoco', '-Wl,-rpath,' + mujoco + '/lib', '-o', part, '-pthread'], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if r.returncode:
        raise SystemExit('The code didn\'t link for the simulator:%s\n\n%s' % (brain_only(r.stdout), r.stdout[-3000:]))
    os.replace(part, program)
    return program


def brain_only(errors):
    m = re.search(r'\b(lemlib|okapi|liblvgl|lvgl|ez)\b', errors, re.I)
    return '\nIt uses %s, a library that only comes built for the V5 brain: code that calls it can\'t run on this computer.' % m.group(1) if m else ''


def is_v4(folder):
    return os.path.abspath(folder) == field.MODEL


def robot_folder(name):
    if name == V4 or is_v4(name):
        return field.MODEL
    folder = name if os.path.isdir(name) else os.path.join(ROBOTS, name)
    if not os.path.exists(os.path.join(folder, 'map.json')):
        have = sorted(d for d in os.listdir(ROBOTS) if os.path.exists(os.path.join(ROBOTS, d, 'map.json'))) if os.path.isdir(ROBOTS) else []
        raise SystemExit('No robot called "%s". Built so far: %s. Build one:  sim3d/.deps/venv/bin/python -I sim3d/tools/build_any.py ROBOT.step' % (name, ', '.join(have) or 'none'))
    return os.path.abspath(folder)


def connect(folder, code, program):
    """The code's ports on the robot's motors. Writes wiring.txt; returns {'wires', 'notes', 'says'}"""
    import wire
    robot = json.load(open(os.path.join(folder, 'map.json')))
    path = os.path.join(folder, 'fixes.json')
    fixes = json.load(open(path)) if os.path.exists(path) else {}
    env = {**os.environ, 'SIM3D_MODEL_DIR': folder, 'SIM3D_WIRING': os.devnull}
    r = subprocess.run([program, '--ports'], cwd=ROOT, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=120)
    line = re.search(r'^PORTS (\{.*\})$', r.stdout, re.M)
    if not line:
        raise SystemExit('The code didn\'t get through initialize() in the simulator:\n' + (r.stdout + r.stderr)[-2000:])
    says = json.loads(line.group(1))
    wires, notes = wire.wire(robot, says, wire.code_names(code), fixes)
    notes += wire.check_numbers(robot, says)
    notes += wire.not_simulated(code)
    wire.write(os.path.join(folder, 'wiring.txt'), wires)
    out = {'wires': wires, 'notes': notes, 'says': says, 'code': os.path.abspath(code)}
    json.dump(out, open(os.path.join(folder, 'wiring.json'), 'w'), indent=1)
    return out


def environment(folder, **more):
    """The engine's settings for a robot: its folder (with SIM3D_FIELD's changes to the field), and the numbers measured on the
    real one (fixes.json), unless the command sets them itself"""
    path = os.path.join(folder, 'fixes.json')
    measured = (json.load(open(path)) if os.path.exists(path) else {}).get('measured') or {}
    env = {**{MEASURED[k]: str(v) for k, v in measured.items() if k in MEASURED and v is not None}, **os.environ, 'SIM3D_MODEL_DIR': field.asked(folder)}
    env.update({k: str(v) for k, v in more.items()})
    return env


MEASURED = {'grip': 'SIM3D_GRIP', 'side_grip': 'SIM3D_SIDE_GRIP', 'lift_in_per_deg': 'SIM3D_LIFT_IN_PER_DEG', 'bend': 'SIM3D_BEND'}


def show(robot, wiring):
    motors = {m['id']: m for m in robot['motors']}
    print('Ports:')
    for w in wiring['wires']:
        m = motors[w['motor']]
        print('  %-8s %4gW  %-44s %s%s' % ('port %d' % w['port'] if w['port'] else 'none', m['watts'], ', '.join(m['moves'])[:44], w['how'], ', ' + w['why'] if w.get('why') else ''))
    if wiring['notes']:
        print('To check:')
        for n in wiring['notes']:
            print('  - ' + n)


def main():
    args = sys.argv[1:]
    if not args or args[0] in ('-h', '--help'):
        sys.exit(__doc__)
    code = ROOT
    if '--code' in args:
        i = args.index('--code')
        code = args[i + 1]
        del args[i:i + 2]
    check = '--check' in args
    args = [a for a in args if a != '--check']
    folder = robot_folder(args.pop(0))
    program = build(code, v4=is_v4(folder))
    if is_v4(folder):
        if check:
            sys.stdout.flush()
            sys.exit(subprocess.run([program, '--list'], cwd=ROOT).returncode)
    else:
        show(json.load(open(os.path.join(folder, 'map.json'))), connect(folder, code, program))
    if check:
        return
    os.makedirs(os.path.join(ROOT, 'sim3d', 'out'), exist_ok=True)
    if '--out' not in args:
        name = next((a for i, a in enumerate(args) if not a.startswith('-') and (i == 0 or args[i - 1] not in ('--start', '--time', '--seed', '--viewer'))), 'auton')
        args += ['--out', 'sim3d/out/%s-%s.html' % (V4 if is_v4(folder) else os.path.basename(folder), re.sub(r'[^A-Za-z0-9]', '-', name))]
    env = environment(folder)
    sys.stdout.flush()
    sys.exit(subprocess.run([program, *args], cwd=ROOT, env=env).returncode)


if __name__ == '__main__':
    main()
