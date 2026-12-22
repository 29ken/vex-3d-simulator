#!/usr/bin/env python3
"""How far to trust a simulated auton, and how to make it closer to the real robot. sh sim3d/study.sh is this.

  sh sim3d/study.sh spread ROBOT "Auton Name" --start X,Y,HEADING [--code FOLDER] [--runs 12]
      Runs the auton again and again with the numbers nobody has measured (wheel grip, sideways grip, how the lift's
      string winds, rubber's stiffness, sensor noise) moved about within what is likely. What comes out the same every
      time can be relied on. What doesn't depends on a number to measure.

  sh sim3d/study.sh compare ROBOT "Auton Name" --start X,Y,HEADING --log run_NNN.csv [--fit] [--code FOLDER]
      The same auton beside a log of it from the real robot: the robot's own run log (src/sub/runlog.cpp writes it to the
      SD card), or any CSV with a header line and columns t,x,y,heading (and lift, if it has one). --fit: finds the
      wheels' grip, forward and sideways, that makes the simulator match it best, and keeps it for this robot (fixes.json)
      if it does match. The lift's inches per motor degree takes a ruler: raise it, and divide by the degrees."""
import csv
import json
import math
import os
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import run_any

AT_ONCE = max(1, min(4, (os.cpu_count() or 2) - 2))
# Each number the CAD and the code can't give, its value until measured, and how far off it could be (ESTIMATES)
UNKNOWN = {'grip': (0.9, 0.7, 1.1), 'side_grip': (0.2, 0.1, 0.45), 'lift_in_per_deg': (None, 0.85, 1.15), 'bend': (1.0, 0.5, 2.0)}
WORDS = {'grip': 'wheel grip', 'side_grip': 'sideways grip', 'lift_in_per_deg': 'lift, inches per motor degree', 'bend': 'rubber stiffness'}


def read_log(path):
    """-> {'t','x','y','heading','lift',...: arrays}, [(t, text)]. The robot's own log, or a CSV with a header."""
    rows, events, head = [], [], None
    with open(path, errors='replace') as f:
        for line in f:
            line = line.strip()
            if line.startswith('P,'):
                v = line.split(',')[1:]
                if len(v) == 10:
                    try:
                        rows.append([float(a) for a in v])
                    except ValueError:
                        pass
                head = ['t', 'x', 'y', 'heading', 'lift', 'claw', 'front', 'right', 'back', 'left']
            elif line.startswith('E,'):
                p = line.split(',', 2)
                try:
                    events.append((float(p[1]), p[2]))
                except (ValueError, IndexError):
                    pass
    if head is None:
        with open(path, errors='replace', newline='') as f:
            table = [r for r in csv.reader(f) if r and not r[0].startswith('#')]
        if not table:
            raise SystemExit('%s has no lines.' % path)
        named = {'time': 't', 'time_s': 't', 'theta': 'heading', 'h': 'heading', 'angle': 'heading'}
        head = [named.get(h.strip().lower(), h.strip().lower()) for h in table[0]]
        if not {'t', 'x', 'y', 'heading'} <= set(head):
            raise SystemExit('%s: it needs a header line with t, x, y and heading (it has: %s).' % (path, ', '.join(head)))
        keep = [i for i, h in enumerate(head) if h in ('t', 'x', 'y', 'heading', 'lift')]
        for r in table[1:]:
            try:
                rows.append([float(r[i]) for i in keep])
            except (ValueError, IndexError):
                pass
        head = [head[i] for i in keep]
    if len(rows) < 5:
        raise SystemExit('%s has fewer than 5 positions in it.' % path)
    a = np.array(rows)
    a = a[np.argsort(a[:, 0], kind='stable')]
    log = {h: a[:, i] for i, h in enumerate(head)}
    if 'lift' in log and np.all(log['lift'] <= 0):
        del log['lift']
    return log, events


def simulate(program, folder, args, numbers, seed=None, own_log=True):
    """One run. -> {'text', 'samples', 'log': the robot's own log of it, or None}"""
    with tempfile.TemporaryDirectory(prefix='sim3d-') as tmp:
        env = run_any.environment(folder, SIM3D_SAMPLES=os.path.join(tmp, 's.csv'), **{run_any.MEASURED.get(k, k): '%.5g' % v for k, v in numbers.items()})
        if own_log:
            os.makedirs(os.path.join(tmp, 'log'))
            env['RUN_LOG_DIR'] = os.path.join(tmp, 'log')
        extra = ['--seed', str(seed)] if seed is not None else []
        r = subprocess.run([program, *args, *extra, '--out', os.path.join(tmp, 'run.html')], cwd=run_any.ROOT, env=env, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                           text=True, errors='replace')
        if not os.path.exists(env['SIM3D_SAMPLES']):
            raise SystemExit('The simulator stopped early:\n' + r.stdout[-1500:])
        with open(env['SIM3D_SAMPLES'], newline='') as f:
            rows = list(csv.DictReader(f))
        samples = {k: np.array([float(x[k]) for x in rows]) for k in rows[0] if k != 'held'}
        samples['held'] = [x['held'] for x in rows]
        log = None
        if own_log:
            files = sorted(f for f in os.listdir(env['RUN_LOG_DIR']) if re.fullmatch(r'run_\d+\.csv', f))
            if files:
                try:
                    log = read_log(os.path.join(env['RUN_LOG_DIR'], files[0]))
                except SystemExit:
                    log = None
    return {'text': r.stdout, 'samples': samples, 'log': log}


def lift_guess(folder):
    lifts = json.load(open(os.path.join(folder, 'map.json')))['lifts']
    return lifts[0]['in_per_deg'] if lifts else None


def unknowns(folder):
    """The numbers not measured yet on this robot: {name: (value, low, high)}. One set in the command is taken as known."""
    if run_any.is_v4(folder):
        with open(os.path.join(run_any.ROOT, 'sim3d', 'settings.json')) as f:
            rows = [s for s in json.load(f)['settings'] if s.get('unsure') and s.get('robots') != 'cad' and not os.environ.get(s['name'])]
        WORDS.update({s['name']: s['label'].lower() for s in rows})
        return {s['name']: (s['value'], *s['unsure']) for s in rows}
    robot = json.load(open(os.path.join(folder, 'map.json')))
    path = os.path.join(folder, 'fixes.json')
    fixes = json.load(open(path)) if os.path.exists(path) else {}
    done = fixes.get('measured') or {}
    out = {}
    for k, (v, lo, hi) in UNKNOWN.items():
        if done.get(k) is not None or os.environ.get(run_any.MEASURED[k]):
            continue
        if k == 'lift_in_per_deg':
            g = lift_guess(folder)
            if not g or (fixes.get('lift') or {}).get('in_per_deg'):
                continue
            v, lo, hi = g, g * lo, g * hi
        if k == 'bend' and not robot.get('bends'):
            continue
        out[k] = (v, lo, hi)
    return out


def happened(text):
    """The things a run did that matter: the goals, the toggles, and what it took and let go of."""
    out = []
    for line in text.splitlines():
        line = line.strip()
        m = re.match(r'[\d.]+ s\s+(took|let go of) (.+?) at \(.*?\)(.*)', line)
        if m:
            tail = m.group(3)
            where = re.search(r'over (?:the )?([a-z]+ goal[^\[]*)', tail) if 'not over' not in tail else None
            out.append(('%s %s%s' % (m.group(1), m.group(2), ' over the ' + where.group(1).strip() if where else '')))
        m = re.match(r'(.+ goal.*?):\s+(.+?)\s+->\s+halves showing: (.+)', line)
        if m:
            out.append('%s shows %s at the end' % (m.group(1), m.group(3)))
        m = re.match(r'The toggle on the (.+?): (\w+) on top', line)
        if m:
            out.append('the toggle on the %s ends %s up' % (m.group(1), m.group(2)))
    return sorted(set(out))


def spread(folder, program, args, runs=12, say=print):
    U = unknowns(folder)
    from scipy.stats import qmc
    runs = max(runs, 4)
    P = qmc.LatinHypercube(d=max(len(U), 1), rng=np.random.default_rng(1)).random(runs - 1)
    jobs = [({k: v[0] for k, v in U.items()}, 1)]       # the first: as simulated normally
    for n, p in enumerate(P):
        jobs.append(({k: lo * (hi / lo) ** p[i] for i, (k, (v, lo, hi)) in enumerate(U.items())}, n + 2))
    say('Running it %d times, %d at once...' % (runs, AT_ONCE))
    done = []
    with ThreadPoolExecutor(max_workers=AT_ONCE) as ex:
        for r in ex.map(lambda j: simulate(program, folder, args, j[0], j[1], own_log=False), jobs):
            done.append(r)
            say('  %d of %d' % (len(done), runs))
    T = min(r['samples']['t'][-1] for r in done)
    times = np.arange(0, T + 1e-9, 0.25)
    X = np.array([[np.interp(times, r['samples']['t'], r['samples'][k]) for k in ('x', 'y')] for r in done])
    off = np.linalg.norm(X - X[0], axis=1)              # each run's distance from the first, over time
    typical, most = np.percentile(off[1:], 80, axis=0), off[1:].max(0)
    ends = [i for i in range(len(times)) if typical[i] > 2.0]
    count = {}
    for r in done:
        for h in happened(r['text']):
            count[h] = count.get(h, 0) + 1
    # Which unknown moves the end most: how well each one's order matches the distance's
    from scipy.stats import spearmanr
    why = {}
    end = off[:, -1]
    for k, (v, lo, hi) in U.items():
        x = np.array([abs(math.log(j[0][k] / v)) for j in jobs])
        c = spearmanr(x, end).statistic
        why[k] = 0.0 if not np.isfinite(c) else float(c)
    return {'runs': runs, 'unknown': {k: list(map(float, v)) for k, v in U.items()}, 'times': times.round(2).tolist(), 'typical': typical.round(2).tolist(), 'most': most.round(2).tolist(),
            'reliable_until': float(times[ends[0]]) if ends else float(T), 'end': float(T), 'events': sorted(([k, v] for k, v in count.items()), key=lambda e: (-e[1], e[0])), 'why': why}


def show_spread(s, v4=False):
    print('\n%d runs with the unmeasured numbers moved about: %s' % (s['runs'], ', '.join('%s %.3g to %.3g' % (WORDS[k], v[1], v[2]) for k, v in s['unknown'].items()) or 'only sensor noise'))
    if s['reliable_until'] < s['end']:
        print('  The path is within 2 in of the usual one (in 4 runs of 5) until %.1f s of %.1f. After that it depends on numbers nobody has measured.' % (s['reliable_until'], s['end']))
    else:
        print('  The path stays within 2 in of the usual one to the end (in 4 runs of 5).')
    print('  How far apart the runs are: ' + ', '.join('%.0f s: %.1f in' % (s['times'][i], s['typical'][i]) for i in range(0, len(s['times']), 8)))
    print('  Every time:')
    for e, n in s['events']:
        if n == s['runs']:
            print('    ' + e)
    rest = [(e, n) for e, n in s['events'] if n < s['runs']]
    if rest:
        print('  Only sometimes:')
        for e, n in rest:
            print('    %2d of %d  %s' % (n, s['runs'], e))
    print('  To make it surer: measure the numbers above%s.' % ('' if v4 else ', or put a real run\'s log beside it (study.sh compare --fit)'))


def beside(real, sim):
    """How far apart a real log and a simulated one are, over the time both cover."""
    if 'front' not in real:                             # someone else's log: its clock starts when it likes, so both start from the first move
        def first_move(log):
            far = np.nonzero(np.hypot(log['x'] - log['x'][0], log['y'] - log['y'][0]) > 0.3)[0]
            return log['t'][far[0]] if len(far) else log['t'][0]
        sim = {**sim, 't': sim['t'] - first_move(sim) + first_move(real)}
    t = real['t'][(real['t'] >= sim['t'][0]) & (real['t'] <= sim['t'][-1])]
    if len(t) < 5:
        raise SystemExit('The log and the simulated run have no time in common.')
    at = lambda log, k: np.interp(t, log['t'], np.unwrap(log[k], period=360) if k == 'heading' else log[k])
    out = {'t': t, 'position': np.hypot(at(real, 'x') - at(sim, 'x'), at(real, 'y') - at(sim, 'y')),
           'heading': np.abs((at(real, 'heading') - at(sim, 'heading') + 180) % 360 - 180)}
    if 'lift' in real and 'lift' in sim:
        out['lift'] = np.abs(at(real, 'lift') - at(sim, 'lift'))
        out['lift_most'] = float(np.ptp(real['lift']))
    for k in ('front', 'right', 'back', 'left'):
        if k in real and k in sim:
            a, b = at(real, k), at(sim, k)
            seen = (a > 0) & (b > 0)
            if seen.sum() > 5:
                out[k] = np.where(seen, np.abs(a - b), np.nan)
    return out


def score(b, until=None):
    """One number for how unlike they are up to a moment: 0, to about 1 for two unrelated runs. On a log scale, from
    about what sensor noise alone does (0.1 in, 0.5 deg, 1% of the lift): a grip that is a little wrong shows as 0.2 in in
    the first seconds, and once two runs have gone apart, how far is chance and should hardly count."""
    w = b['t'] <= (until if until is not None else b['t'][-1])
    unlike = lambda e, noise: float(np.log1p((e[w] / noise) ** 2).mean()) / math.log1p(30 ** 2)
    parts = [(1.0, unlike(b['position'], 0.1)), (0.7, unlike(b['heading'], 0.5))]
    if 'lift' in b:
        parts.append((0.5, unlike(b['lift'], max(0.01 * b['lift_most'], 1e-9))))
    return sum(k * v for k, v in parts) / sum(k for k, _ in parts)


def its_log(r, real):
    """The simulated run as the same kind of log as the real one"""
    if 'front' in real and r['log']:
        return r['log'][0]
    s = r['samples']
    return {'t': s['t'], 'x': s['code_x'], 'y': s['code_y'], 'heading': s['code_heading'], 'lift': s['lift']}


def shorter(args, seconds):
    """The same run, cut off after so many seconds (unless it was to be shorter still)"""
    args = list(args)
    if '--time' in args:
        i = args.index('--time')
        seconds = min(seconds, float(args[i + 1]))
        del args[i:i + 2]
    return args + ['--time', '%.2f' % seconds]


def compare(folder, program, args, path, fit=False, say=print):
    real, events = read_log(path)
    U = unknowns(folder)
    numbers = {k: v[0] for k, v in U.items()}

    def one(n, until=None, seed=None):
        cut = args if until is None else shorter(args, until + 0.5)
        return beside(real, its_log(simulate(program, folder, cut, n, seed), real))

    def many(tries, until, seed=None):
        with ThreadPoolExecutor(max_workers=AT_ONCE) as ex:
            return [score(b, until) for b in ex.map(lambda n: one(n, until, seed), tries)]
    say('Running it...')
    first = one(numbers)
    out = {'before': summary(first), 'numbers': numbers, 'kept': {}}
    if not fit:
        return out
    # (Not the lift: a log has it in motor degrees, which don't say how many inches a degree is. That takes a ruler)
    U = {k: v for k, v in U.items() if k in ('grip', 'side_grip')}
    if not U:
        say('Every number a log can give has been measured already (fixes.json, "measured").')
        return out
    # What happens after two runs have gone apart says nothing about the numbers. So: the first seconds first, over
    # everything likely, then longer and longer stretches, nearer and nearer the best so far
    from scipy.stats import qmc
    rng = np.random.default_rng(1)
    names, lo, hi = list(U), np.log([v[1] for v in U.values()]), np.log([v[2] for v in U.values()])
    start, last = float(first['t'][0]), float(first['t'][-1])
    apart = out['before']['apart_from']
    until = min(last, max(start + 2.0, (apart if apart is not None else last) + 0.5))
    named = lambda q: {**numbers, **dict(zip(names, map(float, np.exp(q))))}
    best, found, tried = np.log([numbers[k] for k in names]), None, []
    for width, count in ((None, 24), (0.2, 16), (0.1, 12), (0.04, 8)):
        if width is None:
            Q = lo + qmc.LatinHypercube(d=len(names), rng=rng).random(count - 1) * (hi - lo)
        else:
            Q = np.clip(best + rng.normal(size=(count - 1, len(names))) * width * (hi - lo), lo, hi)
        Q = np.vstack([best, Q])
        s = np.array(many([named(q) for q in Q], until))
        say('  to %.1f s: %s (unlike by %.3f)' % (until, ', '.join('%s %.4g' % (WORDS[k], v) for k, v in zip(names, np.exp(Q[s.argmin()]))), s.min()))
        best, found = Q[s.argmin()], (until, float(s.min()))
        tried += [(until, q, v) for q, v in zip(Q, s)]
        if s.min() < 0.35:
            until = min(last, start + (until - start) * 1.4)
    chosen, until = named(best), found[0]
    # Judged on sensor noise it wasn't fitted with: is it better than before, and is it good?
    tested = one(chosen, until, seed=77)
    judge = [score(tested, until)] + many([numbers], until, seed=77)
    w = tested['t'] <= until
    matches = np.median(tested['position'][w]) < 0.5 and np.median(tested['heading'][w]) < 3 and np.percentile(tested['position'][w], 90) < 1.5
    after = one(chosen)
    out.update(after=summary(after), fitted={k: chosen[k] for k in names}, until=until, score=judge[1], score_after=judge[0])
    # What else matches about as well: how far each number could be from the one chosen
    near = np.exp([q for u, q, v in tried if v < min(w for t, _, w in tried if t == u) + 0.05])
    out['could_be'] = {k: [float(near[:, i].min()), float(near[:, i].max())] for i, k in enumerate(names)}
    # How well the log pins each one: how much worse the match gets with it 10% either way
    out['tells'] = {}
    for k in names:
        up, down = many([{**chosen, k: chosen[k] * 1.1}, {**chosen, k: chosen[k] / 1.1}], until, seed=77)
        out['tells'][k] = min(up, down) - judge[0]
    out['good'] = bool(matches and judge[0] < 0.8 * judge[1])
    return out


def summary(b):
    s = {'seconds': float(b['t'][-1] - b['t'][0])}
    for k in ('position', 'heading', 'lift', 'front', 'right', 'back', 'left'):
        if k in b:
            v = b[k][np.isfinite(b[k])]
            s[k] = {'middle': round(float(np.median(v)), 2), 'most': round(float(v.max()), 2), 'end': round(float(v[-1]), 2)}
    far = np.nonzero(b['position'] > 3)[0]
    s['apart_from'] = float(b['t'][far[0]]) if len(far) else None
    return s


def show_compare(c):
    for title, key in (('As simulated now', 'before'), ('With the fitted numbers', 'after')):
        if key not in c:
            continue
        s = c[key]
        print('\n%s, beside the real log (%.1f s):' % (title, s['seconds']))
        for k, unit in (('position', 'in'), ('heading', 'deg'), ('lift', ''), ('front', 'in'), ('right', 'in'), ('back', 'in'), ('left', 'in')):
            if k in s:
                name = {'position': 'where the robot thinks it is', 'heading': 'its heading', 'lift': 'its lift'}.get(k, 'the %s distance sensor' % k)
                print('  %-30s usually %.2f %s off, at most %.2f' % (name, s[k]['middle'], unit, s[k]['most']))
        print('  ' + ('They come more than 3 in apart at %.2f s.' % s['apart_from'] if s['apart_from'] is not None else 'They are never more than 3 in apart.'))
    if c.get('fitted'):
        print('\nFitted to the first %.1f s:' % c['until'])
        for k, v in c['fitted'].items():
            print('  %-16s %.2f, but %.2f to %.2f match about as well%s' % (WORDS[k], v, *c['could_be'][k], '' if c['tells'][k] > SAYS else ' (this log hardly depends on it)'))
        if not c['good']:
            print('No numbers make the simulator match this log, so none were kept. Something else is different: where the robot started, the code,\n'
                  'a mechanism, or something that happened on the field. Compare the first seconds of the replay with the real run.')


SAYS = 0.02                                             # how much worse 10% either way must make the match for a log to have said anything about a number


def keep(folder, c):
    """The fitted numbers, if they match and the log says something about them, into fixes.json"""
    if not c.get('good'):
        return {}
    path = os.path.join(folder, 'fixes.json')
    fixes = json.load(open(path)) if os.path.exists(path) else {}
    kept = {k: round(v, 5) for k, v in c['fitted'].items() if c['tells'][k] > SAYS}
    if kept:
        fixes['measured'] = {**(fixes.get('measured') or {}), **kept}
        json.dump(fixes, open(path, 'w'), indent=1)
    return kept


def main():
    a = sys.argv[1:]
    if len(a) < 2 or a[0] not in ('spread', 'compare'):
        sys.exit(__doc__)
    what = a.pop(0)

    def take(flag, default=None):
        if flag in a:
            i = a.index(flag)
            v = a[i + 1]
            del a[i:i + 2]
            return v
        return default
    code, runs, log = take('--code', run_any.ROOT), int(take('--runs', '12')), take('--log')
    fit = '--fit' in a
    a = [x for x in a if x != '--fit']
    folder = run_any.robot_folder(a.pop(0))
    v4 = run_any.is_v4(folder)
    if v4 and what == 'compare':
        sys.exit('compare fits a robot built from its CAD, not V4\'s hand-made model.')
    program = run_any.build(code, v4=v4)
    if not v4:
        run_any.connect(folder, code, program)
    if what == 'spread':
        show_spread(spread(folder, program, a, runs), v4)
        return
    if not log:
        sys.exit('compare needs the real robot\'s log: --log run_NNN.csv')
    c = compare(folder, program, a, log, fit)
    show_compare(c)
    if fit:
        kept = keep(folder, c)
        print('Kept for this robot: ' + (', '.join('%s %.4g' % (WORDS[k], v) for k, v in kept.items()) or 'nothing'))


if __name__ == '__main__':
    main()
