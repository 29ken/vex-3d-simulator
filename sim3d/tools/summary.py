"""What every route did in the 3D simulator, from the .json each run writes next to its replay.
Usage (sim3d/run-all.sh runs it): python3 sim3d/tools/summary.py sim3d/routes.txt sim3d/out
Prints a table and writes summary.txt and index.html (links to each replay) in the output folder.
Python's standard library only."""
import html
import json
import math
import os
import sys

routes_path, out_dir = sys.argv[1], sys.argv[2]
names = []
for line in open(routes_path):
    line = line.strip()
    if line and not line.startswith('#'):
        names.append(line.split('|')[0].strip())


def toggle_for(goal, toggles):
    """The toggle on the wall nearest a goal: the one whose quadrant it is in (INFERRED: the game manual says
    each quadrant has two goals and one toggle, but not where the quadrants' edges run). None for the centre."""
    x, y = goal['x'], goal['y']
    if math.hypot(x, y) < 3:
        return None
    wall = ('+x' if x > 0 else '-x') if abs(x) >= abs(y) else ('+y' if y > 0 else '-y')
    for t in toggles:
        if t['wall'].startswith(wall):
            return t
    return None


def ours(run, colour):
    """Pin halves for this alliance: its own colour anywhere, and yellow where that goal's toggle is our colour,
    seated and not touched (README, "What the pieces are worth"). A count to check, not the referee's."""
    total, goals2 = 0, 0
    for g in run['goals']:
        n = g['shown'].get(colour, 0)
        t = toggle_for(g, run['toggles'])
        if t and t['up'] == colour and t['seated'] and not t['touched']:
            n += g['shown'].get('yellow', 0)
        total += n
        goals2 += n >= 2
    return total, goals2


def problems(run):
    out = []
    for e in run['events']:
        if 'not over a goal' in e or 'too low' in e or 'NOT at the toggle' in e or 'slipped out' in e:
            out.append(e.strip())
    for t in run['toggles']:
        if not t['seated']:
            out.append('the toggle on the %s is not seated on its mounts at the end' % t['wall'])
        if t['touched']:
            out.append('the robot is touching the toggle on the %s at the end' % t['wall'])
    if run['reason'] != 'auton finished':
        out.append('the run ended by: %s' % run['reason'])
    if run['liftSag'] > 0.5:
        out.append('the lift sank up to %.2f in at 0 V' % run['liftSag'])
    return out


rows, text = [], []
text.append('%-16s %-15s %5s %5s %6s %7s  %-28s %s' % ('Route', 'Ended', 'Took', 'Goal', 'Halves', 'Goals2+', 'Toggles (colour on top)', 'RW off by (max / end)'))
for name in names:
    path = os.path.join(out_dir, name.replace(' ', '-') + '.json')
    if not os.path.exists(path):
        text.append('%-16s DID NOT FINISH: see %s' % (name, path[:-5] + '.txt'))
        rows.append((name, None))
        continue
    run = json.load(open(path))
    colour = 'blue' if name.startswith('Blue') else 'red'
    took = sum(' took ' in e for e in run['events'])
    over = sum(' let go of ' in e and ' over the ' in e and 'cleared by' in e for e in run['events'])
    halves, goals2 = ours(run, colour)
    toggles = ', '.join('%s %s%s' % (t['wall'].split()[0], t['up'], '' if t['seated'] and not t['touched'] else '*') for t in run['toggles'] if t['changes'])
    text.append('%-16s %-15s %5d %5d %6d %7d  %-28s %.1f / %.1f in' % (name, '%s %.1f s' % ('done' if run['reason'] == 'auton finished' else 'stopped', run['seconds']),
                                                                    took, over, halves, goals2, toggles or 'none changed', run['maxError'], run['endError']))
    rows.append((name, run))
text.append('')
text.append('Took: pieces the claw took. Goal: let go over a goal, clear of what was on it. Halves: pin halves for the route\'s')
text.append('alliance showing at the end (yellow ones only where that quadrant\'s toggle is ours: the quadrant taken as the')
text.append('nearest wall\'s, INFERRED). Goals2+: goals with 2 or more. Toggles: * = not seated or touched, so it doesn\'t count.')
text.append('These rest on the estimates in sim3d/README.md: things to check at practice, not results.')
for name, run in rows:
    if not run:
        continue
    found = problems(run)
    if found:
        text.append('')
        text.append('%s:' % name)
        text.extend('  - ' + p for p in found)
report = '\n'.join(text)
print(report)
open(os.path.join(out_dir, 'summary.txt'), 'w').write(report + '\n')

page = ['<!DOCTYPE html><html><head><meta charset="utf-8"><title>3D simulator: every route</title>',
        '<style>body{font:14px -apple-system,Segoe UI,sans-serif;margin:24px;color:#222}table{border-collapse:collapse}'
        'td,th{border-bottom:1px solid #ddd;padding:4px 10px;text-align:left;vertical-align:top}th{background:#f3f3f3}'
        '.bad{color:#b00}details{margin:6px 0}pre{white-space:pre-wrap;font-size:12px;margin:4px 0 0 0}</style></head><body>',
        '<h2>3D simulator: every route</h2><p>From the estimates in sim3d/README.md: things to check at practice, not results.</p>',
        '<table><tr><th>Route</th><th>Ended</th><th>Took</th><th>Let go over a goal</th><th>Halves for us</th><th>Goals with 2+</th><th>Toggles</th><th>RW off by</th></tr>']
for name, run in rows:
    if not run:
        page.append('<tr><td>%s</td><td class="bad" colspan="7">did not finish (see its .txt)</td></tr>' % html.escape(name))
        continue
    colour = 'blue' if name.startswith('Blue') else 'red'
    took = sum(' took ' in e for e in run['events'])
    over = sum(' let go of ' in e and ' over the ' in e and 'cleared by' in e for e in run['events'])
    halves, goals2 = ours(run, colour)
    toggles = ', '.join('%s %s%s' % (t['wall'].split()[0], t['up'], '' if t['seated'] and not t['touched'] else ' (doesn\'t count)') for t in run['toggles'] if t['changes'])
    link = os.path.basename(run['replay']) if run['replay'] else ''
    page.append('<tr><td>%s</td><td>%s %.1f s</td><td>%d</td><td>%d</td><td>%d</td><td>%d</td><td>%s</td><td>%.1f / %.1f in</td></tr>' % (
        ('<a href="%s">%s</a>' % (html.escape(link), html.escape(name))) if link else html.escape(name),
        'done' if run['reason'] == 'auton finished' else 'stopped', run['seconds'], took, over, halves, goals2,
        html.escape(toggles or 'none changed'), run['maxError'], run['endError']))
page.append('</table>')
for name, run in rows:
    if not run:
        continue
    found = problems(run)
    page.append('<details><summary>%s: %s</summary><pre>%s</pre></details>' % (
        html.escape(name), ('<span class="bad">%d to check</span>' % len(found)) if found else 'nothing flagged',
        html.escape('\n'.join(found + [''] + run['events']))))
page.append('</body></html>')
open(os.path.join(out_dir, 'index.html'), 'w').write('\n'.join(page))
