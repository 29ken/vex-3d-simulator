#!/usr/bin/env python3
"""SIM3D_AUTON_SPEED: runs the autons slowed in the 3D simulator without changing the robot's code.

The code's own setting is AUTON_SPEED in include/config.hpp (1 = full speed). This changes the number only in the copy
of the headers the simulator compiles. Slowed, a route takes longer, so the run's default length grows to match:
15 s at full speed, 30 s at 0.5.

  python3 auton_speed.py HEADERS_FOLDER     changes the copy, and prints the compiler's flag for the run's length"""
import os
import re
import sys

SETTING = re.compile(r'(\bAUTON_SPEED\s*=\s*)([\d.]+)(\s*;)')


def wanted():
    """The speed asked for, as text ('' for the code's own)"""
    speed = os.environ.get('SIM3D_AUTON_SPEED', '').strip()
    if speed and not re.fullmatch(r'\d+(\.\d+)?|\.\d+', speed):
        raise SystemExit('SIM3D_AUTON_SPEED is a number such as 0.5 (1 = full speed), not "%s".' % speed)
    return speed


def apply(folder):
    """Puts the speed asked for in a copy of a project's headers. Returns the compiler's flags."""
    speed, path = wanted(), os.path.join(folder, 'config.hpp')
    text = open(path, encoding='utf-8').read() if os.path.exists(path) else ''
    found = SETTING.search(text)
    if not found:
        if speed:
            raise SystemExit('SIM3D_AUTON_SPEED needs code with an AUTON_SPEED in include/config.hpp; this code has none.')
        return []
    if speed:
        with open(path, 'w', encoding='utf-8') as f:
            f.write(SETTING.sub(lambda m: m.group(1) + speed + m.group(3), text, count=1))
    now = float(speed or found.group(2))
    return ['-DSIM_SECONDS=%.1f' % (15 / now)] if 0 < now < 1 else []


if __name__ == '__main__':
    print(*apply(sys.argv[1]))
