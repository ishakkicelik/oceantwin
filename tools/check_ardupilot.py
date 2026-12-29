"""Drives an Otter with the real ArduRover and a BlueROV2 Heavy with the real ArduSub, and keeps the evidence.

    python3 tools/check_ardupilot.py --rover /path/to/ardurover --sub /path/to/ardusub

Both programs are the SITL builds of ArduPilot. Everything that is needed to repeat the runs goes to verification/ardupilot: versions,
commands, parameters, scenarios, the log of the commands, the true track from OceanTwin, a picture and README.md with the results.
"""
import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from datetime import date
from math import degrees
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'tools'))
sys.path.insert(0, str(ROOT / 'oceantwin_core'))
from verify import fingerprint  # noqa: E402

OUT = ROOT / 'verification' / 'ardupilot'
POINTS = (60, 0), (60, 50), (0, 50)
# Speed that ArduSub 4.7.3 makes of the stick of examples/ardupilot_drive.py: the stick gives a pulse of 1300 us, and get_pilot_desired_climb_rate
# in ArduSub/Attitude.cpp makes a speed of it, with the defaults PILOT_SPEED_UP 1 m/s, THR_DZ 100, JS_GAIN_DEFAULT 0.5 and 30 us of dead zone.
STICK, MIDDLE = 1000 * (1300 - 1130) // 770, 1000 * (1500 - 1130) // 770
SPEED_DOWN = 1.0 * (MIDDLE - 50 - STICK) / (MIDDLE - 50)
ENV = {**os.environ, 'OPENBLAS_NUM_THREADS': '1', 'PYTHONPATH': str(ROOT / 'oceantwin_core')}


def start(kind, program, folder, copy, seconds):
    """Start both programs and the pilot. Copy 1 uses other ports than copy 0, so that both can run at once."""
    scenario = (ROOT / 'examples' / f'ardupilot_{kind}.yaml').read_text(encoding='utf-8')
    if copy:
        scenario = scenario.replace('ArduPilot"}', f'ArduPilot", port: {9002 + 10 * copy}}}')
    (folder / 'scenario.yaml').write_text(scenario, encoding='utf-8', newline='\n')
    cli = [sys.executable, '-m', 'oceantwin_core.cli']
    told = subprocess.run([*cli, 'ardupilot', 'scenario.yaml'], cwd=folder, env=ENV, capture_output=True, text=True, check=True).stdout
    options = re.search(r'--model .*', told).group().replace('-I0', f'-I{copy}').split()
    commands = [[str(program), *options, '--rate', '400'], [*cli, 'run', 'scenario.yaml', '--duration', str(seconds), '--save', 'out'],
                [sys.executable, str(ROOT / 'examples' / 'ardupilot_drive.py'), kind, '--port', str(5760 + 10 * copy)]]
    logs = [open(folder / f, 'w') for f in ('ardupilot.txt', 'oceantwin.txt', 'drive.txt')]
    return [subprocess.Popen(c, cwd=folder, env=ENV, stdout=f, stderr=subprocess.STDOUT) for c, f in zip(commands, logs)], commands


def events(folder):
    """The lines of the pilot: time of ArduPilot in s, and what happened. Repeated messages are left out."""
    out = []
    for line in (folder / 'drive.txt').read_text(errors='replace').splitlines():
        m = re.match(r'\s*([\d.]+)  (.*)', line)
        if m and (not out or m[2] not in [t for _, t in out]):
            out.append((float(m[1]), m[2]))
    return out


def from_start(log, d):
    """North and east from the place where ArduRover was armed. The pilot counts from there, and until then the boat drifts."""
    armed = next(s for s, t in log if t == 'armed')
    return tuple(d[k] - np.interp(armed, d['time'], d[k]) for k in ('north', 'east'))


def judge_boat(log, d):
    north, east = from_start(log, d)
    checks = []
    for n, e in POINTS:
        left = float(np.hypot(north - n, east - e).min())
        checks.append((f'true distance to the point {n} m north, {e} m east', left, 4.0, 'm'))
    return checks


def judge_rov(log, d):
    checks, at = [], {t.split(':')[0]: s for s, t in log}
    end = at['down for 8 s']
    speed = (np.interp(end, d['time'], d['down']) - np.interp(end - 5.0, d['time'], d['down'])) / 5.0
    checks.append((f'speed down in the last 5 s of 8 s, difference to the {SPEED_DOWN:.2f} m/s that ArduSub wants', abs(float(speed) - SPEED_DOWN), 0.05, 'm/s'))
    for name, seconds in (('no stick for 8 s', 6.0), ('no stick for 10 s', 8.0)):
        i = (d['time'] > at[name] - seconds) & (d['time'] < at[name])
        checks.append((f'change of depth, {name}', float(np.ptp(d['down'][i])), 0.15, 'm'))
        checks.append((f'change of heading, {name}', degrees(float(np.ptp(np.unwrap(d['yaw'][i])))), 10.0, 'deg'))
    return checks


def picture(data, logs, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    f, (a, b) = plt.subplots(1, 2, figsize=(9.5, 4.2), gridspec_kw={'width_ratios': [1, 1.25]})
    d = data['boat']
    north, east = from_start(logs['boat'], d)
    a.plot(east, north, color='#2a78d6', lw=1.8)
    for n, e in POINTS:
        a.add_patch(plt.Circle((e, n), 3.0, fill=False, color='#0b0b0b', lw=1.0))
    a.plot(0, 0, 'o', ms=5, mfc='white', mec='#2a78d6')
    a.annotate('armed', (0, 0), xytext=(6, -11), textcoords='offset points', fontsize=8, color='#52514e')
    a.set(xlabel='east (m)', ylabel='north (m)', aspect='equal', title='Otter with ArduRover, circles of 3 m')
    d = data['rov']
    b.plot(d['time'], d['down'], color='#2a78d6', lw=1.8)
    first = next(s for s, t in logs['rov'] if t.startswith('down')) - 8.0
    last = max(s for s, _ in logs['rov'])
    b.set(xlim=(first - 5.0, last + 1.0), ylim=(max(3.0, 1.6 * float(d['down'].max())), 0.0), xlabel='time (s)', ylabel='depth (m)', title='BlueROV2 Heavy with ArduSub')
    for s, t in logs['rov']:
        if ' for ' in t and 'depth' in t:
            b.axvline(s, color='#c9c8c3', lw=0.8, zorder=0)
            b.annotate(t.split(' for ')[0], (s, 0.0), xycoords=('data', 'axes fraction'), xytext=(-3, 5), textcoords='offset points', rotation=90, ha='right',
                       va='bottom', fontsize=8, color='#52514e')
    for x in (a, b):
        x.grid(color='#ecebe7', lw=0.7)
        x.set_axisbelow(True)
        x.title.set_fontsize(10)
        for s in ('top', 'right'):
            x.spines[s].set_visible(False)
    f.tight_layout()
    f.savefig(path, dpi=130)


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('--rover', required=True, type=Path)
    p.add_argument('--sub', required=True, type=Path)
    a = p.parse_args()
    programs, folder = {'boat': a.rover.resolve(), 'rov': a.sub.resolve()}, Path(tempfile.mkdtemp())
    running, commands = {}, {}
    for i, kind in enumerate(programs):
        (folder / kind).mkdir()
        running[kind], commands[kind] = start(kind, programs[kind], folder / kind, i, {'boat': 300, 'rov': 200}[kind])
    end = time.time() + 900.0
    try:
        for kind, (_, sim, pilot) in running.items():
            pilot.wait(max(1.0, end - time.time()))
            sim.wait(max(120.0, end - time.time()))  # it saves the track at the end of the simulated time
    finally:
        for r in running.values():
            for q in r:
                q.kill()
    data, logs, result = {}, {}, {}
    for kind in programs:
        logs[kind] = events(folder / kind)
        d = np.genfromtxt(folder / kind / 'out' / f'{kind}.csv', delimiter=',', names=True)
        d = data[kind] = d[d['time'] <= logs[kind][-1][0] + 1.0]  # what follows is without a pilot
        result[kind] = {'boat': judge_boat, 'rov': judge_rov}[kind](logs[kind], d)
    shutil.rmtree(OUT, ignore_errors=True)
    good, text = True, []
    for kind, title in (('boat', 'Otter with ArduRover'), ('rov', 'BlueROV2 Heavy with ArduSub')):
        to = OUT / kind
        to.mkdir(parents=True)
        for f in ('scenario.yaml', f'{kind}.parm'):
            shutil.copy(folder / kind / f, to / f)
        d = data[kind]
        keep = [n for n in d.dtype.names if n in ('time', 'north', 'east', 'down', 'roll', 'pitch', 'yaw', 'u', 'v', 'w')]
        some = slice(None, None, max(1, round(0.2 / float(d['time'][1] - d['time'][0]))))
        np.savetxt(to / 'track.csv', np.column_stack([d[n][some] for n in keep]), delimiter=',', header=','.join(keep), comments='', fmt='%.5g')
        (to / 'commands.txt').write_text('\n'.join(f'{s:7.1f}  {t}' for s, t in logs[kind]) + '\n', encoding='utf-8', newline='\n')
        program = programs[kind].read_bytes()
        version = re.search(rb'Ardu(?:Rover|Sub) V[\w.]+ \(\w+\)', program)
        shown = ' '.join([programs[kind].name, *commands[kind][0][1:]])
        text += [f'## {title}', '', f'- Program: {version.group().decode() if version else "unknown version"}, SHA-256 `{hashlib.sha256(program).hexdigest()}`',
                 f'- ArduPilot: `{shown}`', '- OceanTwin: `oceantwin run scenario.yaml --save out`',
                 f'- Pilot: `python examples/ardupilot_drive.py {kind} --port {commands[kind][2][-1]}`',
                 f'- Files: [{kind}/scenario.yaml]({kind}/scenario.yaml), [{kind}/{kind}.parm]({kind}/{kind}.parm), '
                 f'[{kind}/commands.txt]({kind}/commands.txt), [{kind}/track.csv]({kind}/track.csv)', '', '| Check | Measured | Limit | Unit | |', '|---|---|---|---|---|']
        for what, x, limit, unit in result[kind]:
            good &= x < limit
            text.append(f'| {what} | {x:.2f} | {limit:g} | {unit} | {"passed" if x < limit else "FAILED"} |')
        text.append('')
    picture(data, logs, OUT / 'ardupilot.png')
    head = ['# ArduPilot in the loop', '', f'Written by `tools/check_ardupilot.py` on {date.today().isoformat()} for the code `{fingerprint()}`. The numbers come from the '
            'true track in OceanTwin, not from what ArduPilot believes. ArduPilot and OceanTwin wait for each other in every step, but the pilot sends its '
            'commands by the clock on the wall, so a second run gives slightly different numbers.', '', '![Tracks](ardupilot.png)', '']
    (OUT / 'README.md').write_text('\n'.join(head + text), encoding='utf-8', newline='\n')
    (OUT / 'result.json').write_text(json.dumps({'code': fingerprint(), 'passed': bool(good), 'checks': result}, indent=1) + '\n', encoding='utf-8', newline='\n')
    print('\n'.join(text))
    shutil.rmtree(folder)
    raise SystemExit(0 if good else 1)


if __name__ == '__main__':
    main()
