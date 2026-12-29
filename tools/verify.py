"""Runs all tests in parallel and writes one report, VERIFICATION.md.

    python tools/verify.py                 the core on this computer
    python3 tools/verify.py --ros          also ROS 2 and Gazebo, after colcon build and source install/setup.bash
    python tools/verify.py --report        only writes the report again

The results of every system are kept in verification/, so the report shows for example Windows and Ubuntu together.
"""
import argparse
import hashlib
import json
import os
import platform
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor
from datetime import date
from importlib.metadata import PackageNotFoundError, version
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
KEPT = ROOT / 'verification'
CODE = 'oceantwin_core', 'oceantwin_ros', 'oceantwin_msgs', 'oceantwin_gazebo'
ENDINGS = {'.py', '.yaml', '.msg', '.srv', '.cpp', '.hh', '.js', '.html', '.xml', '.txt', '.npz', '.csv'}
ROS_PARTS = 'topic or numbers or frames or axes', 'velocity or wrong or stop', 'fault or pause or rviz or program'


def fingerprint():
    """One number for all source files, so that everybody can see for which code the results are."""
    h = hashlib.sha256()
    for folder in CODE:
        for f in sorted((ROOT / folder).rglob('*'), key=lambda f: f.relative_to(ROOT).as_posix()):
            if f.suffix in ENDINGS and not any(p in ('__pycache__', 'build') or p.endswith('.egg-info') for p in f.parts):
                data = f.read_bytes()
                h.update(f.relative_to(ROOT).as_posix().encode() + (data if f.suffix == '.npz' else data.replace(b'\r\n', b'\n')))
    return h.hexdigest()[:16]


def packages():
    out = {'Python': platform.python_version()}
    for name in ('numpy', 'scipy', 'matplotlib', 'pillow', 'pytest'):
        try:
            out[name] = version(name)
        except PackageNotFoundError:
            pass
    return out


def run_tests(arguments, folder, name, env=None):
    file = Path(folder, f'{name}.xml')
    start = time.time()
    p = subprocess.run([sys.executable, '-m', 'pytest', '-q', '-p', 'no:cacheprovider', f'--junitxml={file}', *arguments], cwd=folder,
                       capture_output=True, text=True, encoding='utf-8', errors='replace', env=env)
    if not file.exists():
        return [{'test': ' '.join(arguments), 'result': 'failed', 'seconds': time.time() - start, 'text': p.stdout[-3000:] + p.stderr[-1000:], 'compare': []}]
    out = []
    for case in ET.parse(file).getroot().iter('testcase'):
        bad = case.find('failure') if case.find('failure') is not None else case.find('error')
        out.append({'test': case.get('classname', '').split('.')[-1] + '::' + case.get('name', ''), 'seconds': float(case.get('time', 0.0)),
                    'result': 'failed' if bad is not None else 'skipped' if case.find('skipped') is not None else 'passed',
                    'text': (bad.text or '')[-3000:] if bad is not None else '',
                    'compare': [json.loads(q.get('value')) for q in case.iter('property') if q.get('name') == 'compare']})
    return out


def core(workers, folder):
    env = {**os.environ, 'OPENBLAS_NUM_THREADS': '1', 'PYTHONPATH': os.pathsep.join([str(ROOT / 'oceantwin_core'), os.environ.get('PYTHONPATH', '')])}
    tests = ROOT / 'oceantwin_core' / 'test'
    listed = subprocess.run([sys.executable, '-m', 'pytest', '--collect-only', '-q', '-p', 'no:cacheprovider', str(tests)], cwd=tests.parent,
                            capture_output=True, text=True, encoding='utf-8', env=env).stdout.splitlines()
    names = [x.strip() for x in listed if '::' in x]
    groups = []
    for n in names:  # up to six tests of one file together, the long runs against MATLAB alone
        file, most = n.split('::')[0], 1 if 'closed_loop' in n or 'slipped_anchor' in n else 6
        if groups and groups[-1][0].split('::')[0] == file and len(groups[-1]) < most:
            groups[-1].append(n)
        else:
            groups.append([n])
    groups.sort(key=lambda g: not any(x in g[0] for x in ('closed_loop', 'colregs', 'slipped_anchor')))  # the long ones first
    done = [0]

    def one(job):
        i, g = job
        out = run_tests([str(tests.parent / n) for n in g], folder, f'core_{i}', env)
        out += [{'test': f'{g[0]} and the {len(g) - 1} after it: no result', 'result': 'failed', 'seconds': 0.0, 'text': 'pytest gave fewer results than tests', 'compare': []}] * (len(g) - len(out))
        done[0] += len(g)
        print(f'\r{done[0]} of {len(names)} tests', end='', file=sys.stderr, flush=True)
        return out
    with ThreadPoolExecutor(workers) as pool:
        out = [t for r in pool.map(one, enumerate(groups)) for t in r]
    print(file=sys.stderr)
    return out


def ros(folder):
    def one(job):
        i, part = job
        env = {**os.environ, 'ROS_DOMAIN_ID': str(61 + i), 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST', 'OPENBLAS_NUM_THREADS': '1'}
        return run_tests([str(ROOT / 'oceantwin_ros' / 'test' / 'test_node.py'), '-k', part], folder, f'ros_{i}', env)
    with ThreadPoolExecutor(3) as pool:
        out = [t for r in pool.map(one, enumerate(ROS_PARTS)) for t in r]
    env = {**os.environ, 'ROS_DOMAIN_ID': '64', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST', 'OPENBLAS_NUM_THREADS': '1'}
    out += run_tests([str(ROOT / 'oceantwin_ros' / 'test' / 'test_platforms.py')], folder, 'ros_platforms', env)
    start = time.time()
    p = subprocess.run(['bash', str(ROOT / 'tools' / 'check_gazebo.sh'), 'fleet'], capture_output=True, text=True)
    out.append({'test': 'check_gazebo.sh::the scene fleet loads and a camera sends a picture', 'seconds': time.time() - start,
                'result': 'passed' if p.returncode == 0 else 'failed', 'text': p.stderr[-3000:], 'compare': []})
    return out


def number(x):
    return '0' if x == 0 else f'{x:.0e}'.replace('e-0', 'e-') if abs(x) < 1e-3 else f'{x:.2g}'


def report():
    runs = [json.loads(f.read_text(encoding='utf-8')) for f in sorted(KEPT.glob('*.json'))]
    code = fingerprint()
    lines = ['# Verification', '', 'Written by `tools/verify.py`, do not edit it by hand.', '',
             'Verification answers one question: does the program calculate what its equations say? It does not say how close a vehicle in the '
             'simulator is to one real vehicle. For that see [Limits](manual/limits.md).', '', '## Tests', '',
             '| System | Date | Part | Passed | Failed | Skipped | Code |', '|---|---|---|---|---|---|---|']
    for r in runs:
        for part in ('core', 'ros'):
            t = [x for x in r['tests'] if x['part'] == part]
            if t:
                n = [sum(x['result'] == k for x in t) for k in ('passed', 'failed', 'skipped')]
                lines.append(f"| {r['system']} | {r['date']} | {'ROS 2 and Gazebo' if part == 'ros' else 'core'} | {n[0]} | {n[1]} | {n[2]} | "
                             f"{'this version' if r['code'] == code else 'older, ' + r['code']} |")
    lines += ['', f'The fingerprint of this version of the code is `{code}`. The software: '
              + '; '.join(f"{r['system']}: " + ', '.join(f'{k} {v}' for k, v in r['packages'].items()) for r in runs) + '.']
    bad = [(r['system'], x['test']) for r in runs for x in r['tests'] if x['result'] == 'failed']
    if bad:
        lines += ['', '**Failed:**', '', *(f'- {s}: `{t}`' for s, t in bad)]
    largest, where = {}, {}
    for r in runs:
        for x in r['tests']:
            for what, source, d, limit, unit in x['compare']:
                key = what, source, limit, unit
                largest[key] = max(d, largest.get(key, 0.0))
                where.setdefault(key, x['test'].split('::')[0])
    lines += ['', '## Largest difference that was measured', '',
              'From the same run. The test fails when the difference is above the limit.', '',
              '| What | Compared with | Largest difference | Limit | Unit | Test |', '|---|---|---|---|---|---|']
    lines += [f'| {a} | {b} | {number(d)} | {number(limit)} | {unit} | `{where[a, b, limit, unit]}.py` |' for (a, b, limit, unit), d in largest.items()]
    for f in sorted(KEPT.glob('*/README.md')):
        lines += ['', f'## {f.read_text(encoding="utf-8").splitlines()[0].lstrip("# ")}', '', f'See [{f.relative_to(ROOT).as_posix()}]({f.relative_to(ROOT).as_posix()}).']
    (ROOT / 'VERIFICATION.md').write_text('\n'.join(lines) + '\n', encoding='utf-8', newline='\n')
    print('wrote VERIFICATION.md')
    return bad


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('--workers', type=int, default=max(1, min(8, (os.cpu_count() or 2) // 2)))
    p.add_argument('--ros', action='store_true', help='also the tests with ROS 2 and Gazebo')
    p.add_argument('--no-core', action='store_true', help='keep the results of the core from the last run')
    p.add_argument('--report', action='store_true', help='no tests, only the report')
    a = p.parse_args()
    if not a.report:
        KEPT.mkdir(exist_ok=True)
        system = platform.system()
        if system == 'Linux':
            system = platform.freedesktop_os_release().get('PRETTY_NAME', system)
        elif system == 'Windows':
            system = f'Windows {platform.release()}'
        file, code, old = KEPT / f'{platform.system().lower()}.json', fingerprint(), []
        if a.no_core and file.exists():
            last = json.loads(file.read_text(encoding='utf-8'))
            if last['code'] != code:
                p.error('the code has changed since the last run, so the core has to run again')
            old = [t for t in last['tests'] if t['part'] == 'core']
        start = time.time()
        with tempfile.TemporaryDirectory() as folder:
            tests = old + ([] if a.no_core else [{**t, 'part': 'core'} for t in core(a.workers, folder)])
            tests += [{**t, 'part': 'ros'} for t in ros(folder)] if a.ros else []
        versions = packages()
        if a.ros:
            versions['ROS'] = os.environ.get('ROS_DISTRO', '?')
            versions['Gazebo'] = subprocess.run(['gz', 'sim', '--versions'], capture_output=True, text=True).stdout.split()[0]
        if fingerprint() != code:
            p.error('somebody changed the code during the run, nothing was written')
        file.write_text(json.dumps({'system': system, 'date': date.today().isoformat(), 'code': code, 'packages': versions, 'tests': tests}, indent=1) + '\n',
                        encoding='utf-8', newline='\n')
        for t in tests:
            if t['result'] == 'failed':
                print(f"FAILED {t['test']}\n{t['text']}\n")
        print(f'{sum(t["result"] == "passed" for t in tests)} of {len(tests)} tests passed in {time.time() - start:.0f} s')
    raise SystemExit(1 if report() else 0)


if __name__ == '__main__':
    main()
