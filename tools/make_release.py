"""The installer file for the release page: one wheel with the core, the viewer, the maps and all licenses.

    python tools/make_release.py        writes dist/oceantwin_core-VERSION-py3-none-any.whl

Installs the file in a new environment afterwards and starts a dive with it, so that a missing file is found here
and not by the users. It takes about half a minute. The computer needs setuptools and the packages of the core.
"""
import os
import shutil
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def run(*command, **more):
    r = subprocess.run([str(c) for c in command], capture_output=True, text=True, encoding='utf-8', **more)
    if r.returncode:
        raise RuntimeError(f'{command} failed:\n{r.stdout[-2000:]}\n{r.stderr[-3000:]}')
    return r.stdout


def main():
    out = ROOT / 'dist'
    env = {k: v for k, v in os.environ.items() if k != 'PYTHONPATH'} | {'PYTHONUTF8': '1', 'OPENBLAS_NUM_THREADS': '1'}
    with tempfile.TemporaryDirectory(prefix='oceantwin_release_') as temp:
        temp = Path(temp)
        shutil.copytree(ROOT / 'oceantwin_core', temp / 'source',
                        ignore=shutil.ignore_patterns('__pycache__', 'build', '*.egg-info', '.pytest_cache'))
        # setuptools takes every file NOTICE* along with the license
        shutil.copy(ROOT / 'THIRD_PARTY.md', temp / 'source' / 'NOTICE.md')
        run(sys.executable, '-m', 'pip', 'wheel', '--no-deps', '--no-index', '--no-build-isolation', '-w', temp, temp / 'source', env=env)
        wheel, = temp.glob('*.whl')
        names = {n.split('/')[-1] for n in zipfile.ZipFile(wheel).namelist()}
        if not {'LICENSE', 'NOTICE.md'} <= names:
            raise RuntimeError('the licenses are not in the file')

        run(sys.executable, '-m', 'venv', '--system-site-packages', temp / 'venv')
        python = next(p for p in (temp / 'venv/Scripts/python.exe', temp / 'venv/bin/python') if p.exists())
        run(python, '-m', 'pip', 'install', '--no-deps', '--no-index', '--force-reinstall', wheel, env=env)
        where = run(python, '-c', 'import oceantwin_core; print(oceantwin_core.__file__)', cwd=temp, env=env)
        if (temp / 'venv').resolve() not in Path(where.strip()).resolve().parents:
            raise RuntimeError(f'the test took {where.strip()}, not the new file')
        run(python.with_name('oceantwin' + python.suffix), 'view', 'rov_inspection', '--no-browser', '--output', 'dive.html', cwd=temp, env=env)
        if (temp / 'dive.html').stat().st_size < 1e6:
            raise RuntimeError('the page of the dive is not complete')
        if '5.00 MW' not in run(python.with_name('oceantwin' + python.suffix), 'platform', 'oc4_semi', '--wind', '11.4', cwd=temp, env=env):
            raise RuntimeError('the wind turbine does not reach its power')
        out.mkdir(exist_ok=True)
        shutil.copy(wheel, out)
    print(f'{out / wheel.name}: {(out / wheel.name).stat().st_size / 1e6:.0f} MB, installed and tested')


if __name__ == '__main__':
    main()
