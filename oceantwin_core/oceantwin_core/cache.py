"""Results that take long to calculate and depend only on their input are kept on the disk, so the next start is faster.

They are in ~/.cache/oceantwin. The environment variable OCEANTWIN_CACHE names another folder, or `off` to keep nothing. The name of an
entry is a checksum of its input and of the source code of this package, so an old result is never used after a change. The oldest
entries are deleted when the folder grows beyond LIMIT. You can delete the whole folder at any time.
"""
import hashlib
import os
import pickle
import shutil
import tempfile
from functools import lru_cache
from pathlib import Path

import numpy as np

LIMIT = 2e9  # bytes


def place():
    """The folder, or None if nothing is kept."""
    name = os.environ.get('OCEANTWIN_CACHE', '')
    return None if name.lower() in ('off', '0', 'no') else Path(name) if name else Path.home() / '.cache' / 'oceantwin'


@lru_cache
def _source():
    """Checksum of the code and of the files that the results are made of."""
    h, here = hashlib.sha256(np.__version__.encode()), Path(__file__).parent
    for p in sorted([*here.glob('*.py'), *(here / 'gazebo_assets').glob('*')]):
        if p.is_file():
            h.update(p.name.encode() + p.read_bytes())
    return h.digest()


def _add(h, x):
    if isinstance(x, np.ndarray):
        h.update(f'{x.dtype}{x.shape}'.encode() + np.ascontiguousarray(x).tobytes())
    elif isinstance(x, (list, tuple)):
        h.update(f'({len(x)}'.encode())
        for y in x:
            _add(h, y)
    else:
        h.update(repr(x).encode() + b';')


def _again(result):
    """The result as it comes from the disk. Otherwise the first run could differ from the later ones in the last digit."""
    return pickle.loads(pickle.dumps(result, protocol=4))


def kept(name, parts, make, folder=None, files=()):
    """The result of make(). It is calculated only if there is no entry for the input `parts` (numbers, text, arrays, lists of them).

    files: names of files that make() writes into the folder. They are kept too.
    """
    base = place()
    if base is None:
        return _again(make())
    h = hashlib.sha256(_source())
    _add(h, parts)
    entry = base / f'{name}-{h.hexdigest()[:24]}'
    try:
        with open(entry / 'result', 'rb') as f:
            result = pickle.load(f)
        for n in files:
            shutil.copyfile(entry / n, Path(folder) / n)
        os.utime(entry / 'result')  # it was used just now
        return result
    except Exception:  # not there, or not complete
        pass
    result = _again(make())
    try:
        base.mkdir(parents=True, exist_ok=True)
        new = Path(tempfile.mkdtemp(prefix='new-', dir=base))
        with open(new / 'result', 'wb') as f:
            pickle.dump(result, f, protocol=4)
        for n in files:
            shutil.copyfile(Path(folder) / n, new / n)
        try:
            os.replace(new, entry)
        except OSError:  # another program was faster
            shutil.rmtree(new, ignore_errors=True)
        _tidy(base)
    except OSError:  # no space or no permission: the result is still right
        pass
    return result


def _tidy(base):
    """Delete the entries that were not used for the longest time until the folder is small enough."""
    entries = []
    for p in base.iterdir():
        if (p / 'result').is_file():
            entries.append(((p / 'result').stat().st_mtime, sum(f.stat().st_size for f in p.iterdir()), p))
    total = sum(e[1] for e in entries)
    for _, size, p in sorted(entries, key=lambda e: e[0]):
        if total <= LIMIT:
            break
        shutil.rmtree(p, ignore_errors=True)
        total -= size
