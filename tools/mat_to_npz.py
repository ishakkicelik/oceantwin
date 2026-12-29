"""Convert the MATLAB reference files to the NPZ files used by the tests (needs SciPy)."""
import sys

import numpy as np
from scipy.io import loadmat


def convert(source, target):
    data = loadmat(source, squeeze_me=True, struct_as_record=False)
    out = {}
    for name, value in data.items():
        if name.startswith('__') or name == 'sim_names':
            continue
        if hasattr(value, '_fieldnames'):
            for f in value._fieldnames:
                out[f'{name}_{f}'] = np.asarray(getattr(value, f), float)
        else:
            out[name] = np.asarray(value, float)
    np.savez_compressed(target, **out)
    print(target, len(out), 'arrays')


if __name__ == '__main__':
    convert(*sys.argv[1:3])
