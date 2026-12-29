"""Drift forces of the ships in MSS as a small table without units.

    python tools/make_drift_table.py path/to/MSS-master

Reads vessel.driftfrc of HYDRO/vessels_shipx/s175/s175.mat and .../supply/supply.mat (T. I. Fossen, MIT License) and
writes oceantwin_core/oceantwin_core/config/wave_drift.npz. MSS had these
files on 20 November 2025, newer versions have other tables. Force along / (rho g a^2 B / 2), across / (... L), moment / (... L^2).
"""
import sys
from pathlib import Path

import numpy as np
from scipy.io import loadmat

out = {}
for name in ('s175', 'supply'):
    v = loadmat(Path(sys.argv[1]) / 'HYDRO' / 'vessels_shipx' / name / f'{name}.mat', squeeze_me=True, struct_as_record=False)['vessel']
    L, B, d = float(v.main.Lpp), float(v.main.B), v.driftfrc
    speeds = np.atleast_1d(np.asarray(v.velocities, float))
    angles = np.degrees(np.asarray(v.headings, float))
    assert np.allclose(angles[:19], np.arange(0, 181, 10), atol=0.01)
    q = 0.5 * 1025.0 * 9.81
    data = np.stack([d.amp[i][:, :19, :len(speeds)] / (q * s) for i, s in ((0, B), (1, L), (5, L * L))], -1)
    data[:, [0, 18], :, 1:] = 0.0  # no side force in waves along the hull
    out |= {f'{name}_root': np.ravel(d.w) * np.sqrt(L / 9.81), f'{name}_froude': speeds / np.sqrt(9.81 * L),
            f'{name}_drift': data.transpose(2, 0, 1, 3).astype(np.float32)}
    print(name, L, B, 'speeds', speeds, 'largest', np.abs(data).max((0, 1, 2)))
np.savez_compressed(Path(__file__).resolve().parents[1] / 'oceantwin_core' / 'oceantwin_core' / 'config' / 'wave_drift.npz', **out)
