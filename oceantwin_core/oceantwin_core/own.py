"""Sensors and controllers that the user writes.

A scenario names them as `code: my_file.py:MyClass` (relative to the scenario file) or `code: my_package.module:MyClass`.
All other entries go to the class as keyword arguments. A scenario with such an entry runs that code.

    class MySensor:                               # sensors: {my_sensor: {code: ..., rate: 5}}
        def measure(self, sim, rng, others):      # returns a dictionary, or None for no measurement
            return {'temperature': 18.0 - 0.05 * sim.position[2] + 0.02 * rng.standard_normal()}

    class MyController:                           # controller: {code: ...}
        def __init__(self, vehicle, gain=1.0): ...
        def update(self, state, dt, measurements):   # returns one number for each actuator, 20 times per second
            return [100.0, 100.0]

A controller can have the attribute period, the time in s between two calls (0.05 if it is missing), and the function attach(sim),
which gets the simulator of the vehicle once at the start.

sim has the true position (NED), R, nu, t and ocean of the vehicle, others those of the other vehicles. state has position, R
and nu, from the truth or from the navigation filter.
"""
import importlib
import importlib.util
import sys
from pathlib import Path


def load(code, **options):
    """Object of the class in `file.py:Class` or `module:Class`."""
    place, _, name = str(code).rpartition(':')
    if not place or not name.isidentifier():
        raise ValueError(f"code must be 'file.py:Class' or 'module:Class', got '{code}'")
    if place.endswith('.py'):
        path = Path(place).resolve()
        if not path.is_file():
            raise FileNotFoundError(f'no file {path}')
        key = f'oceantwin_own_{abs(hash(str(path)))}_{path.stem}'
        module = sys.modules.get(key)
        if module is None:
            spec = importlib.util.spec_from_file_location(key, path)
            module = importlib.util.module_from_spec(spec)
            sys.modules[key] = module
            try:
                spec.loader.exec_module(module)
            except BaseException:
                del sys.modules[key]
                raise
    else:
        module = importlib.import_module(place)
    if not hasattr(module, name):
        raise ValueError(f"no class '{name}' in {place}")
    return getattr(module, name)(**options)


def resolve(cfg, folder):
    """Make the files in the `code` entries of a scenario relative to its folder."""
    for entry in [*(cfg.get('vehicles') or ()), *(cfg.get('swarms') or ())]:
        for part in [entry.get('controller'), entry.get('avoid'), entry.get('planner'), *(entry.get('sensors') or {}).values()]:
            if isinstance(part, dict) and '.py:' in str(part.get('code', '')):
                place, _, name = part['code'].rpartition(':')
                if not Path(place).is_absolute():
                    part['code'] = f'{(Path(folder) / place).as_posix()}:{name}'
