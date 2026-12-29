"""Checks the entries of a scenario file, so that a typing error gives a clear message."""
from difflib import get_close_matches
from inspect import signature

import numpy as np


def check(values, allowed, what, needed=()):
    """Raises a ValueError when values is no dictionary, has a name that is not allowed, or lacks a needed one."""
    if not isinstance(values, dict):
        raise ValueError(f'{what[:1].upper()}{what[1:]}: entries with names are needed here, for example {{{next(iter(allowed), "name")}: ...}}, not {values!r}')
    unknown = sorted(str(k) for k in set(values) - set(allowed))
    if unknown:
        close = get_close_matches(unknown[0], [str(a) for a in allowed], 1)
        raise ValueError(f'unknown entries {unknown} in {what}.' + (f" Did you mean '{close[0]}'?" if close else '') + f' Allowed: {sorted(allowed)}')
    missing = [n for n in needed if values.get(n) is None]
    if missing:
        names = ' and '.join(f"'{m}'" for m in missing)
        raise ValueError(f'the {"entry" if len(missing) == 1 else "entries"} {names} {"is" if len(missing) == 1 else "are"} missing in {what}')


def dice(seed, *more):
    """A generator of random numbers. seed is a number or a list, also a nested one, which NumPy itself refuses since version 2.5."""
    flat, rest = [], [seed, *more]
    while rest:
        x = rest.pop(0)
        if isinstance(x, (list, tuple, np.ndarray)):
            rest[:0] = list(x)
        else:
            flat.append(x)
    return np.random.default_rng(flat)


def number(value, name, what):
    """The value as a number. Text such as 5m gives a ValueError."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        try:
            return float(value)  # YAML reads 1e3 as text
        except (TypeError, ValueError):
            raise ValueError(f"'{name}' in {what} must be a number, got {value!r}") from None
    return value


def arguments(function, values, what, hidden=(), words=()):
    """The entries as arguments of a function or class: names, needed ones and numbers are checked.

    hidden are arguments that the program sets itself, words are numbers that can also be a word."""
    names = {n: p for n, p in signature(function).parameters.items() if n != 'self' and n not in hidden}
    check(values, names, what, [n for n, p in names.items() if p.default is p.empty])
    out = dict(values)
    for n, v in values.items():
        default = names[n].default
        if n not in words and (names[n].annotation is float or (isinstance(default, (int, float)) and not isinstance(default, bool))) and v is not None:
            out[n] = number(v, n, what)
    return out
