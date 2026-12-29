import numpy as np

from oceantwin_core.cache import _tidy, kept
from oceantwin_core.scenario import build_scenario, load_scenario


def test_results_are_made_once_for_the_same_input(tmp_path, monkeypatch):
    monkeypatch.setenv('OCEANTWIN_CACHE', str(tmp_path / 'cache'))
    made, out = [], tmp_path / 'out'
    out.mkdir()

    def make():
        made.append(1)
        (out / 'picture').write_bytes(b'abc')
        return np.arange(3.0)
    for _ in range(3):
        (out / 'picture').unlink(missing_ok=True)
        assert np.array_equal(kept('test', [np.ones(4), 'a', 2.0], make, out, ['picture']), [0, 1, 2])
        assert (out / 'picture').read_bytes() == b'abc'
    assert len(made) == 1
    for other in ([np.ones(4), 'a', 2.5], [np.ones(4, 'f4'), 'a', 2.0], [np.ones((2, 2)), 'a', 2.0], [np.ones(4), ['a', 2.0]]):
        kept('test', other, make, out, ['picture'])
    assert len(made) == 5
    # A damaged entry is made again
    for p in (tmp_path / 'cache').glob('test-*/result'):
        p.write_bytes(b'')
    kept('test', [np.ones(4), 'a', 2.0], make, out, ['picture'])
    assert len(made) == 6
    monkeypatch.setattr('oceantwin_core.cache.LIMIT', 0)
    _tidy(tmp_path / 'cache')
    assert not list((tmp_path / 'cache').glob('test-*'))


def test_waves_near_the_coast_are_the_same_with_and_without_cache(tmp_path, monkeypatch):
    cfg = load_scenario('narrow_channel')
    p = np.array([[0.0, 0.0], [120.0, -40.0], [-60.0, 90.0]])

    def heights():
        ocean = next(iter(build_scenario(cfg)[1].values())).sim.ocean
        return ocean.waves.local.factor, ocean.elevation(p[:, 0], p[:, 1], 12.0)
    first = heights()
    monkeypatch.setenv('OCEANTWIN_CACHE', str(tmp_path))
    for _ in range(2):
        for a, b in zip(first, heights()):
            assert np.array_equal(a, b)
    assert len(list(tmp_path.glob('waves-*'))) == 1


def test_first_run_is_like_the_later_ones(monkeypatch, tmp_path):
    """A part of a larger array has another order in the memory than its copy from the disk, and that can change the last digit of a sum."""
    make = lambda: np.arange(12.0).reshape(3, 4)[:, ::2]
    for place in ('off', str(tmp_path), str(tmp_path)):  # without the disk, the first run, a later run
        monkeypatch.setenv('OCEANTWIN_CACHE', place)
        a = kept('order', [1], make)
        assert a.strides == (16, 8) and np.array_equal(a, make())
