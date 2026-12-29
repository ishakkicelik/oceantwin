"""Mooring lines: the catenary, the printed stiffness of two floating wind turbines, the moving line, and what a user can change."""
import numpy as np
import pytest

from oceantwin_core.floating import Floater
from oceantwin_core.mooring import Mooring, at_rest, excursion, material, read_moordyn, write_moordyn
from oceantwin_core.ocean import Current, Ocean
from oceantwin_core.scenario import load_scenario, run_scenario
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_config


def moored(name, model='static', dt=0.05, ocean=None, **changes):
    cfg = load_config(name)
    v = Floater(cfg)
    sim = Simulator(v, ocean or Ocean(seabed_depth=cfg['depth']), dt)
    sim.mooring = Mooring({**cfg['mooring'], 'model': model, **changes}, sim)
    return v, sim


def test_catenary_of_a_stiff_line_is_the_textbook_one():
    """Without stretch: x = a asinh(V / H) and z = a (sqrt(1 + (V / H)^2) - 1) with a = H / w, for a line that leaves the seabed at its lower end."""
    w, H, L = 1065.30, 5.0e5, 600.0
    piece = [(L, w, 1e15)]
    x, z = excursion(H, w * L, piece)[:2]
    a = H / w
    assert x == pytest.approx(a * np.arcsinh(L / a), rel=1e-6)
    assert z == pytest.approx(a * (np.sqrt(1.0 + (L / a) ** 2) - 1.0), rel=1e-6)


def test_tension_from_the_place_is_the_inverse_of_the_place_from_the_tension():
    pieces = [(60.0, 1065.3, 7.5e8), (400.0, 60.0, 5e7), (300.0, 1065.3, 7.5e8)]
    for H, V in ((2e5, 2.0e5), (9e5, 3.5e5), (3e6, 9.0e5)):
        x, z = excursion(H, V, pieces)[:2]
        h, v = at_rest(x, z, pieces)[:2]
        assert (h, v) == (pytest.approx(H, rel=1e-5), pytest.approx(V, rel=1e-5))


@pytest.mark.parametrize('name, pull, along, heave, turn, yaw', [
    ('oc3_hywind', 1.607e6, 41180.0, 11940.0, 3.111e8, 1.156e7), ('oc4_semi', 1.839e6, 7.08e4, 1.91e4, 8.73e7, 1.17e8)])
def test_stiffness_of_the_lines_as_printed_by_nrel(name, pull, along, heave, turn, yaw, compare):
    """OC3: Jonkman, NREL/TP-500-47535, 2010, equations 5-2 and 5-3. OC4: Robertson et al., NREL/TP-5000-60601, 2014, equations 5-14 and 5-15."""
    _, sim = moored(name)
    m = sim.mooring
    K = m.stiffness()
    K[5, 5] -= m.yaw_stiffness  # the OC3 report adds this one to the lines
    compare(f'Lines of {name}, stiffness of the lines in surge', 'report of NREL', (K[0, 0] / along - 1.0) * 100.0, 1.5, '%')
    compare(f'Lines of {name}, stiffness of the lines in heave', 'report of NREL', (K[2, 2] / heave - 1.0) * 100.0, 1.5, '%')
    compare(f'Lines of {name}, stiffness of the lines in pitch', 'report of NREL', (K[4, 4] / turn - 1.0) * 100.0, 1.5, '%')
    compare(f'Lines of {name}, stiffness of the lines in yaw', 'report of NREL', (K[5, 5] / yaw - 1.0) * 100.0, 1.5, '%')
    compare(f'Lines of {name}, pull of the lines at rest', 'report of NREL', (m.pull(np.zeros(3), np.zeros(3))[2] / pull - 1.0) * 100.0, 3, '%')


def test_moving_line_comes_to_the_shape_at_rest():
    """The chain of points and the catenary are two different calculations. Without motion they must agree."""
    _, sim = moored('oc4_semi', 'dynamic')
    m = sim.mooring
    before = m.tension[:, 0].copy()
    for _ in range(1200):
        sim.steps += 1
        m.update()
    assert m.tension[:, 0] == pytest.approx(before, rel=0.01)
    assert m.load[2] == pytest.approx(m.pull(np.zeros(3), np.zeros(3))[2], rel=0.01)


def test_current_leans_the_lines():
    _, sim = moored('oc4_semi', 'dynamic', ocean=Ocean(seabed_depth=200.0, current=Current(1.0, 90.0)))
    m = sim.mooring
    for _ in range(1200):
        sim.steps += 1
        m.update()
    assert m.load[1] > 2e3  # a current to starboard pushes the lines and these pull the platform to starboard
    assert abs(m.load[0]) < 0.2 * m.load[1] + 2e3


def test_line_breaks_at_its_strength_and_at_a_chosen_time():
    _, sim = moored('oc4_semi', breaks=[{'line': 2, 'at': 1.0}])
    m = sim.mooring
    m.lines[0].strength = 0.5 * m.tension[0, 0]
    for _ in range(30):
        sim.steps += 1
        m.update()
    assert m.lines[0].broken == pytest.approx(sim.dt, abs=1e-9)
    assert m.lines[1].broken == pytest.approx(1.0, abs=2 * sim.dt)
    assert m.lines[2].broken is None
    assert m.tension[0, 0] == m.tension[1, 0] == 0.0 < m.tension[2, 0]


def test_slipped_anchor_takes_tension_away():
    _, sim = moored('drilling_semi')
    _, slack = moored('drilling_semi', slipped=[{'line': 1, 'by': 12}])
    a, b = sim.mooring, slack.mooring
    assert np.linalg.norm(a.lines[0].anchor - b.lines[0].anchor) == pytest.approx(12.0)
    assert b.tension[0, 0] < 0.7 * a.tension[0, 0]
    assert b.tension[1:, 0] == pytest.approx(a.tension[1:, 0], rel=1e-6)


def test_file_of_moordyn_gives_the_same_lines(tmp_path):
    _, sim = moored('oc3_hywind')
    path = tmp_path / 'my_platform_MoorDyn.dat'
    write_moordyn(sim.mooring, path)
    back = read_moordyn(path)
    assert len(back['lines']) == 3
    v = Floater(load_config('oc3_hywind'))
    again = Mooring({'file': str(path), 'model': 'static'}, Simulator(v, Ocean(seabed_depth=320.0), 0.05))
    assert again.tension == pytest.approx(sim.mooring.tension, rel=2e-3)


def test_materials_grow_with_the_square_of_the_diameter():
    small, large = material('chain', 0.05), material('chain', 0.10)
    assert large['mass'] == pytest.approx(4.0 * small['mass'])
    assert material('polyester', 0.15)['mass'] < material('wire', 0.15)['mass'] < material('chain', 0.15)['mass']
    with pytest.raises((ValueError, KeyError)):
        material('steel wool', 0.1)


@pytest.mark.parametrize('change, words', [
    ({'pices': []}, 'unknown entries'), ({'breaks': [{'line': 9, 'at': 1}]}, 'line'), ({'slipped': [{'line': 1}]}, 'by'),
    ({'pieces': [{'type': 'rubber', 'length': 100}]}, 'rubber')])
def test_mistakes_get_a_clear_answer(change, words):
    with pytest.raises(ValueError, match=words):
        moored('oc4_semi', **change)


def test_user_changes_the_lines_in_the_scenario(tmp_path):
    """Everything about the lines can be changed where the platform is used, and a MoorDyn file next to the scenario is found."""
    _, sim = moored('oc4_semi')
    write_moordyn(sim.mooring, tmp_path / 'lines.dat')
    text = ('name: mine\ndescription: d\nduration: 2\ndt: 0.05\nocean: {seabed_depth: 200}\nvehicles:\n'
            '  - {name: a, model: oc4_semi, mooring: {file: lines.dat}}\n'
            '  - {name: b, model: oc4_semi, start: [3000, 0, 0], mooring: {lines: 6, model: static}}\n')
    (tmp_path / 'mine.yaml').write_text(text, encoding='utf-8')
    r = run_scenario(load_scenario(str(tmp_path / 'mine.yaml')))
    assert len(r.agents['a'].sim.mooring.lines) == 3 and len(r.agents['b'].sim.mooring.lines) == 6
    assert r.metrics['a']['line_tension_max_kN'] == pytest.approx(sim.mooring.tension[:, 0].max() / 1e3, rel=0.05)


def test_curve_for_sensors_is_the_catenary():
    """Straight pieces of 34 m would lie up to 0.3 m beside the chain. The smooth curve must follow the exact shape of the line at rest."""
    _, sim = moored('drilling_semi')
    m = sim.mooring
    line, end = m.lines[0], m._end(m.lines[0])[0]
    exact, curve = line.points(end, 20000), m.curve(5)[0]
    hangs = curve[:, 2] < exact[:, 2].max() - 1.0  # not at the place where the chain leaves the ground
    away = np.array([np.linalg.norm(exact - p, axis=1).min() for p in curve[hangs]])
    assert away.max() < 0.1


def test_a_shape_for_every_line():
    """Light and heavy pieces, slack and tight, also at the edge between them and almost upright: the ends come out where they are."""
    rng = np.random.default_rng(3)
    for _ in range(6000):
        pieces = [(10 ** rng.uniform(1, 3), 10 ** rng.uniform(1, 3.6), 10 ** rng.uniform(7.5, 10.7)) for _ in range(rng.integers(1, 4))]
        total, ground = sum(p[0] for p in pieces), bool(rng.integers(0, 2))
        z = total * rng.uniform(0.05, 1.0003)
        far = np.sqrt(max((total * rng.uniform(0.9, 1.002)) ** 2 - z * z, 0.0))
        x = far * rng.uniform() if rng.uniform() < 0.5 else abs(total - z) * abs(1.0 + rng.normal() * 10 ** rng.uniform(-6, 0))
        H, V, K = at_rest(x, z, pieces, ground)
        assert H >= 0.0 and np.isfinite(K).all()
        if K.any() and x > 1e-3 * z and x > 2e-4 * total:  # else it hangs straight down, or stands upright
            assert np.abs(np.array(excursion(H, V, pieces, ground)[:2]) - [x, z]).sum() < 2e-4 * total


def test_tendon_that_becomes_slack_for_a_moment():
    """164.934 m of pipe between points 164.917 m apart: a wave lowered the platform. It must hang, not stop the run."""
    H, V, _ = at_rest(0.0169886, 164.917, [(164.934, 2359.3, 4.22e10)], True)
    assert H < 1.0 and V == pytest.approx(2359.3 * 164.917, rel=1e-3)
