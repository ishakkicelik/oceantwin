"""The scene editor: every thing on its list can be built, saved and read again, and wrong routes are found."""
import json
import re
import threading
import urllib.error
import urllib.request

import pytest
import yaml

from oceantwin_core.edit import EMPTY, make_server, problems
from oceantwin_core.scenario import available_scenarios, build_scenario, load_scenario
from oceantwin_core.structures import CATALOG, STRUCTURES
from oceantwin_core.view import EDITOR, SCRIPTS, page

COAST = {'coast': {'line': [[-300, 80], [300, 80]], 'land': 'right', 'height': 20}}


@pytest.fixture
def server(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    s = make_server('mine.yaml', 0)
    threading.Thread(target=s.serve_forever, daemon=True).start()
    yield f'http://127.0.0.1:{s.server_port}'
    s.shutdown()
    s.server_close()


def ask(url, data=None, **headers):
    body = None if data is None else json.dumps(data).encode()
    with urllib.request.urlopen(urllib.request.Request(url, body, {'Content-Type': 'application/json', **headers})) as r:
        return r.read()


def test_everything_on_the_list_can_be_placed(server):
    assert set(CATALOG) == set(STRUCTURES) | {'breakwater'}
    things = []
    for k, (kind, (_, shape, fields, preset)) in enumerate(CATALOG.items()):
        x = 40.0 * k - 300.0
        place = {'point': {'at': [x, -50.0]}, 'line': {'from': [x, 60.0], 'to': [x + 120.0, 60.0]},
                 'points': {'points': [[x, 0.0], [x + 30.0, 10.0]]}}[shape]
        settings = {f[0]: f[1][0] if isinstance(f[1], list) else f[1] for f in fields if f[1] is not None}
        things += [{'type': kind, **preset, **place}, {'type': kind, **settings, **place}]
    r = json.loads(ask(server + '/build', {**EMPTY, 'world': {**COAST, 'structures': things}}))
    assert len(r['scene']['structures']) == len(things) - 2  # the breakwaters are part of the ground
    assert r['scene']['calm']['shape'] and r['problems'] == []


def test_wrong_routes_are_found(server):
    boat = {'name': 'boat', 'model': 'otter', 'start': [0, 0, 0]}

    def texts(points, structures=()):
        cfg = {**EMPTY, 'world': {**COAST, 'structures': list(structures)}, 'vehicles': [{**boat, 'mission': {'type': 'follow', 'points': points}}]}
        return [p['text'] for p in json.loads(ask(server + '/build', cfg))['problems']]
    assert texts([[60, 0, 0]]) == []
    assert 'aground' in texts([[0, 150, 0]])[0]
    assert 'hits a structure' in texts([[60, 0, 0]], [{'type': 'quay', 'from': [30, -20], 'to': [30, 20]}])[0]


def test_no_built_in_scenario_has_a_wrong_route():
    for name in available_scenarios():
        cfg = load_scenario(name)
        world, agents, _ = build_scenario(cfg)
        assert problems(world, agents) == [], name


def test_save_run_and_errors(server, tmp_path):
    cfg = {**EMPTY, 'duration': 3, 'vehicles': [{'name': 'boat', 'model': 'otter', 'start': [0, 0, 0]}]}
    ask(server + '/save', cfg)
    assert load_scenario(tmp_path / 'mine.yaml') == cfg
    ask(server + '/run', cfg)
    for _ in range(200):
        text = ask(server + '/replay').decode()
        if 'OCEANTWIN_DATA' in text:
            break
        assert 'Simulating' in text
        threading.Event().wait(0.1)
    assert 'OCEANTWIN_DATA' in text
    with pytest.raises(urllib.error.HTTPError) as e:
        ask(server + '/build', {**cfg, 'world': {'structures': [{'type': 'castle'}]}})
    assert "unknown structure 'castle'" in json.loads(e.value.read())['error']


def test_other_pages_cannot_use_the_server(server):
    for headers in ({'Origin': 'http://example.org'}, {'Host': 'example.org'}, {'Content-Type': 'text/plain'}):
        with pytest.raises(urllib.error.HTTPError) as e:
            ask(server + '/save', EMPTY, **headers)
        assert e.value.code == 403


def test_comments_of_an_old_file_are_kept(tmp_path):
    from oceantwin_core.edit import Editor
    path = tmp_path / 'old.yaml'
    path.write_text('name: old\n# a note\nduration: 5\n', encoding='utf-8')
    Editor(str(path)).save({'name': 'old', 'duration': 6})
    assert '# a note' in (tmp_path / 'old.yaml.bak').read_text(encoding='utf-8')
    assert yaml.safe_load(path.read_text(encoding='utf-8'))['duration'] == 6


@pytest.mark.parametrize('name, scripts', [('page.html', SCRIPTS), ('edit.html', EDITOR)])
def test_a_page_needs_no_other_file(name, scripts):
    """The font, the logo and all scripts are inside, so a replay can be sent to somebody as one file."""
    text = page(None, name, scripts)
    assert text.count('data:image/svg+xml;base64,') == 2 and 'data:font/woff;base64,' in text and '<script src=' not in text
    links = re.findall(r'(?:src|href)="([^"]*)"', re.sub(r'<script>.*?</script>', '', text, flags=re.S))
    assert len(links) == 2 and all(x.startswith('data:') for x in links)


def test_every_platform_can_be_placed_and_its_lines_changed(server):
    models = {m['name']: m for m in json.loads(ask(server + '/start'))['models'] if m['kind'] == 'platform'}
    assert {'oc3_hywind', 'oc4_semi', 'issc_tlp', 'drilling_semi'} <= set(models)

    def build(depth, **entry):
        cfg = {**EMPTY, 'ocean': {'seabed_depth': depth}, 'vehicles': [{'name': 'rig', 'start': [0, 0, 0], 'heading': 30, **entry}]}
        r = json.loads(ask(server + '/build', cfg))
        return r['scene']['vehicles'][0], [p['text'] for p in r['problems']]
    for name, m in models.items():
        scene, found = build(m['depth'], model=name)
        assert found == [] and scene['frame']['parts'] and scene['mooring']
        assert ('turbine' in scene['frame']) == m['turbine']
    scene, _ = build(200, model='oc4_semi', mooring={'lines': 6, 'anchor': {'radius': 800}}, turbine={'stop': 60})
    assert len(scene['mooring']['lengths']) == 6 and models['oc4_semi']['lines'] == 3
    assert 'made for 200 m' in build(150, model='oc4_semi')[1][0]
    assert any('stands on the ground' in t for t in build(15, model='oc4_semi')[1])

