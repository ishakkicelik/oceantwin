"""The world that is written for Gazebo."""
import json
import re
import struct
import xml.etree.ElementTree as ET

import numpy as np
import pytest

pytest.importorskip('PIL')

from oceantwin_core import rig  # noqa: E402
from oceantwin_core.gazebo import CLOUDS, write_world  # noqa: E402
from oceantwin_core.scenario import build_scenario, load_scenario  # noqa: E402
from oceantwin_core.vehicles import load_vehicle  # noqa: E402


@pytest.fixture(scope='module')
def world(tmp_path_factory):
    folder = tmp_path_factory.mktemp('world')
    return folder, write_world('narrow_channel', folder)


def test_world_has_all_vehicles(world):
    folder, path = world
    root = ET.parse(path).getroot()
    names = [m.get('name') for m in root.iter('model')]
    assert {'sea', 'structures', 'cargo', 'supply', 'otter', 'rov', 'chase'} <= set(names)
    ships = [s.findtext('name') for s in root.iter('ship') if len(s)]  # a deck has an entry <ship> with a name only
    assert ships == ['cargo', 'supply', 'otter']
    assert {b.findtext('name') for b in root.iter('body')} == {'cargo', 'supply', 'otter', 'rov'}
    for texture in root.iter('texture'):
        assert (folder / texture.findtext('file').rsplit('/', 1)[-1]).is_file()


def test_array_sizes_in_the_shaders_are_plain_numbers(world):
    """OGRE reads '8 * SHIPS' as 8. With more than one ship the values then overwrite other memory."""
    folder, _ = world
    size = {}
    for name in ('sea.vert.glsl', 'sea.frag.glsl', 'spray.vert.glsl', 'spray.frag.glsl', 'seabed.frag.glsl', 'solid.frag.glsl', 'water.frag.glsl'):
        for array, n in re.findall(r'uniform \w+ [^;]*?(\w+)\[([^\]]*)\]', (folder / name).read_text(encoding='utf-8')):
            assert n.isdigit(), f'{array}[{n}] in {name}'
            size[array] = int(n)
        for line in re.findall(r'uniform vec4 ([^;]*);', (folder / name).read_text(encoding='utf-8')):
            assert '*' not in line
    assert size['uShip'] == 8 * 3 and size['uTrack'] == 60 * 3 and size['uSplash'] == 8 * 3
    assert f'const int CLOUDS = {CLOUDS};' in (folder / 'spray.vert.glsl').read_text(encoding='utf-8')


def test_names_that_are_already_in_use(tmp_path):
    scene = {'name': 's', 'vehicles': [{'name': 'sea', 'model': 'otter', 'start': [0, 0, 0], 'heading': 0, 'mission': {'type': 'hold'}}]}
    with pytest.raises(ValueError, match='Rename: sea'):
        write_world(scene, tmp_path)


def test_loose_objects_and_the_gripper_are_in_the_world(tmp_path):
    root = ET.parse(write_world('rov_gripper', tmp_path)).getroot()
    models = {m.get('name'): m for m in root.iter('model')}
    lying = models['instrument'].find('link/visual')
    assert float(lying.findtext('geometry/cylinder/length')) == 0.28 and float(lying.findtext('pose').split()[4]) == pytest.approx(1.5708, abs=1e-4)
    assert [float(x) for x in models['instrument'].findtext('pose').split()[:3]] == pytest.approx([1.5, 3.0, -9.0 + 0.025])  # east, north, up
    assert models['buoy'].find('link/visual/geometry/sphere') is not None and models['weight'].find('link/visual/geometry/box') is not None
    assert {'gripper_tube', 'gripper_jaw_0', 'gripper_jaw_1'} <= {v.get('name') for v in models['rov'].iter('visual')}


def test_every_link_of_a_snake_robot_has_its_own_shape(tmp_path):
    path = write_world('snake_robot', tmp_path)
    text = path.read_text(encoding='utf-8')
    v = load_vehicle('eelume')
    for i, length in enumerate(v.length):
        file = tmp_path / f'robot_link_{i + 1}.glb'
        assert file.resolve().as_posix() in text
        data = file.read_bytes()
        assert data[:4] == b'glTF' and struct.unpack('<I', data[8:12])[0] == len(data)
        j = json.loads(data[20:20 + struct.unpack('<I', data[12:16])[0]])
        low, high = [], []
        for node in j['nodes'][1:]:
            for q in j['meshes'][node['mesh']]['primitives']:
                a = j['accessors'][q['attributes']['POSITION']]
                low.append(np.add(a['min'], node['translation']))
                high.append(np.add(a['max'], node['translation']))
        low, high = np.min(low, 0), np.max(high, 0)
        # along the link: the pieces lie around its middle and reach over its ends by less than one diameter of the body
        assert abs(low[0] + 0.5 * length) < 2 * v.radius and abs(high[0] - 0.5 * length) < 2 * v.radius
        assert np.abs([*low[1:], *high[1:]]).max() < 0.3


def test_a_floating_wind_turbine_has_its_blades_and_lines(tmp_path):
    root = ET.parse(write_world('turbine_inspection', tmp_path)).getroot()
    models = {m.get('name'): m for m in root.iter('model')}
    assert {'turbine', 'turbine_nacelle', 'turbine_blade_1', 'turbine_blade_2', 'turbine_blade_3', 'usv'} <= set(models)
    agent = build_scenario(load_scenario('turbine_inspection'))[1]['turbine']
    assert {n for n in models if n.startswith('turbine_line_')} == {n.replace('line', 'turbine_line', 1) for n, _, _ in rig.moving(agent.sim) if n.startswith('line')}
    assert [s.findtext('name') for s in root.iter('ship') if len(s)] == ['usv']  # only the boat makes waves of its own
    east, north, up = map(float, models['turbine_nacelle'].findtext('pose').split()[:3])
    assert 85.0 < up < 95.0 and np.hypot(east, north) < 20.0
    for name in ('frame', 'nacelle', 'blade'):
        assert (tmp_path / f'turbine_{name}.glb').read_bytes()[:4] == b'glTF'



def test_first_place_of_the_camera(tmp_path):
    """The entry camera of view: Gazebo gets the same distance, height, angle and field of view as the viewer."""
    cfg = {'name': 'c', 'duration': 5, 'ocean': {'seabed_depth': 30}, 'vehicles': [{'name': 'boat', 'model': 'otter'}],
           'view': {'camera': {'distance': 9.0, 'height': 1.5, 'angle': 82, 'fov': 60}}}
    root = ET.parse(write_world(cfg, tmp_path)).getroot()
    chase = next(root.iter('chase'))
    assert [float(chase.findtext(n)) for n in ('distance', 'height', 'angle')] == [9.0, 1.5, 82.0]
    model = next(m for m in root.iter('model') if m.get('name') == 'chase')
    width = float(next(model.iter('horizontal_fov')).text)
    assert np.degrees(2 * np.arctan(np.tan(width / 2) * 9 / 16)) == pytest.approx(60.0, abs=0.05)
    (tmp_path / 'wrong.yaml').write_text('view: {camera: {far: 3}}\nvehicles: [{name: a, model: otter}]\n', encoding='utf-8')
    with pytest.raises(ValueError, match='far'):
        load_scenario(str(tmp_path / 'wrong.yaml'))
