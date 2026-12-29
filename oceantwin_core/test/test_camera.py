"""The place, the lens and the true boxes of the cameras."""
import numpy as np
import pytest

from oceantwin_core.camera import Camera
from oceantwin_core.frames import rotation_from_euler
from oceantwin_core.scenario import build_scenario
from oceantwin_core.vehicles import load_vehicle


def scene(sensors=None, structures=(), more=()):
    cfg = {'duration': 1, 'ocean': {'seabed_depth': 20}, 'world': {'structures': list(structures)},
           'vehicles': [{'name': 'boat', 'model': 'otter', 'start': [0, 0, 0], 'heading': 0, 'sensors': sensors or {}}, *more]}
    return build_scenario(cfg)[1]


def test_projection():
    """A point ahead is in the middle, one to starboard on the right, one below in the lower half, with the angle of the lens."""
    c = Camera('camera', {'width': 800, 'height': 600, 'fov': 90, 'tilt': 0, 'position': [0, 0, 0]}, load_vehicle('otter'))
    xy, z = c.project([[10, 0, 0], [10, 10, 0], [10, 0, 5], [-10, 0, 0]], np.zeros(3), np.eye(3))
    assert np.allclose(xy[:3], [[400, 300], [800, 300], [400, 500]]) and np.allclose(z[:3], 10) and np.isnan(z[3])
    # The same with the camera matrix, as OpenCV does it
    p = c.matrix @ [10, 5, 10]
    assert np.allclose(p[:2] / p[2], [800, 500])
    # A boat that turns to starboard sees the point move to the left
    xy, _ = c.project([[10, 0, 0]], np.zeros(3), rotation_from_euler(0, 0, np.radians(20)))
    assert np.isclose(xy[0, 0], 400 - 400 * np.tan(np.radians(20)))


def test_pan_and_tilt():
    v = load_vehicle('bluerov2_heavy')
    down = Camera('camera_down', {'tilt': 90, 'position': [0, 0, 0]}, v)
    assert np.allclose(down.R[:, 2], [0, 0, 1]) and np.allclose(down.R[:, 1], [-1, 0, 0])  # the top of the picture is ahead
    side = Camera('camera_side', {'pan': 90, 'tilt': 0}, v)
    assert np.allclose(side.R[:, 2], [0, 1, 0]) and np.allclose(side.R[:, 1], [0, 0, 1])
    for c in (down, side):
        assert np.allclose(c.R.T @ c.R, np.eye(3)) and np.isclose(np.linalg.det(c.R), 1)


def test_scenario_entries():
    assert list(scene()['boat'].cameras) == ['camera']
    assert scene({'camera': False})['boat'].cameras == {}
    boat = scene({'camera': {'fov': 60}, 'camera_down': {'tilt': 90}})['boat']
    assert set(boat.cameras) == {'camera', 'camera_down'} and np.isclose(boat.cameras['camera'].fov, np.radians(60))
    with pytest.raises(ValueError, match='zoom'):
        scene({'camera': {'zoom': 2}})
    with pytest.raises(ValueError, match='fov'):
        scene({'camera': {'fov': 0}})


def test_boxes():
    """The box of a buoy has its true size, and things behind the camera or behind a wall are not in the list."""
    buoy = {'type': 'buoy', 'at': [40, 10], 'mark': 'port'}
    level = {'camera': {'tilt': 0}}
    agents = scene(level, [buoy, {'type': 'buoy', 'at': [-40, 0], 'mark': 'starboard'}])
    boat = agents['boat']
    found = boat.cameras['camera'].boxes(boat.sim)
    assert [b['label'] for b in found] == ['buoy_port']
    c, (left, top, right, bottom) = boat.cameras['camera'], found[0]['box']
    ahead = 40 - c.position[0]
    assert np.isclose(0.5 * (left + right), 0.5 * c.width + c.focal * 10 / ahead, atol=2)
    assert np.isclose(bottom - top, c.focal * 4.35 / ahead, rtol=0.05)
    assert np.isclose(found[0]['point'][2], ahead) and np.isclose(found[0]['point'][0], 10)
    # A tank between the boat and the buoy hides it
    tank = {'type': 'tanks', 'at': [22, 5], 'along': 1, 'across': 1, 'radius': 5, 'height': 12}
    for structures, seen in (([buoy], 1), ([buoy, tank], 0), ([buoy, {**tank, 'at': [22, -12]}], 1)):
        boat = scene(level, structures)['boat']
        assert sum(b['label'] == 'buoy_port' for b in boat.cameras['camera'].boxes(boat.sim)) == seen


def test_other_vehicles():
    agents = scene({'camera': {'tilt': 0}}, more=[{'name': 'ship', 'model': 'supply_vessel', 'start': [150, 20, 0], 'heading': 90}])
    boat = agents['boat']
    found = boat.cameras['camera'].boxes(boat.sim, [('ship', agents['ship'].sim)])
    assert found[0]['id'] == 'ship' and found[0]['label'] == 'supply_vessel'
    left, top, right, bottom = found[0]['box']
    L = agents['ship'].sim.vehicle.size[0]
    c = boat.cameras['camera']
    assert np.isclose(right - left, c.focal * L / (150 - c.position[0]), rtol=0.12)
    assert bottom > 0.5 * c.height > top  # the horizon crosses the hull


def test_floating_wind_turbine():
    """The box goes from the water to the highest blade tip and is as wide as the rotor or the columns. A camera below the water sees the columns only."""
    from oceantwin_core.floating import Floater
    from oceantwin_core.ocean import Ocean
    from oceantwin_core.simulator import Simulator
    from oceantwin_core.vehicles import load_config
    turbine = Simulator(Floater(load_config('oc4_semi')), Ocean(seabed_depth=200.0), 0.05, position=(500.0, 0.0, 0.0))
    sim = Simulator(load_vehicle('survey_usv'), turbine.ocean, 0.02)
    c = Camera('camera', {'width': 1000, 'height': 1000, 'fov': 60, 'tilt': -6, 'position': [0, 0, -2]}, sim.vehicle)
    box, = c.boxes(sim, [('turbine', turbine)])
    boxes, tubes = turbine.vehicle.shape()
    tips = np.array([m + (np.array([x, y, z]) * h) @ np.asarray(A).T for m, h, A in boxes for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) + turbine.position
    xy, _ = c.project(tips[tips[:, 2] < 0.0], sim.position, sim.R)
    assert box['box'][1] == pytest.approx(xy[:, 1].min(), abs=1.0)
    assert -tips[:, 2].min() > 110.0 and box['label'] == 'oc4_semi'
    water, _ = c.project([[500.0 - 38.0, 0.0, 0.0]], sim.position, sim.R)
    assert box['box'][3] == pytest.approx(water[0, 1], abs=2.0)
    low = Camera('camera', {'width': 1000, 'height': 1000, 'fov': 60, 'tilt': 0, 'position': [0, 0, 5]}, sim.vehicle)
    box, = low.boxes(sim, [('turbine', turbine)])
    xy, _ = low.project([[500.0 - 38.0, 0.0, 0.0], [500.0 - 38.0, 0.0, 20.0]], sim.position, sim.R)
    assert (box['box'][1], box['box'][3]) == pytest.approx((xy[0, 1], xy[1, 1]), abs=2.0)
