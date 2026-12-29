"""Environments for reinforcement learning: the rules of Gymnasium, the same physics as run_scenario, goals, hits and distances."""
import warnings

import numpy as np
import pytest

gymnasium = pytest.importorskip('gymnasium')

from gymnasium.utils.env_checker import check_env  # noqa: E402

from oceantwin_core import learning  # noqa: E402
from oceantwin_core.learning import Hold, OceanEnv, Reach, command_range  # noqa: E402
from oceantwin_core.scenario import run_scenario  # noqa: E402
from oceantwin_core.vehicles import load_vehicle  # noqa: E402

MODELS = ('otter', 'bluerov2_heavy', 'remus100', 'survey_boat', 'supply_vessel', 'container_ship', 'artemis', 'rexrov2', 'x500', 'skywalker_x8', 'eelume')


@pytest.mark.parametrize('model', MODELS)
@pytest.mark.parametrize('action', ['actuators', 'velocity'])
def test_the_checker_of_gymnasium_has_no_complaint(model, action):
    with warnings.catch_warnings():
        warnings.simplefilter('error')
        check_env(Reach(model, action=action, duration=2.0), skip_render_check=True)


def test_names():
    for name, kind in (('oceantwin/Reach-v0', Reach), ('oceantwin/Hold-v0', Hold)):
        env = gymnasium.make(name, model='otter', duration=1.0)
        assert type(env.unwrapped) is kind
        env.reset(seed=1)
        assert sum(1 for _ in iter(lambda: env.step(env.action_space.sample())[3], True)) == 9  # the tenth step ends it
    learning.register()  # a second time does no harm


def test_the_same_seed_gives_the_same_episode():
    env, ends = Reach('otter'), []
    for seed in (5, 5, 6):
        first = env.reset(seed=seed)[0]
        for k in range(30):
            last = env.step(np.array([0.8, np.sin(0.3 * k)]))[0]
        ends.append(np.concatenate([first, last]))
    np.testing.assert_array_equal(ends[0], ends[1])
    assert np.abs(ends[0] - ends[2]).max() > 0.01
    env.reset(seed=5)
    a = env.reset()[0]
    assert np.abs(a - ends[0][:a.size]).max() > 0.01  # without a seed the next episode is another one


class ByAutopilot(Reach):
    def command(self, action):
        return None


def test_an_episode_is_the_run_of_the_scenario():
    """With the autopilot at the wheel both ways give the same numbers, bit by bit."""
    env = ByAutopilot('otter', duration=12.0, record=True, distance=(30.0, 30.0))
    env.reset(seed=3)
    seed = int(np.random.Generator(np.random.PCG64(3)).integers(2 ** 31 - 1))
    while not env.step(np.zeros(2))[3]:
        pass
    cfg = {**env.cfg_now, 'vehicles': [{**env.cfg_now['vehicles'][0], 'mission': {'type': 'go_to', 'point': env.goal.tolist()}}]}
    r = run_scenario(cfg, seed=seed)
    np.testing.assert_array_equal(env.result().vehicles['learner']['position'], r.vehicles['learner']['position'][:120])


@pytest.mark.parametrize('model', MODELS)
def test_commands(model):
    """1 and -1 are the limits: more has no effect. 0 is no thrust when a propeller can turn both ways.
    A thruster of the ROV pushes stronger forward than backward. Both directions get the smaller limit, so there more has an effect."""
    env, v = Reach(model), load_vehicle(model)
    low, high = command_range(v)
    n = low.size
    np.testing.assert_allclose(env.command(np.ones(n)), high)
    np.testing.assert_allclose(env.command(-np.ones(n)), low)
    assert np.all(env.command(np.zeros(n))[low < 0] == 0.0)

    def push(command):
        v = load_vehicle(model)
        v.set_command(command)
        for k in range(3000):
            v.actuate(k, 0.02)
        if v.kind == 'drone':
            return v.thrusts()
        if v.airborne or v.joints:
            return v.actuator
        return v.actuator_wrenches(np.array([1.0, 0, 0, 0, 0, 0]))
    turns = np.array(['angle' in name for name in v.command_names])  # an angle of more than a half turn is another direction
    if model != 'container_ship':  # its hull and rudder have one common formula
        best = push(high)
        np.testing.assert_allclose(push(np.where(turns, high, 1.3 * high)), best, rtol=0.35 if model == 'bluerov2_heavy' else 1e-6, atol=1e-9)
        assert np.abs(push(np.where(turns, high, 0.7 * high))).max() < 0.95 * np.abs(best).max()


def test_reward_of_the_way_to_the_goal():
    """Without a cost the rewards add up to the way that the boat came closer, over the way at its usual speed in one step."""
    env = Reach('otter', effort=0.0, distance=(30.0, 30.0))
    env.reset(seed=1)
    start, total = env.away, 0.0
    for _ in range(50):
        total += env.step(np.array([0.6, 0.5]))[1]
    np.testing.assert_allclose(total, (start - env.away) / (1.5 * 0.1), rtol=1e-9)


def test_goal_in_body_axes():
    env = Reach('bluerov2_heavy', distance=(20.0, 20.0))
    env.reset(seed=2)
    env.goal = env.agent.sim.position + env.agent.sim.R @ np.array([3.0, 4.0, 0.0])
    o = env._see()
    np.testing.assert_allclose(o[:3] * 20.0, [3.0, 4.0, 0.0], atol=1e-5)
    np.testing.assert_allclose(o[3:6], np.array([3.0, 4.0, 0.0]) / (5.0 + env.near), atol=1e-5)
    np.testing.assert_allclose(o[12:15], [0.0, 0.0, 1.0], atol=0.05)


WALL = {'name': 'wall', 'ocean': {'seabed_depth': 10}, 'world': {'structures': [{'type': 'quay', 'from': [8, -30], 'to': [8, 30], 'width': 10, 'land': 'left'}]},
        'vehicles': [{'name': 'boat', 'model': 'otter'}, {'name': 'other', 'model': 'otter', 'start': [0, 12, 0], 'heading': 90, 'mission': {'type': 'heading', 'heading': 90, 'speed': 1.0}}]}


def test_a_wall_is_seen_and_ends_the_episode():
    env = Reach(scenario=WALL, rays=8, reach=20.0, duration=30.0, distance=(4.0, 6.0))
    env.reset(seed=0)
    d = env.distances() * 20.0
    assert 7.0 < d[0] < 8.1 and d[4] == 20.0  # the wall ahead, nothing behind
    assert 10.0 < d[2] < 12.0  # the side of the other boat to starboard
    env.goal = np.array([100.0, 0.0, 0.0])
    before = env.agents['other'].sim.position.copy()
    for k in range(300):
        o, reward, terminated, truncated, info = env.step(np.ones(2))
        if terminated:
            break
    assert info['hit'] and terminated and not truncated and reward < -10.0 and k < 150
    assert env.agents['other'].sim.position[1] > before[1] + 1.0  # the others go their own way


def test_hold_and_own_task():
    env = Hold('bluerov2_heavy', distance=(0.0, 0.0), duration=5.0, effort=0.0)
    env.reset(seed=1)
    assert 0.9 < env.step(np.zeros(8))[1] <= 1.0

    class Still(OceanEnv):
        def setup(self, cfg):
            cfg['ocean'] = {'wind': {'speed': float(self.np_random.uniform(1.0, 9.0)), 'direction_from': 0}}

        def observe(self):
            return [self.agent.sim.nu, 0.5]

        def reward(self, action):
            return -abs(self.agent.sim.nu[0])

    env = Still({'vehicles': [{'model': 'otter'}]}, duration=1.0)
    winds = [env.reset(seed=s) and float(np.hypot(*env.agent.sim.ocean.wind.mean)) for s in (1, 2)]
    assert env.observation_space.shape == (7,) and abs(winds[0] - winds[1]) > 0.1
    with pytest.raises(ValueError, match='record'):
        env.result()


def test_film_of_an_episode(tmp_path):
    from oceantwin_core.view import export_html
    env = Reach('otter', record=True, duration=3.0)
    env.reset(seed=1)
    while not env.step(np.array([0.5, 0.5]))[3]:
        pass
    export_html(env.result(), tmp_path / 'episode.html')
    assert (tmp_path / 'episode.html').stat().st_size > 1e5


@pytest.mark.parametrize('wrong', [{'action': 'thrust'}, {'learner': 'nobody'}])
def test_wrong_settings(wrong):
    with pytest.raises(ValueError):
        Reach('otter', **wrong)


def test_distance_and_time_fit_the_turning_circle():
    """A REMUS turns with a radius of 27 m. The goal must be outside of this circle, and the time long enough to go around."""
    boat, auv = Reach('otter'), Reach('remus100')
    assert boat.distance == (10.0, 40.0) and boat.duration == 60.0 and boat.near == 2.0
    c = auv.agent.sim.vehicle.cfg['control']
    r = c['cruise_speed'] / c['max_yaw_rate']
    assert auv.distance == pytest.approx((2.0 * r, 4.0 * r)) and auv.near == c['acceptance_radius']
    assert auv.duration * c['cruise_speed'] > np.pi * r + 4.0 * r and auv.cfg_now['duration'] in (60.0, auv.duration)
    for seed in range(5):
        auv.reset(seed=seed)
        assert 2.0 * r <= np.hypot(*(auv.goal - auv.agent.sim.position)[:2]) <= 4.0 * r + 1e-9
    own = Reach('remus100', distance=(5.0, 6.0), tolerance=0.5, duration=7.0)
    assert (own.distance, own.near, own.duration) == ((5.0, 6.0), 0.5, 7.0)
