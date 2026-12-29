"""Scenarios: a YAML file describes the sea, the coast, the vehicles, swarms, missions and faults."""
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import yaml

from . import echo
from .agent import Agent
from .colregs import judge
from .contact import Contact, between
from .encounters import encounter, number
from .entries import check, number as as_number
from .frames import rotation_from_euler
from .gripper import LooseObjects
from .guidance import distance_to_path
from .ice import Ice
from .instruments import DEFAULTS as INSTRUMENTS
from .ocean import Ocean
from .own import resolve
from .places import at_place
from .swarm import Swarm
from .team import Team
from .vehicles import beside
from .world import World

SCENARIO_DIR = Path(__file__).parent / 'scenarios'
LINES_EVERY = 10  # the shape of the mooring lines is kept in every tenth sample


ENTRIES = ('name', 'description', 'duration', 'seed', 'dt', 'place', 'time', 'ocean', 'world', 'contact', 'objects', 'vehicles', 'swarms', 'teams', 'view')


def available_scenarios():
    return sorted(p.stem for p in SCENARIO_DIR.glob('*.yaml'))


def load_scenario(name):
    """Read a built-in scenario or a YAML file."""
    if number(name):
        return encounter(number(name))
    path = Path(name)
    if path.suffix not in ('.yaml', '.yml'):
        path = SCENARIO_DIR / f'{name}.yaml'
    if not path.is_file():
        raise FileNotFoundError(f'no scenario file {path}. Built-in scenarios: {available_scenarios()}')
    with open(path, encoding='utf-8') as f:
        try:
            cfg = yaml.safe_load(f)
        except yaml.YAMLError as e:
            raise ValueError(f'{path.name} is no correct YAML text: {" ".join(str(e).split())}') from None
    check(cfg, ENTRIES, 'the scenario')
    for name in ('ocean', 'world'):
        if cfg.get(name) is not None:
            check(cfg[name], cfg[name] if isinstance(cfg[name], dict) else ('name',), name)
    if cfg.get('view') is not None:
        check(cfg['view'], ('focus', 'sun', 'sun_from', 'moon', 'clouds', 'white_balance', 'camera'), 'view')
        if cfg['view'].get('camera') is not None:
            check(cfg['view']['camera'], ('distance', 'height', 'angle', 'fov'), 'camera')
    ocean = cfg.get('ocean') or {}
    if 'ndbc_file' in ocean and not Path(ocean['ndbc_file']).is_absolute():
        ocean['ndbc_file'] = str(path.parent / ocean['ndbc_file'])
    terrain = (cfg.get('world') or {}).get('terrain') or {}
    if 'file' in terrain and not Path(terrain['file']).is_absolute():
        terrain['file'] = str(path.parent / terrain['file'])
    for entry in [*(cfg.get('vehicles') or ()), *(cfg.get('swarms') or ())]:
        own = path.parent / str(entry.get('model', ''))
        if own.suffix in ('.yaml', '.yml') and own.is_file():
            entry['model'] = own.as_posix()
        for part, key in (('mooring', 'file'), ('turbine', 'model')):
            if isinstance(entry.get(part), dict):
                entry[part] = beside(entry[part], key, path.parent)
    resolve(cfg, path.parent)
    return cfg


class Result:
    """Time histories and metrics of one run.

    vehicles maps each name to a dictionary of arrays: time, position, euler, nu, command,
    estimate, reference, and with a twin loss, loss_sigma and current.
    """

    def __init__(self, cfg, agents, logs, world=None, swarms=(), scans=None, own=None, plans=None, instruments=None):
        self.cfg, self.name = cfg, cfg.get('name', 'scenario')
        self.agents, self.world, self.scans = agents, world, scans or {}
        self.swarms, self.teams = ([s for s in swarms if isinstance(s, Team) == team] for team in (False, True))
        self.plans = {n: p for n, p in (plans or {}).items() if p}  # vehicle: (time, plans of its planner), see _record_plans
        self.own = own or {}  # (vehicle, sensor): measurements of the sensors that the user wrote
        self.instruments = instruments or {}  # (vehicle, sensor): measurements of the sensors in instruments.py
        self.vehicles = {n: {k: np.array(v) for k, v in log.items()} for n, log in logs.items()}
        loose = next((a.objects for a in agents.values() if a.objects), None)
        self.objects = loose.history if loose else {}
        self.metrics = {n: self._metrics(agents[n], self.vehicles[n]) for n in agents}
        self.min_separation = self._separation()
        ruled = any(a.avoid is not None for a in agents.values())
        self.encounters = judge(self) if ruled else []  # who met whom, and which rules of the road were broken
        self.swarm_metrics = {s.name: s.metrics(self.vehicles) for s in self.swarms}

    @staticmethod
    def _metrics(agent, d):
        def rms(x):
            return float(np.sqrt(np.mean(np.square(x))))
        m = {'finish_time_s': agent.finish_time}
        # Judge the path only while the vehicle is on it. After that it holds or loiters.
        end = agent.finish_time if agent.finish_time is not None else np.inf
        on = d['time'] <= end
        if agent.path is not None and agent.carry is None and agent.task is None and agent.kind != 'platform':
            e = distance_to_path(agent.path, d['position'][on], 3 if agent.kind in ('rov', 'snake', 'drone') else 2)
            m['path_error_rms_m'], m['path_error_max_m'] = rms(e), float(e.max())
        if agent.kind == 'platform':
            m.update(Result._platform(agent, d))
        if d.get('mooring') is not None:
            m.update(Result._lines(agent.sim.mooring, d['mooring'][:, :, 0]))
        if agent.kind in ('auv', 'plane'):
            m['depth_error_rms_m' if agent.kind == 'auv' else 'height_error_rms_m'] = rms(d['position'][on, 2] - d['reference'][on, 2])
        if agent.navigation is not None:
            e = np.linalg.norm((d['estimate'] - d['position'])[:, :2], axis=1)
            m['navigation_error_rms_m'], m['navigation_error_max_m'] = rms(e), float(e.max())
        world = agent.sim.ocean.world
        if world is not None and not world.empty and agent.kind != 'platform':
            m.update(Result._contact(agent, d, world))
        if d.get('near') is not None and agent.sim.vehicle.on_surface:
            squat, clearance, side, slam = d['near'].T
            if np.isfinite(clearance).any() and squat.max() > 0.001:
                m['squat_max_m'], m['clearance_min_m'] = float(squat.max()), float(clearance.min())
            if np.abs(side).max() > 0.001 * agent.sim.vehicle.mass:
                m['suction_max_kN'] = float(np.abs(side).max() / 1e3)
            if slam.max() > 0.0:
                m['slam_max_kN'] = float(slam.max() / 1e3)
        if d.get('deck') is not None and d['deck'].max() > 0.0:
            m['water_on_deck_max_kg'] = float(d['deck'].max())
        if d.get('icing') is not None and d['icing'].max() > 0.0:
            ice = agent.sim.icing
            m['spray_ice_kg'], m['metacentric_height_with_ice_m'] = float(ice.mass), float(ice.gm)
            if not ice.fixed:
                m['spray_ice_cm'] = float(ice.thickness)
        if d.get('tether') is not None:
            m['tether_tension_max_n'] = float(d['tether'][:, 1].max())
            if agent.tether.broken is not None:
                m['tether_broken_at_s'] = float(agent.tether.broken)
        if agent.sim.capsized is not None:
            m['down_at_s' if agent.sim.vehicle.airborne else 'capsized_at_s'] = float(agent.sim.capsized)
        if agent.sim.contact is not None and agent.sim.contact.log:
            m['contacts'] = [{'with': c['with'], 'start_s': float(c['start']), 'duration_s': float(c['end'] - c['start']), 'speed_m_s': c['speed'],
                              'impulse_ns': c['impulse'], 'energy_j': c['energy']} for c in agent.sim.contact.log]
        if agent.gripper is not None:
            m['objects_lost'] = [{'object': n, 'time_s': float(t)} for t, n in agent.gripper.lost]
        if agent.carry is not None:
            m['carried'] = agent.carry.finished
            m['put_down_error_m'] = float(np.linalg.norm(agent.carry.object.position - agent.carry.target))
        if agent.task is not None:
            m.update(agent.task.metrics())
        ice = getattr(agent.sim, 'ice', None)
        if ice is not None:
            m.update(ice_resistance_mean_kN=float(-1e-3 * ice.sum / max(ice.inside, 1e-9)), ice_broken_m2=ice.broken, ice_stopped_s=ice.held)
            if ice.single is not None:
                m['ice_contact_s'] = ice.single.contacts
        if agent.kind == 'rov' and agent.sim.vehicle.curve.power.any():  # the thrusters have a table with their power
            m['energy_wh'] = agent.energy / 3600.0
        if agent.sensors.supply is not None:
            m['battery_left_percent'] = 100.0 * max(agent.sensors.supply.charge, 0.0)
            if agent.sensors.empty_at is not None:
                m['battery_empty_at_s'] = agent.sensors.empty_at
        if agent.twin is not None:
            names = agent.sim.vehicle.command_names
            m['detected_faults'] = {names[i]: t for i, t in agent.detected.items()}
            m['estimated_current_m_s'] = [float(x) for x in d['current'][-1]]
        return m

    @staticmethod
    def _platform(agent, d):
        """How far a platform moves and leans, and what its turbine gives. The offset is the one from the place that the lines are set for."""
        p, e = d['position'], d['euler']
        far, lean = np.linalg.norm((p - agent.start)[:, :2], axis=1), np.degrees(np.arccos(np.clip(np.cos(e[:, 0]) * np.cos(e[:, 1]), -1.0, 1.0)))
        m = {'offset_mean_m': float(far.mean()), 'offset_max_m': float(far.max()), 'heave_range_m': float(np.ptp(p[:, 2])),
             'lean_mean_deg': float(lean.mean()), 'lean_max_deg': float(lean.max())}
        if d.get('turbine') is not None:
            m['power_mean_MW'], m['thrust_max_kN'] = float(d['turbine'][:, 3].mean() / 1e6), float(np.abs(d['turbine'][:, 4]).max() / 1e3)
        return m

    @staticmethod
    def _lines(mooring, tension):
        """The largest tension of the lines at the vehicle, the strength over it, and the lines that broke."""
        m = {'line_tension_max_kN': float(tension.max() / 1e3), 'line_with_largest_tension': int(tension.max(0).argmax()) + 1}
        strength = [q.strength for q in mooring.lines]
        if all(s is not None for s in strength) and tension.max() > 0.0:
            m['line_safety_factor'] = float((np.array(strength) / np.maximum(tension.max(0), 1e-9)).min())
        broken = [{'line': k + 1, 'time_s': float(q.broken)} for k, q in enumerate(mooring.lines) if q.broken is not None]
        return {**m, 'lines_broken': broken} if broken else m

    @staticmethod
    def _contact(agent, d, world):
        """Smallest distance to a structure and smallest water depth under the keel, every 0.5 s."""
        L, B, H = agent.sim.vehicle.size
        p, yaw, pitch = d['position'][::5], d['euler'][::5, 2], d['euler'][::5, 1]
        ahead = np.column_stack([np.cos(yaw) * np.cos(pitch), np.sin(yaw) * np.cos(pitch), -np.sin(pitch)])
        reach = max(0.0, 0.5 * (L - B))
        points = np.vstack([p + f * reach * ahead for f in np.linspace(-1, 1, 3 if L < 10 else 9)])
        out = {}
        if world.structures:
            gap = np.concatenate([world.clearance(q) for q in np.array_split(points, max(1, len(points) // 500))])
            out['structure_distance_min_m'] = float(gap.min() - 0.5 * B)
        if world.terrain is not None:
            draft = getattr(agent.sim.vehicle, 'draft', 0.5 * H)
            out['under_keel_min_m'] = float((-world.height(points[:, 0], points[:, 1]) - points[:, 2]).min() - draft)
        return out

    def _separation(self):
        names, best = list(self.vehicles), None
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                d = np.linalg.norm(self.vehicles[a]['position'] - self.vehicles[b]['position'], axis=1)
                k = int(np.argmin(d))
                if best is None or d[k] < best['distance_m']:
                    best = {'vehicles': [a, b], 'distance_m': float(d[k]), 'time_s': float(self.vehicles[a]['time'][k])}
        return best

    def summary(self):
        out = {'scenario': self.name, 'vehicles': self.metrics, 'min_separation': self.min_separation}
        if all(a.sim.contact is None for a in self.agents.values()):
            out['contact'] = False
        if self.encounters:
            out['encounters'] = self.encounters
        if self.teams:
            out['teams'] = {t.name: t.metrics() for t in self.teams}
        return {**out, 'swarms': self.swarm_metrics} if self.swarms else out

    def save(self, folder):
        """Write one CSV file for each vehicle and metrics.json."""
        folder = Path(folder)
        folder.mkdir(parents=True, exist_ok=True)
        axes = {'position': ['north', 'east', 'down'], 'euler': ['roll', 'pitch', 'yaw'],
                'nu': ['u', 'v', 'w', 'p', 'q', 'r'], 'estimate': ['north_est', 'east_est', 'down_est'],
                'near': ['squat_m', 'clearance_m', 'suction_n', 'slam_n'], 'deck': ['water_on_deck_kg'],
                'icing': ['spray_ice_kg', 'spray_ice_cm'],
                'tether': ['tether_tension_n', 'tether_tension_max_n'], 'gripper': ['jaws_m', 'jaws_load_n'],
                'ice': ['ice_resistance_n', 'ice_side_force_n', 'ice_broken_m2'],
                'turbine': ['rotor_angle_rad', 'rotor_speed_rad_s', 'blade_pitch_rad', 'electric_power_w', 'rotor_thrust_n', 'nacelle_yaw_rad']}
        for name, d in self.vehicles.items():
            axes['joints'] = [f'joint_{i + 1}_rad' for i in range(self.agents[name].sim.vehicle.joints)]
            head, columns = ['time'], [d['time'][:, None]]
            if d.get('mooring') is not None:
                axes['mooring'] = [f'line_{k + 1}_tension_{at}_n' for k in range(d['mooring'].shape[1]) for at in ('vehicle', 'anchor')]
            for key in ('position', 'euler', 'nu', 'estimate', 'command',
                        *(k for k in ('near', 'deck', 'tether', 'gripper', 'joints', 'ice', 'icing', 'mooring', 'turbine') if d.get(k) is not None)):
                head += axes.get(key) or list(self.agents[name].sim.vehicle.command_names)
                columns.append(d[key].reshape(len(d['time']), -1))
            np.savetxt(folder / f'{name}.csv', np.hstack(columns), delimiter=',', header=','.join(head),
                       comments='', fmt='%.6g')
        for name in self.objects:
            if name != 'time':
                np.savetxt(folder / f'object_{name}.csv', np.column_stack([self.objects['time'], self.objects[name]]), delimiter=',',
                           header='time,north,east,down,roll,pitch,heading,held', comments='', fmt='%.6g')
        for (name, sensor), log in self.instruments.items():
            if log:
                way = np.linalg.norm(np.diff(self.vehicles[name]['position'], axis=0), axis=1).sum()
                self._save_instrument(folder, name, sensor, log, way / len(log))
        (folder / 'metrics.json').write_text(json.dumps(self.summary(), indent=2), encoding='utf-8')


    @staticmethod
    def _save_instrument(folder, name, sensor, log, advance):
        """One table for each instrument, and pictures for the sonars."""
        if sensor in ('sidescan', 'imaging_sonar'):
            np.savez_compressed(folder / f'{name}_{sensor}.npz', **{k: np.array([m[k] for m in log]) for k in log[0] if k not in ('ranges', 'angles')},
                                **{k: log[0][k] for k in ('ranges', 'angles') if k in log[0]})
            image = echo.waterfall(log, advance=advance) if sensor == 'sidescan' else echo.as_fan(log[-1])
            echo.write_png(folder / f'{name}_{sensor}.png', echo.copper(image))
            return
        with open(folder / f'{name}_{sensor}.csv', 'w', encoding='utf-8') as f:
            keys, wide = [k for k in log[0] if k != 'time'], {'adcp': 'distance', 'hydrophone': 'frequency', 'lbl': 'numbers'}.get(sensor)
            if wide:  # one line for each cell, band or transponder
                names = {'velocity': ['forward', 'starboard', 'down'], 'places': ['north', 'east', 'down']}
                f.write(','.join(['time'] + [c for k in keys if np.ndim(log[0][k]) for c in names.get(k, [k])]) + '\n')
                for m in log:
                    rows = np.column_stack([np.asarray(m[k], float) for k in keys if np.ndim(m[k])])
                    np.savetxt(f, np.column_stack([np.full(len(rows), m['time']), rows]), delimiter=',', fmt='%.6g')
            else:
                f.write(','.join(['time'] + [k if np.ndim(log[0][k]) == 0 else f'{k}_{a}' for k in keys for a in ('xyz' if np.ndim(log[0][k]) else 'x')]) + '\n')
                np.savetxt(f, [np.concatenate([[m['time']], *(np.ravel(m[k]) for k in keys)]) for m in log], delimiter=',', fmt='%.8g')


def build_scenario(cfg, seed=None):
    """World, vehicles, and swarms and teams of a scenario, ready to run. Call step(time, step) of every swarm and team before the vehicles."""
    cfg = at_place(cfg)
    check(cfg, ENTRIES, 'the scenario')
    for name in ('vehicles', 'swarms'):
        if not isinstance(cfg.get(name) or [], (list, tuple)):
            raise ValueError(f'{name} must be a list. Every {name[:-1]} begins with a dash: - name: ...')
    dt = cfg.get('dt', 0.02)
    seed = cfg.get('seed', 0) if seed is None else seed
    ocean = dict(cfg.get('ocean') or {})
    if ocean.get('ice'):
        ocean['ice'] = Ice.from_config(ocean['ice'], ocean.get('rho', 1025.0))  # one ice for all vehicles
    world = World.from_config(cfg.get('world'), ocean.get('seabed_depth'), seed)
    # The same seed for the sea gives every vehicle the same waves, current and wind.
    objects = None
    if cfg.get('objects'):
        sea = Ocean.from_config(ocean, seed)
        sea.enter(world)
        objects = LooseObjects(cfg['objects'], sea, dt)
    created = []
    for i, v in enumerate(cfg.get('vehicles') or ()):
        carrier = next((a for a in created if a.name == v.get('deck')), None) if isinstance(v, dict) and v.get('deck') is not None else None
        created.append(Agent(v, ocean, [seed, i] if i else seed, dt, world, sea_seed=seed, objects=objects, carrier=carrier))
    swarms = []
    for s in cfg.get('swarms') or ():
        swarms.append(Swarm(s, ocean, seed, dt, world, first=len(created)))
        created += swarms[-1].agents
    agents = {}
    for agent in created:
        if agent.name in agents:
            raise ValueError(f"two vehicles have the name '{agent.name}'")
        agents[agent.name] = agent
        agent.finish_time, agent.energy, agent.detected = None, 0.0, {}
        agent.sim.contact = Contact.from_config(cfg.get('contact'), agent.sim.vehicle, world)
        if agent.sim.contact is not None:
            agent.sim.contact.fixed = agent.moved
    decks = [a.pad for a in created if a.pad is not None]
    for agent in created:
        if agent.kind == 'drone':
            agent.sim.pads = decks
        home = getattr(agent.task, 'home', None)
        if home is not None:
            if home not in agents or agents[home].pad is None:
                raise ValueError(f"{agent.name}: the home '{home}' must be a boat with a pad")
            agent.carrier = agents[home]
        if agent.tether is not None:
            to = agent.tether.cfg['to']
            if isinstance(to, str) and (to not in agents or agents[to] is agent):
                raise ValueError(f"the tether of {agent.name} goes to '{to}', but there is no other vehicle with this name")
            agent.tether.join(agent.sim, agents[to].sim if isinstance(to, str) else None)
    for agent in created:
        if hasattr(agent.task, 'join'):
            agent.task.join(agents)
    teams = [Team(t, agents, [seed, 70 + i]) for i, t in enumerate(cfg.get('teams') or ())]
    for agent in created:
        needed = getattr(agent.task, 'of', None) or getattr(agent.task, 'home', None)
        if needed is not None and (agent.team is None or needed not in agent.team.names):
            raise ValueError(f"{agent.name} and '{needed}' must be members of one team, see the entry teams")
    return world, agents, swarms + teams


def start_logs(agents):
    """Empty time histories for every vehicle, see write_logs."""
    logs = {n: {k: [] for k in ('time', 'position', 'euler', 'nu', 'command', 'estimate', 'reference')} for n in agents}
    for n, a in agents.items():
        if a.twin is not None:
            logs[n].update(loss=[], loss_sigma=[], current=[])
        if a.sim.ocean.neighbors is not None:
            logs[n].update(near=[])
        if a.sim.deck.wells:
            logs[n].update(deck=[])
        if a.tether is not None:
            logs[n].update(tether=[], tether_points=[])
        if a.gripper is not None:
            logs[n].update(gripper=[])
        if a.sim.vehicle.joints:
            logs[n].update(joints=[])
        if getattr(a.sim, 'ice', None) is not None:
            logs[n].update(ice=[])
        if getattr(a.sim, 'icing', None) is not None:
            logs[n].update(icing=[])
        if a.sim.mooring is not None:
            logs[n].update(mooring=[], mooring_points=[])
        if getattr(a.sim.vehicle, 'turbine', None) is not None:
            logs[n].update(turbine=[])
    return logs


def run_scenario(cfg, duration=None, seed=None, sample=0.1, progress=None):
    """Run a scenario given as a name, a file or a dictionary."""
    if not isinstance(cfg, dict):
        cfg = load_scenario(cfg)
    if not cfg.get('vehicles') and not cfg.get('swarms'):
        raise ValueError('the scenario needs vehicles or swarms')
    if not duration and not cfg.get('duration'):
        raise ValueError('the scenario needs a duration in s')
    world, agents, swarms = build_scenario(cfg, seed)
    dt, scans, own, instruments = cfg.get('dt', 0.02), {}, {}, {}
    plans = {n: [] for n, a in agents.items() if a.planner is not None}
    logs = start_logs(agents)
    for n, a in agents.items():
        scans.update({(n, s): [] for s in a.sensors.rays if s != 'altimeter'})
        own.update({(n, s): [] for s in a.sensors.own})
        instruments.update({(n, s): [] for s in a.sensors.settings if s in INSTRUMENTS})
    steps, every = round(as_number(duration or cfg['duration'], 'duration', 'the scenario') / dt), max(1, round(sample / dt))
    for k in range(steps + 1):
        for s in swarms:
            if k < steps:
                s.step(k * dt, k)
        for n, a in agents.items():
            if k % every == 0:
                write_logs(logs[n], a)
            if k == steps:
                continue
            a.step(agents)
            if n in plans:
                _record_plans(plans[n], a)
            for name in a.sensors.rays:
                if name in a.measurements and name != 'altimeter':
                    _record_scan(scans[n, name], a, a.measurements[name], name)
            for name in a.sensors.own:
                if name in a.measurements:
                    own[n, name].append(a.measurements[name])
            for name, value in a.measurements.items():
                if (n, name) in instruments:
                    instruments[n, name].append(value)
            a.energy += a.sim.vehicle.power * dt
            if a.finish_time is None and a.finished:
                a.finish_time = a.sim.t
            if a.twin is not None:
                for i in np.flatnonzero(a.twin.count >= a.twin.confirm_time):
                    a.detected.setdefault(int(i), a.sim.t)
        if k < steps:
            between([(n, a.sim) for n, a in agents.items()])
        if progress and k % (100 * every) == 0:
            progress(k / steps)
    return Result(cfg, agents, logs, world, swarms, scans, own, plans, instruments)


def _record_scan(log, a, scan, name, period=1.0, most=160):
    """Keep the echoes in NED at most once per second, for the viewer and for maps."""
    t = scan['time']
    if log and t - log[-1][0] < period - 1e-6 or not len(scan['points']):
        return
    p = scan['points'][::max(1, len(scan['points']) // most)]
    R = a.sim.R if name != 'radar' else rotation_from_euler(0.0, 0.0, a.sim.euler[2])
    log.append((t, a.sim.position + p @ R.T))


def _record_plans(log, a, period=0.5):
    """What a planner thought about, for the viewer: its plans as lines of points (north, east), the chosen one first."""
    way, ways, t = getattr(a.planner, 'way', None), getattr(a.planner, 'ways', None), a.sim.t
    if way is None or a.pilot.detour is None or log and t - log[-1][0] < period - 1e-6:
        return
    some = [np.asarray(way, float)[None, :, :2]] + ([] if ways is None else [np.asarray(ways, float)[::max(1, len(ways) // 20), :, :2]])
    log.append((t, np.concatenate(some)))


def write_logs(log, a):
    """Add the present state of a vehicle to its time history."""
    sim = a.sim
    log['time'].append(sim.t)
    log['position'].append(sim.position.copy())
    log['euler'].append(sim.euler)
    log['nu'].append(sim.nu.copy())
    log['command'].append(a.command.copy())
    log['estimate'].append(a.state.position.copy())
    log['reference'].append(a.pilot.status.reference.copy())
    if 'near' in log:
        near = sim.ocean.neighbors
        log['near'].append([max(near.squat), near.clearance, near.pull[1], near.hardest])
        near.hardest = 0.0
    if 'deck' in log:
        log['deck'].append([sim.deck.mass])
    if 'tether' in log:
        log['tether'].append([a.tether.tension[-1], a.tether.tension.max()])
        log['tether_points'].append(a.tether.positions.copy() if a.tether.broken is None else np.full_like(a.tether.positions, np.nan))
    if 'joints' in log:
        log['joints'].append(sim.vehicle.inner[:sim.vehicle.joints].copy())
    if 'gripper' in log:
        log['gripper'].append([a.gripper.width, a.gripper.load])
    if 'ice' in log:
        log['ice'].append([-sim.ice.mean[0], sim.ice.mean[1], sim.ice.broken])
    if 'mooring' in log:
        log['mooring'].append(sim.mooring.tension.copy())
        if len(log['time']) % LINES_EVERY == 1:
            log['mooring_points'].append(sim.mooring.points())
    if 'turbine' in log:
        q = sim.vehicle.turbine
        log['turbine'].append([q.angle, q.speed, q.pitch, q.power(), q.thrust, q.yaw])
    if 'icing' in log:
        log['icing'].append([sim.icing.mass, sim.icing.thickness])
    if a.twin is not None:
        d = a.twin.diagnosis
        log['loss'].append(d.actuator_loss)
        log['loss_sigma'].append(d.actuator_sigma)
        log['current'].append(d.current)


def _summary(args):
    name, seed = args
    return run_scenario(name, seed=seed).summary()


def run_many(names, seeds=(None,), workers=None):
    """Run several scenarios and seeds in parallel. Returns the list of summaries."""
    jobs = [(n, s) for n in names for s in seeds]
    with ProcessPoolExecutor(workers) as pool:
        return list(pool.map(_summary, jobs))
