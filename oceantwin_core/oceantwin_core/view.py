"""The 3-D sea viewer: one HTML file that runs in every modern browser."""
import base64
import json
from pathlib import Path

import numpy as np

from .icing import SPRAY
from .lights import structure_lights

FOLDER = Path(__file__).parent / 'viewer'
KEEP = {'lidar': 45.0, 'sonar': 20.0}  # s, how long the points of an inspection stay in the picture
SCRIPTS = ('gl.js', 'sky.js', 'lights.js', 'sea.js', 'land.js', 'models.js', 'ice.js', 'offshore.js', 'viewer.js', 'chart.js', 'instruments.js')
EDITOR = (*SCRIPTS[:-1], 'edit.js')


def _round(x, digits):
    return np.round(np.asarray(x, float), digits).tolist()


def _short(x):
    """The same data with numbers of three decimals: millimeters are enough for a picture."""
    if isinstance(x, dict):
        return {k: _short(v) for k, v in x.items()}
    if isinstance(x, (list, tuple, np.ndarray)):
        return [_short(v) for v in x]
    return round(float(x), 3) if isinstance(x, (float, np.floating)) else x


def _packed(x, kind='<f4'):
    """An array as text. Much smaller than numbers in JSON."""
    x = np.asarray(x)
    return {'data': base64.b64encode(np.ascontiguousarray(x, kind).tobytes()).decode(), 'shape': list(x.shape)}


def _kept(agent, sensor):
    """The points of an inspection stay longer. Those of the lidar move with the platform, as if they were seen from its deck."""
    task = getattr(agent, 'task', None)
    if getattr(task, 'rig', None) is None or sensor not in KEEP:
        return {}
    return {'keep': KEEP[sensor], **({'on': task.rig_name} if sensor == 'lidar' else {})}


def _waves(ocean):
    w = ocean.waves
    if w is None:
        return None
    out = {'a': w.a.tolist(), 'k': w.k.tolist(), 'omega': w.omega_e.tolist(), 'phase': w.phase.tolist(),
           'cn': w.cn.tolist(), 'ce': w.ce.tolist()}
    b = ocean.breaking
    if b is not None and b.limit is not None and np.isfinite(b.limit):
        out.update(limit=float(b.limit), softness=b.s['softness'], foam_time=b.s['foam_time'])
    return out


def _vehicle(name, agent):
    v = agent.sim.vehicle
    entry = {'name': name, 'kind': agent.kind, 'type': v.name, 'model': v.cfg.get('model', v.name), 'size': v.size.tolist(),
             'commands': list(v.command_names), 'start': _round(agent.sim.initial[0], 3), 'surface': bool(v.on_surface),
             'swarm': getattr(agent, 'swarm', None)}
    shine = agent.lights + [{'at': q['position'], 'color': 'white', 'candela': q['candela'], 'dir': q['direction'], 'width': q['width'], 'name': 'lamp'} for q in agent.lamps]
    if shine:
        entry['lights'] = _short(shine)
    if agent.kind == 'platform':
        entry['frame'] = _frame(v)
    elif v.on_surface:
        # The hull that makes waves. A catamaran has two narrow ones.
        pontoon = v.cfg.get('pontoon')
        entry['hull'] = [float(v.size[0]), float(pontoon['beam'] if pontoon else v.size[1]), float(v.draft),
                         float(pontoon['offset'] if pontoon else 0.0)]
    if agent.kind == 'rov':
        entry['thrusters'] = [{'position': p.tolist(), 'axis': d.tolist()}
                              for p, d in zip(v.thruster_position, v.thruster_axis)]
    if agent.sim.mooring is not None:
        lines = agent.sim.mooring.lines
        entry['mooring'] = {'looks': [[_look(p) for p in q.pieces] for q in lines], 'lengths': [[float(p['length']) for p in q.pieces] for q in lines],
                            'start': _round(agent.sim.mooring.points().reshape(-1, 3), 2), 'lines': len(lines)}
    if v.joints:
        entry['links'] = {'length': v.length.tolist(), 'base': v.base, 'axis': np.eye(3)[v.axis].tolist()}
    if agent.gripper is not None:
        entry['gripper'] = {'at': agent.gripper.at.tolist(), 'opening': agent.gripper.opening}
    ice = getattr(agent.sim, 'icing', None)
    if ice is not None:
        entry['icing'] = {'cm': [ice.on_deck] * 2, 't': [ice.mass / 1000.0] * 2, 'top': 99.0 if ice.fixed else SPRAY}
    if agent.pad is not None:
        entry['pad'] = {'at': agent.pad.at.tolist(), 'size': agent.pad.size.tolist(), 'posts': agent.pad.posts}
    if agent.path is not None and np.ptp(agent.path, axis=0).max() > 0:
        entry['path'] = _round(agent.path, 3)
    return entry


def _look(piece):
    """How a piece of a mooring line is drawn: chain, rope or pipe, its width in m, and the nominal diameter of a chain."""
    return [piece.get('look') or 'rope', float(piece['diameter']), float(piece.get('nominal') or 0.0)]


def _frame(v):
    """Columns, pontoons, deck and turbine of a platform in its own axes."""
    parts = []
    for m in v.members:
        color = m.color or 'yellow'
        if m.round:
            parts.append({'shape': 'tube', 'a': _round(m.a, 3), 'b': _round(m.b, 3), 'radius': 0.5 * m.d[0], 'top': 0.5 * m.d[1], 'material': color})
        else:
            parts.append({'shape': 'box', 'center': _round(0.5 * (m.a + m.b), 3), 'size': [m.length, m.wide, m.high], 'yaw': 0.0, 'pitch': 0.0, 'material': color,
                          'axes': _round(np.column_stack([m.axis, m.side, m.up]), 5)})
        if m.plate is not None:
            low = m.b if m.b[2] >= m.a[2] else m.a
            parts.append({'shape': 'tube', 'a': _round(low - 0.1 * m.axis, 3), 'b': _round(low + 0.1 * m.axis, 3), 'radius': 0.5 * m.plate['diameter'],
                          'top': 0.5 * m.plate['diameter'], 'material': color})
    out = {'parts': parts}
    t = v.turbine
    if t is not None:
        c = t.cfg
        tower, rotor = c['tower'], t._rotor
        long, wide = t.box
        parts.append({'shape': 'tube', 'a': [0.0, 0.0, -tower['base']], 'b': [0.0, 0.0, -tower['top']], 'radius': 0.5 * tower['diameter'][0], 'top': 0.5 * tower['diameter'][1],
                      'material': 'steel_white'})
        out['turbine'] = {'height': float(-t.hub[2]), 'overhang': rotor['overhang'], 'tilt': t.tilt, 'nacelle': [long, wide],
                          'hub': rotor['hub_radius'], 'cone': float(np.radians(rotor.get('cone', 0.0))), 'blades': rotor['blades'],
                          'blade': _round([[q[0], q[2], q[3], q[1]] for q in c['blade']], 4), 'start': [t.angle, t.pitch, t.yaw]}
    return out


def scene_of(agents, cfg, ocean=None):
    """Description of the sea, the coast and the vehicles for the viewer."""
    ocean = ocean or next(iter(agents.values())).sim.ocean
    states = ocean.waves.states if ocean.waves is not None else []
    wind, current = ocean.wind.mean, ocean.current.surface
    scene = {
        'title': cfg.get('name', 'OceanTwin').replace('_', ' '), 'description': cfg.get('description', ''),
        'states': [{'hs': float(s.hs), 'tp': float(s.tp)} for s in states],
        'seabed': ocean.seabed_depth, 'visibility': ocean.visibility, 'current': _round(current, 4),
        'wind': {'speed': float(np.hypot(*wind)), 'to': float(np.degrees(np.arctan2(wind[1], wind[0])))},
        'waves': _waves(ocean), 'vehicles': [_vehicle(n, a) for n, a in agents.items()], 'view': cfg.get('view') or {}}
    loose = next((a.objects for a in agents.values() if a.objects), None)
    if loose:
        scene['objects'] = [{'name': n, 'type': o.type, 'box': o.box.tolist(), 'color': list(o.color), 'person': o.person, 'position': o.position.tolist(),
                             'euler': [*o.tilt, o.yaw]} for n, o in loose.items()]
    world = ocean.world
    if world is not None and world.terrain is not None:
        h = np.clip(np.round(world.terrain.height * 100.0), -32767, 32767)
        scale = 0.01
        if np.abs(world.terrain.height).max() > 327.0:
            h, scale = np.clip(np.round(world.terrain.height * 10.0), -32767, 32767), 0.1
        scene['terrain'] = {**_packed(h, '<i2'), 'scale': scale, 'origin': world.terrain.origin.tolist(),
                            'spacing': world.terrain.spacing}
        # Stones of the breakwaters: north, east of both ends of each part, and half of the width at the water
        scene['stones'] = _round([[*a[:2], *b[:2], 0.5 * r.get('width', 5.0) + r.get('slope', 1.5) * r.get('height', 3.0)]
                                  for r in world.ridges for a, b in zip(r['points'][:-1], r['points'][1:])][:32], 2)
    local = getattr(ocean.waves, 'local', None)
    if local is not None:
        scene['calm'] = {**_packed(np.round(local.factor * 1e4), '<i2'), 'scale': 1e-4, 'origin': local.origin.tolist(),
                         'spacing': local.spacing}
        if local.bend is not None:
            scene['bend'] = _bend(local.bend)
    if ocean.ice is not None:
        scene['ice'] = _ice(ocean.ice)
        if ocean.waves is not None:
            scene['calm'] = _calm_in_ice(ocean.waves, ocean.ice)
    if world is not None and world.structures:
        scene['structures'] = _short([{**s, 'lights': structure_lights(s['type'], s['parts'])} for s in world.structures])
    return scene


def _ice(ice):
    values, counts = ice.drawing()
    return {'values': _packed(values, '<u2'), 'counts': _packed(counts, '<u4'), 'shape': [int(n) for n in ice.shape], 'origin': ice.origin.tolist(), 'spacing': ice.cell,
            'thickness': ice.level, 'snow': ice.snow, 'areas': [_round(a, 2) for a in ice.areas], 'floes': _floes(ice.floes)}


def _floes(floes):
    """One tile of the pieces: north, east, radius, angle and shape of each one, and the way of those that were moved."""
    ways = [(k, np.array(w)) for k, w in floes.track.items()]
    return {'tile': _packed(np.column_stack([floes.places, floes.radius, floes.angle, floes.shape])), 'sides': floes.sides.tolist(), 'size': floes.size, 'cover': floes.cover,
            'moved': [list(k) for k, _ in ways], 'count': [len(w) for _, w in ways], 'ways': _packed(np.vstack([w for _, w in ways]) if ways else np.zeros((0, 4)))}


def _calm_in_ice(waves, ice, most=150):
    """One factor for the height of all waves together. The simulation has one for every wave."""
    points = np.concatenate(ice.areas)
    low, high = points.min(0), points.max(0)
    more = 0.6 * (high - low) + 100.0
    d = float((high - low + 2.0 * more).max()) / most
    n, e = (np.arange(low[i] - more[i], high[i] + more[i] + d, d) for i in (0, 1))
    N, E = np.meshgrid(n, e, indexing='ij')
    square, total = waves.a ** 2, max(float(np.sum(waves.a ** 2)), 1e-12)
    f = np.array([np.sqrt((ice.sheet.factor(a, b, waves.omega, waves.cn, waves.ce) ** 2 * square).sum(-1) / total) for a, b in zip(N, E)])
    if waves.local is not None:
        f = f * waves.local(N, E)
    return {**_packed(np.round(f * 1e4), '<i2'), 'scale': 1e-4, 'origin': [float(n[0]), float(e[0])], 'spacing': d}


def _bend(bend):
    """The maps of the waves that turn in shallow water, see refraction.py: phases before heights, each one with its scale."""
    n = bend.phases
    maps = np.moveaxis(np.concatenate([bend.maps[..., :n], bend.maps[..., 3 * n:]], -1), -1, 0)
    scale = np.maximum(np.abs(maps).max((1, 2)), 1e-9) / 32767.0
    return {'maps': _packed(np.round(maps / scale[:, None, None]), '<i2'), 'scale': scale.tolist(), 'phases': n,
            'parts': _packed(np.hstack([bend.U, bend.V]), '<f4'), 'origin': bend.origin.tolist(), 'spacing': bend.spacing}


def _models(scene):
    """The 3-D models that the scene needs, each one once."""
    out = {}
    for v in scene['vehicles']:
        path = FOLDER / 'models' / f"{v['model']}.glb"
        if v['model'] not in out and path.is_file():
            out[v['model']] = base64.b64encode(path.read_bytes()).decode()
    if scene.get('ice'):
        out['ice_floes'] = base64.b64encode((FOLDER / 'models' / 'ice_floes.glb').read_bytes()).decode()
    return out


def replay_of(result):
    """The scene with the motion of all vehicles."""
    from .guidance import distance_to_path
    from .scenario import LINES_EVERY
    scene = scene_of(result.agents, result.cfg)
    swarm_of = {a.name: s.name for s in result.swarms for a in s.agents}
    for entry in scene['vehicles']:
        a, d = result.agents[entry['name']], result.vehicles[entry['name']]
        entry['swarm'] = swarm_of.get(entry['name'])
        entry.update(step=float(d['time'][1] - d['time'][0]), position=_packed(d['position']), euler=_packed(d['euler']),
                     command=_packed(d['command']), nu=_packed(d['nu'][:, :3]))
        if a.path is not None and a.task is None:
            entry['error'] = _packed(distance_to_path(a.path, d['position'], 3 if a.kind in ('rov', 'snake', 'drone') else 2)[:, None])
        if d.get('joints') is not None:
            entry['joints'] = _packed(d['joints'])
        if d.get('turbine') is not None:
            entry['frame']['turbine']['way'] = _packed(np.column_stack([np.unwrap(d['turbine'][:, 0]), d['turbine'][:, [2, 5]]]))
        if d.get('mooring_points') is not None:
            entry['mooring'].update(way=_packed(np.asarray(d['mooring_points']).reshape(-1, 3)), step=LINES_EVERY * float(d['time'][1] - d['time'][0]),
                                    broken=[None if q.broken is None else float(q.broken) for q in a.sim.mooring.lines])
        if d.get('icing') is not None:  # it grows evenly
            mass, thickness = d['icing'].T
            entry['icing'].update(t=[mass[0] / 1000.0, mass[-1] / 1000.0], cm=entry['icing']['cm'] if a.sim.icing.fixed else [thickness[0], thickness[-1]])
            if mass[-1] <= 0.0:
                del entry['icing']
        if d.get('ice') is not None:
            entry['ice'] = _packed(d['ice'][:, :1])
        if a.task is not None:
            entry['events'] = sorted(([k.replace('_', ' '), round(t, 2)] for k, t in a.task.events.items()), key=lambda e: e[1])
        if a.gripper is not None:
            entry['gripper']['width'] = _packed(d['gripper'][:, :1])
        if a.twin is not None:
            entry.update(loss=_packed(d['loss']), twin_current=_packed(d['current']),
                         detected=[[i, round(t, 1)] for i, t in a.detected.items()])
        scene['duration'] = float(d['time'][-1])
    for o in scene.get('objects', ()):
        rows, t = np.array(result.objects[o['name']]), result.objects['time']
        o.update(step=float(t[1] - t[0]) if len(t) > 1 else 1.0, way=_packed(rows[:, :6]))
    scene['scans'] = [{'vehicle': v, 'sensor': s, 'time': _round([t for t, _ in log], 2), 'count': [len(p) for _, p in log],
                       'points': _packed(np.vstack([p for _, p in log])), **_kept(result.agents[v], s)}
                      for (v, s), log in result.scans.items() if log]
    scene['tethers'] = [{'vehicle': n, 'parts': d['tether_points'].shape[1], 'points': _packed(d['tether_points'].reshape(-1, 3))}
                        for n, d in result.vehicles.items() if d.get('tether_points') is not None]
    # What a planner thought about: at each time some plans with the same number of points, the chosen one first
    scene['plans'] = [{'vehicle': v, 'time': _round([t for t, _ in log], 2), 'shape': [list(p.shape[:2]) for _, p in log],
                       'points': _packed(np.vstack([p.reshape(-1, 2) for _, p in log]))} for v, log in result.plans.items()]
    return scene


def page(scene=None, name='page.html', scripts=SCRIPTS):
    """The page with all scripts, the font and the models inside. Without a scene it asks the server."""
    text = (FOLDER / name).read_text(encoding='utf-8')
    if scene is not None:
        data = json.dumps({**scene, 'models': _models(scene)}, separators=(',', ':')).replace('</', '<\\/')
        text = text.replace('<!--DATA-->', f'<script>window.OCEANTWIN_DATA={data}</script>')
    text = text.replace('oceantwin.woff"', 'data:font/woff;base64,'
                        + base64.b64encode((FOLDER / 'oceantwin.woff').read_bytes()).decode() + '"')
    text = text.replace('logo.svg"', 'data:image/svg+xml;base64,' + base64.b64encode((FOLDER / 'logo.svg').read_bytes()).decode() + '"')
    for name in scripts:
        text = text.replace(f'<script src="{name}"></script>',
                            '<script>\n' + (FOLDER / name).read_text(encoding='utf-8') + '</script>')
    return text


def export_html(result, path):
    """Write the replay of a run as one HTML file without any other files or downloads."""
    Path(path).write_text(page(replay_of(result)), encoding='utf-8')
