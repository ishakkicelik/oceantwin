"""The scene editor: a page in the browser and a small server on this computer.

The page shows a chart and the three-dimensional view. Every change goes to the server, which builds the
same World that the simulation uses, so the preview has the coast, the structures and the calm water of a
later run. The server listens on 127.0.0.1 only and accepts requests of its own page only.
"""
import json
import re
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import yaml

from .places import at_place
from .scenario import SCENARIO_DIR, available_scenarios, build_scenario, load_scenario, run_scenario
from .structures import CATALOG
from .vehicles import available_vehicles, load_vehicle
from .view import EDITOR, FOLDER, page, replay_of, scene_of

EMPTY = {'name': 'my_scenario', 'duration': 120, 'seed': 1,
         'ocean': {'seabed_depth': 20, 'visibility': 10, 'current': {'speed': 0.2, 'direction_to': 45},
                   'waves': {'hs': 0.5, 'tp': 4.0, 'direction_from': 230, 'spreading': 4},
                   'wind': {'speed': 6.0, 'direction_from': 230}, 'surface_effects': True},
         'world': {'structures': []}, 'vehicles': []}


def problems(world, agents):
    """Things that would go wrong in a run: routes over land, through structures or too close to the ground."""
    out = []
    for name, agent in agents.items():
        v, rig = agent.sim.vehicle, agent.kind == 'platform'
        path = agent.path if agent.path is not None else np.array([agent.sim.initial[0]])
        points = [path[0]]
        for a, b in zip(path[:-1], path[1:]):
            n = min(400, max(1, int(np.linalg.norm(b - a) / 4.0)))
            points += [a + (b - a) * k / n for k in range(1, n + 1)]
        points = np.array(points)
        keel = v.draft if v.on_surface else 0.5 * v.size[2]
        room = -np.asarray(world.height(points[:, 0], points[:, 1]), float) - points[:, 2] - keel
        k = int(np.argmin(room))
        where = f'{points[k, 0]:.0f} m north, {points[k, 1]:.0f} m east'
        if room[k] < 0.0:
            out.append({'vehicle': name, 'at': points[k].tolist(), 'text': f'{name} stands on the ground, it needs {keel:.0f} m of water.' if rig else f'The route of {name} runs aground at {where}.'})
        elif room[k] < 1.0 and v.on_surface:
            out.append({'vehicle': name, 'at': points[k].tolist(), 'text': f'{name} has only {room[k]:.1f} m of water below the keel at {where}.'})
        made, deep = v.cfg.get('depth') if rig else None, agent.sim.ocean.seabed_depth
        if made and deep and abs(deep / made - 1.0) > 0.02 and agent.sim.mooring is not None:
            out.append({'vehicle': name, 'at': points[0].tolist(),
                        'text': f'The mooring of {name} is made for {made:g} m of water, here are {deep:g} m. Its lines need another length or another place of the anchors.'})
        if len(world.solids) and agent.planner is None:  # a planner finds a way around them
            free = world.clearance(points) - 0.5 * v.size[1]
            k = int(np.argmin(free))
            if free[k] < 0.0:
                out.append({'vehicle': name, 'at': points[k].tolist(),
                            'text': f'The route of {name} hits a structure at {points[k, 0]:.0f} m north, {points[k, 1]:.0f} m east.'})
    return out


def to_yaml(cfg):
    text = yaml.safe_dump(cfg, sort_keys=False, default_flow_style=None, allow_unicode=True, width=180)
    return '# Made with the scene editor of oceantwin. Run it with: oceantwin view <this file>\n' + text


class Editor:
    """State of one editing session."""

    def __init__(self, scenario):
        path = Path(scenario)
        if path.suffix not in ('.yaml', '.yml'):
            if scenario not in available_scenarios():
                raise ValueError(f"'{scenario}' is not a built-in scenario. Give a YAML file or one of {available_scenarios()}")
            self.cfg, self.path = load_scenario(scenario), Path.cwd() / f'{scenario}.yaml'
        elif path.is_file():
            self.cfg, self.path = load_scenario(path), path.resolve()
        else:
            self.cfg, self.path = {**EMPTY, 'name': path.stem}, path.resolve()
        if self.path.parent == SCENARIO_DIR.resolve():
            self.path = Path.cwd() / self.path.name  # the built-in scenarios stay as they are
        self.lock, self.run_state = threading.Lock(), {'state': 'none'}

    def start(self):
        models = []
        for n in available_vehicles():
            v = load_vehicle(n)
            entry = {'name': n, 'kind': 'usv' if v.on_surface and v.kind != 'platform' else v.kind}
            if v.kind == 'platform':
                m, one = v.cfg.get('mooring') or {}, lambda x: x if isinstance(x, (int, float)) else None
                pieces = m.get('pieces') or [{}]
                entry.update(depth=v.cfg.get('depth'), turbine=v.turbine is not None, lines=one(m.get('lines')), first=m.get('first', 0), pretension=m.get('pretension'),
                             anchor=(m.get('anchor') or {}).get('radius'), piece=pieces[0] if len(pieces) == 1 else None)
            models.append(entry)
        return {'config': self.cfg, 'path': str(self.path), 'catalog': CATALOG, 'models': models, 'scenarios': available_scenarios()}

    def build(self, cfg):
        with self.lock:
            world, agents, _ = build_scenario(cfg)
        ocean = None
        if not agents:
            from .ocean import Ocean
            ocean = Ocean.from_config(at_place(cfg).get('ocean'), cfg.get('seed', 0))
            ocean.enter(world)
        scene = scene_of(agents, cfg, ocean)
        for entry in scene['vehicles']:
            sim = agents[entry['name']].sim
            entry['now'] = {'position': entry['start'], 'euler': [0.0, 0.0, float(np.arctan2(sim.R[1, 0], sim.R[0, 0]))],
                            'command': [0.0] * len(entry['commands']), 'nu': [0.0] * 6, 'joints': sim.vehicle.inner[:sim.vehicle.joints].tolist() if sim.vehicle.joints else None}
        return {'scene': scene, 'problems': problems(world, agents)}

    def save(self, cfg):
        note = ''
        if self.path.is_file() and '#' in self.path.read_text(encoding='utf-8').partition('\n')[2]:
            copy = self.path.with_name(self.path.name + '.bak')
            if not copy.exists():  # comments of the old file would be lost
                copy.write_text(self.path.read_text(encoding='utf-8'), encoding='utf-8')
                note = f' The file before with its comments is {copy.name}.'
        self.path.write_text(to_yaml(cfg), encoding='utf-8')
        return {'text': f'Saved {self.path}.{note}'}

    def run(self, cfg):
        if self.run_state['state'] == 'busy':
            raise ValueError('a run is still busy')
        self.run_state = state = {'state': 'busy', 'part': 0.0}

        def work():
            try:
                result = run_scenario(cfg, progress=lambda x: state.update(part=x))
                state.update(state='done', page=page(replay_of(result)))
            except Exception as e:  # shown to the user in the page
                state.update(state='error', text=f'{type(e).__name__}: {e}')
        threading.Thread(target=work, daemon=True).start()
        return {}

    def replay(self):
        s = self.run_state
        if s['state'] == 'done':
            return s['page']
        text = {'busy': f"Simulating, {100 * s.get('part', 0):.0f} %", 'none': 'Nothing was run yet.', 'error': s.get('text', '')}[s['state']]
        again = '<meta http-equiv="refresh" content="1">' if s['state'] == 'busy' else ''
        text = text.replace('&', '&amp;').replace('<', '&lt;')
        return f'<!doctype html><meta charset="utf-8">{again}<title>OceanTwin</title><body style="background:#16181a;color:#ece7da;font:20px sans-serif;padding:15vh 10vw">{text}</body>'


def handler(editor, port):
    own = {f'127.0.0.1:{port}', f'localhost:{port}'}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, data, kind='application/json', code=200):
            if not isinstance(data, (bytes, str)):
                data = json.dumps(data)
            data = data.encode() if isinstance(data, str) else data
            self.send_response(code)
            self.send_header('Content-Type', kind + ('; charset=utf-8' if kind != 'application/octet-stream' else ''))
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def allowed(self):
            origin = self.headers.get('Origin')
            return self.headers.get('Host') in own and (origin is None or origin.partition('://')[2] in own)

        def do_GET(self):
            if not self.allowed():
                return self.reply('not allowed', 'text/plain', 403)
            path, model = self.path.partition('?')[0], re.fullmatch(r'/model/(\w+)', self.path)
            if path == '/':
                return self.reply(page(None, 'edit.html', EDITOR), 'text/html')
            if path == '/start':
                return self.reply(editor.start())
            if path == '/replay':
                return self.reply(editor.replay(), 'text/html')
            file = FOLDER / 'models' / f'{model[1]}.glb' if model else None
            if file is not None and file.is_file():
                return self.reply(file.read_bytes(), 'application/octet-stream')
            return self.reply('not found', 'text/plain', 404)

        def do_POST(self):
            size = int(self.headers.get('Content-Length') or 0)
            action = {'/build': editor.build, '/save': editor.save, '/run': editor.run}.get(self.path)
            if not self.allowed() or self.headers.get('Content-Type') != 'application/json' or size > 20_000_000:
                return self.reply('not allowed', 'text/plain', 403)
            if action is None:
                return self.reply('not found', 'text/plain', 404)
            try:
                return self.reply(action(json.loads(self.rfile.read(size))))
            except Exception as e:  # a wrong value in the scenario: the page shows the text
                return self.reply({'error': str(e) or type(e).__name__}, code=400)
    return Handler


def make_server(scenario, port=8770):
    server = ThreadingHTTPServer(('127.0.0.1', port), BaseHTTPRequestHandler)
    server.RequestHandlerClass = handler(Editor(scenario), server.server_port)
    return server


def serve(scenario, port=8770, browser=True):
    server = make_server(scenario, port)
    address = f'http://127.0.0.1:{server.server_port}/'
    print(f'The editor runs at {address} (Ctrl+C ends it)')
    if browser:
        webbrowser.open(address)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
