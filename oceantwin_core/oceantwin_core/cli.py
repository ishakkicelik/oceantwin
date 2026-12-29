"""Command line: oceantwin list | run | view | edit | gazebo | ardupilot | benchmark | identify | roll | hull"""
import argparse
import json
import sys
import time
import webbrowser
from pathlib import Path


def _progress(part):
    print(f'\r  {100 * part:3.0f} %', end='', file=sys.stderr, flush=True)


def _run(args):
    from .scenario import run_scenario
    start = time.perf_counter()
    result = run_scenario(args.scenario, args.duration, args.seed, progress=_progress)
    seconds = float(next(iter(result.vehicles.values()))['time'][-1])
    print(f'\r{result.name}: {seconds:.0f} s simulated in {time.perf_counter() - start:.1f} s', file=sys.stderr)
    return result


def _warn(summary):
    """Tell the user about every hit. With contact: false a vehicle goes on through the ground and the walls."""
    for name, m in summary['vehicles'].items():
        for other in dict.fromkeys(c['with'] for c in m.get('contacts', [])):
            hits = [c for c in m['contacts'] if c['with'] == other]
            print(f"warning: {name} touched {other}, first at {hits[0]['start_s']:.1f} s, fastest with {max(c['speed_m_s'] for c in hits):.2f} m/s, "
                  f"{sum(c['duration_s'] for c in hits):.1f} s in all")
        if summary.get('contact', True):
            continue
        for key, what in (('under_keel_min_m', 'ran aground'), ('structure_distance_min_m', 'hit a structure')):
            if m.get(key, 1.0) < 0.0:
                print(f'warning: {name} {what}. Contact is switched off, so nothing stopped it there, and the run after this is not valid.')


def _short(value):
    if isinstance(value, list):
        return ', '.join(map(_short, value)) or '-'
    return f'{value:.3f}' if isinstance(value, float) else str(value)


def _print(summary):
    for name, metrics in summary['vehicles'].items():
        print(name)
        for key, value in metrics.items():
            if key == 'contacts':
                value = len(value)
            if isinstance(value, list) and value and all(isinstance(v, dict) for v in value):  # such as the lines that an ROV has inspected
                print(f'  {key}')
                for item in value:
                    print(*(f'    {k:26s} {_short(v)}' for k, v in item.items()), sep='\n')
                continue
            print(f'  {key:28s} {_short(value)}')
    if summary['min_separation']:
        m = summary['min_separation']
        print(f"closest approach: {m['distance_m']:.1f} m between {' and '.join(m['vehicles'])} at {m['time_s']:.0f} s")


def run(args):
    result = _run(args)
    if args.json:
        print(json.dumps(result.summary(), indent=2))
    else:
        _print(result.summary())
        _warn(result.summary())
    if args.save:
        result.save(args.save)
    if args.plot:
        from .plots import plot_run
        plot_run(result, path=args.plot)
    if args.html:
        from .view import export_html
        export_html(result, args.html)


def view(args):
    from .view import export_html
    result = _run(args)
    path = Path(args.output or f'{result.name}.html').resolve()
    export_html(result, path)
    print(f'saved {path}')
    _warn(result.summary())
    if not args.no_browser:
        webbrowser.open(path.as_uri())


def edit(args):
    from .edit import serve
    serve(args.scenario, args.port, not args.no_browser)


def gazebo(args):
    from .gazebo import write_world
    print(write_world(args.scenario, args.output or args.scenario.replace('.yaml', '') + '_gazebo', args.seed))


def ardupilot(args):
    from .ardupilot import explain
    Path(args.output).mkdir(parents=True, exist_ok=True)
    for name, file, text, command in explain(args.scenario):
        Path(args.output, file).write_text(text, encoding='utf-8', newline='\n')
        print(f'{name}: wrote {Path(args.output, file)}. Start ArduPilot in that folder with\n  {command}')
    print(f'and then: oceantwin run {args.scenario}')


def _imazu(args):
    from .encounters import SAME, plot_all, run_all
    results = []
    if not args.json:
        print(f'{"case":>5s}{"ships":>7s}{"closest (m)":>13s}{"extra way (m)":>15s}  broken rules')
    for r in run_all(args.model or 'container_ship', args.avoid or True, args.workers):
        results.append(r)
        if not args.json:
            print(f'{r["case"]:5d}{r["ships"]:7d}{r["distance_min_m"]:13.0f}{r["extra_way_m"]:15.0f}  {", ".join(r["broken_rules"]) or "none"}', flush=True)
    good = sum(r['safe'] and not r['broken_rules'] for r in results)
    if args.plot:
        plot_all(results, args.plot)
    if args.json:
        print(json.dumps([{k: v for k, v in r.items() if k != 'tracks'} for r in results], indent=2))
    else:
        print(f'{good} of {len(results)} encounters without a broken rule, {sum(r["safe"] for r in results)} safe. '
              f'{len(results) - len(SAME)} different starts, because {" and ".join(f"{a} and {b}" for b, a in SAME.items())} are the same')


def _fields(args):
    from .fields import run_all
    results = []
    if not args.json:
        print(f'{"field":>6s}{"pile (m)":>10s}{"other boat (m)":>16s}{"extra way (m)":>15s}{"time (s)":>10s}')
    for r in run_all(args.model or 'survey_boat', args.planner or True, args.fields, args.workers):
        results.append(r)
        if not args.json:
            time = f'{r["finish_time_s"]:.0f}' if r['finish_time_s'] is not None else '-'
            print(f'{r["field"]:6d}{r["pile_distance_min_m"]:10.1f}{r["boat_distance_min_m"]:16.1f}{r["way_m"] - r["straight_m"]:15.1f}{time:>10s}'
                  f'{"  hit" if r["hit"] else ""}', flush=True)
    if args.json:
        print(json.dumps(results, indent=2))
    else:
        print(f'{sum(not r["hit"] and r["finish_time_s"] is not None for r in results)} of {len(results)} fields crossed without a hit')


def _swarm(args):
    from .swarmtest import run_all
    results = []
    if not args.json:
        print(f'{"run":>4s}{"waves (m)":>11s}{"boats lost":>12s}{"gap (m)":>9s}{"area":>8s}{"time (s)":>10s}{"AUVs lost":>11s}{"gap (m)":>9s}{"heard":>7s}{"formation (m)":>15s}')
    for r in run_all(args.runs or 8, workers=args.workers):
        results.append(r)
        b, a = r['boat'], r['auv']
        if not args.json:
            time = f'{b["finish_time_s"]:.0f}' if b['finish_time_s'] is not None else '-'
            print(f'{r["run"]:4d}{r["waves_m"]:11.2f}{b["failed"]:9d}/{b["members"]}{b["gap_min_m"]:9.2f}{b["area"]:8.1%}{time:>10s}'
                  f'{a["failed"]:8d}/{a["members"]}{a["gap_min_m"]:9.2f}{a["messages_delivered"]:7.0%}{a["formation_error_rms_m"]:15.2f}', flush=True)
    if args.json:
        print(json.dumps(results, indent=2))
    else:
        print(f'{sum(r[k]["collision"] for r in results for k in ("boat", "auv"))} groups with a collision in {len(results)} runs, '
              f'contact between two failed members in {sum(r[k]["contact_failed"] for r in results for k in ("boat", "auv"))}, '
              f'all lanes done in {sum(r["boat"]["finish_time_s"] is not None for r in results)}')


def _rov(args):
    from .rovstudy import CONTROLLERS, run_all, run_all_at_sea
    results = []
    runs = run_all_at_sea(args.runs or 5, args.workers) if args.sea else run_all(args.runs or 15, args.model or 'bluerov2_heavy', args.workers)
    for r in runs:
        r.pop('state', None)
        results.append(r)
        if not args.json:
            print(f'\r{len(results)} runs', end='', file=sys.stderr, flush=True)
    print(file=sys.stderr)
    if args.json:
        print(json.dumps(results, indent=2))
        return
    groups = {}
    for r in results:
        groups.setdefault((r['sea'] if args.sea else 'current' if r['current_kn'] else 'calm', r['controller']), []).append(r)

    def mean(rs, part, axis):
        values = [r[part][axis] for r in rs if part in r and (args.sea or (part == 'full') == (r['path'] == 'survey'))]
        return sum(values) / len(values)
    columns = [('heave', 'depth_m'), ('roll', 'roll_deg'), ('pitch', 'pitch_deg')]
    if not args.sea:
        columns = [('full', 'position_m'), ('full', 'pitch_deg'), ('full', 'yaw_deg'), *columns]
        print(f'{"":21s}{"survey":>30s}{"maneuvers":>36s}')
    names = {'position_m': 'position (m)', 'depth_m': 'depth (m)', 'roll_deg': 'roll (deg)', 'pitch_deg': 'pitch (deg)', 'yaw_deg': 'yaw (deg)'}
    print(f'{"water":9s}{"controller":12s}' + ''.join(f'{names[a]:>14s}' for _, a in columns))
    for (water, controller), rs in groups.items():
        print(f'{water:9s}{CONTROLLERS[controller]:12s}' + ''.join(f'{mean(rs, p, a):14.3f}' for p, a in columns))
    print(f'mean of the rms errors in {len(results) // len(groups) // (1 if args.sea else 2)} runs each')


def benchmark(args):
    if args.scenarios == ['imazu']:
        return _imazu(args)
    if args.scenarios == ['fields']:
        return _fields(args)
    if args.scenarios == ['swarm']:
        return _swarm(args)
    if args.scenarios == ['rov']:
        return _rov(args)
    from .scenario import available_scenarios, run_many
    names = args.scenarios or available_scenarios()
    results = run_many(names, range(1, args.seeds + 1), args.workers)
    if args.json:
        print(json.dumps(results, indent=2))
        return
    print(f'{"scenario":24s}{"vehicle":10s}{"path rms (m)":>14s}{"path max (m)":>14s}{"navigation rms (m)":>20s}{"finished":>10s}')
    rows = {}
    for r in results:
        for vehicle, m in r['vehicles'].items():
            rows.setdefault((r['scenario'], vehicle), []).append(m)
    for (scenario, vehicle), ms in rows.items():
        def mean(key, function=lambda x: sum(x) / len(x)):
            values = [m[key] for m in ms if m.get(key) is not None]
            return f'{function(values):.3f}' if values else '-'
        done = sum(m['finish_time_s'] is not None for m in ms)
        print(f'{scenario:24s}{vehicle:10s}{mean("path_error_rms_m"):>14s}{mean("path_error_max_m", max):>14s}'
              f'{mean("navigation_error_rms_m"):>20s}{f"{done}/{len(ms)}":>10s}')


def identify(args):
    from .identify import AXES, UNITS, Model, Windows, compare, fit, read
    from .vehicles import load_vehicle
    vehicle = load_vehicle(args.model)
    recordings = [read(f, vehicle, args.columns) for f in args.recordings]
    model = Model(vehicle)
    first = args.first if args.fit else 0.0
    test = [Windows(vehicle, r.part(first, 1.0), args.length) for r in recordings]
    results = {'the model as it is': [compare(model, model.x, w) for w in test]}
    if args.fit:
        train = [Windows(vehicle, r.part(0.0, first), args.length) for r in recordings]
        print(f'{sum(map(len, train))} pieces of {args.length:g} s for the search, {sum(map(len, test))} others for the test', flush=True)
        x = fit(model, train, say=lambda step, cost: print(f'  step {step:2d}: {cost:.2f}', flush=True))
        results['with the coefficients found'] = [compare(model, x, w) for w in test]
    print(f'\nerror of the velocity after {args.length:g} s')
    print(f'{"":42s}' + ''.join(f'{a + " " + u:>13s}' for a, u in zip(AXES, UNITS)))
    for k, w in enumerate(test):
        print(f'{w.name}, {len(w)} pieces')
        for name, row in [('if the velocity stays the same', results['the model as it is'][k][1]), *((n, r[k][0]) for n, r in results.items())]:
            print(f'  {name:40s}' + ''.join(f'{v:13.3f}' for v in row))
    if args.fit:
        import yaml
        from pathlib import Path
        out = Path(args.fit)
        text = yaml.safe_dump(model.file(x, out.stem), sort_keys=False, default_flow_style=None, width=140)
        out.write_text(f'# {args.model} with coefficients from {", ".join(r.name for r in recordings)}, found by `oceantwin identify`.\n' + text, encoding='utf-8')
        print(f'\nwrote {out}')


def roll(args):
    import numpy as np
    from .roll import RollMotion, decay_test, draw, fit_decay, report, write_damping
    from .vehicles import load_vehicle
    v = load_vehicle(args.model)
    r = RollMotion.of(v, args.speed)
    if args.release:
        time, angle = decay_test(v, args.release, 12.0 * r.period)
        out = args.save or 'decay.csv'
        np.savetxt(out, np.column_stack([time, np.degrees(angle)]), '%.4f', ',', header='time_s,roll_deg', comments='')
        print(f'{v.name} rolls freely from {args.release:g} deg in the simulator, wrote {out}')
        return
    if args.decay:
        with open(args.decay, encoding='utf-8') as f:
            first = f.readline().split(',')[0].strip()
        try:
            skip = 0 * float(first)
        except ValueError:
            skip = 1
        data = np.loadtxt(args.decay, delimiter=',', skiprows=int(skip), usecols=(0, 1))
        half = r.heel >= 0.0
        d = fit_decay(data[:, 0], np.radians(data[:, 1]), r.heel[half], r.arm[half], args.cubic)
        print(f'{args.decay}: {d.time[-1]:.1f} s, from {np.degrees(np.abs(d.roll).max()):.1f} deg. The model misses the record by {np.degrees(d.error):.2f} deg (rms)')
        print(f'{"":22s}{"found":>10s}{"+-":>9s}{"file":>10s}')
        for name, unit, x, e, own in zip(('period', 'linear', 'quadratic', 'cubic'), ('s', '1/s', '1/rad', 's/rad^2'),
                                         (2.0 * np.pi / d.values[0], *d.values[1:]), (2.0 * np.pi / d.values[0] ** 2 * d.sigma[0], *d.sigma[1:]), (r.period, r.a, r.b, r.c)):
            print(f'  {name + " in " + unit:20s}{x:10.4f}{e:9.4f}{own:10.4f}')
        if args.fit:
            write_damping(args.model, args.fit, d, args.decay)
            print(f'wrote {args.fit}')
        return
    if args.map:
        if not (args.height and args.period):
            raise ValueError('--map needs a wave: --height in m and --period in s')
        draw(v, args.height, args.period, args.map, args.wind)
        print(f'wrote {args.map}')
        return
    x = report(v, args.wind, [args.period] if args.period else None, args.speed)
    if args.json:
        print(json.dumps(x, indent=2))
        return
    print(f"{x['model']}: metacentric height {x['metacentric_height_m']:.2f} m, roll period {x['roll_period_s']:.2f} s")
    print('damping ratio of a roll of ' + ', '.join(f'{k} deg: {y:.3f}' for k, y in x['damping_ratio'].items()))
    if 'vanishing_deg' not in x:
        print('The vehicle file has no depth. The righting arm of this boat grows without end, so it cannot capsize.')
        return
    print(f"largest righting arm {x['largest_arm_m']:.2f} m at {x['largest_arm_deg']:.0f} deg, zero at {x['vanishing_deg']:.0f} deg")
    if 'heel_in_wind_deg' in x:
        print(f"a steady wind of {args.wind:g} m/s from the side heels it by {x['heel_in_wind_deg']:.1f} deg")
    print('Regular waves from the side: the height at which the edge of the safe region begins to break up')
    print(f'{"period in s":>12s}{"length in m":>13s}{"height in m":>13s}{"steepest possible in m":>25s}')
    for w in x['waves']:
        height = f"{w['height_m']:13.2f}" if w['height_m'] < w['steepest_m'] else f'{"none":>13s}'
        print(f"{w['period_s']:12.2f}{w['length_m']:13.1f}{height}{w['steepest_m']:25.2f}")


def hull(args):
    from .hullform import Hullform, entries, is_closed, read_stl
    from .resistance import holtrop
    t = args.scale * read_stl(args.drawing)
    closed = is_closed(t)
    h = Hullform(t, args.draft)
    x = entries(h, closed)
    if args.json:
        print(json.dumps(x, indent=2))
        return
    print(f'# {Path(args.drawing).name} at a draft of {args.draft:g} m: {h.volume:.1f} m^3, {1.025 * h.volume:.1f} t in sea water')
    if not closed:
        print('# The surface has holes, so there is no righting arm. Close it with a deck')
    for key, value in x.items():
        if key == 'displacement_m3':
            continue
        if isinstance(value, dict):
            print(f'{key}:')
            for k, v in value.items():
                print(f'  {k}: {v}')
        else:
            print(f'{key}: {value}')
    if args.speed:
        r = x['resistance']
        print('# Resistance after Holtrop (1984), without appendages')
        for v in args.speed:
            f = holtrop(v, h.length, h.beam, h.draft, h.volume, h.midship, h.waterplane_coefficient, r['center_of_buoyancy'], r['transom_area'], None, h.wetted_surface)
            print(f'#   {v:g} m/s: {f / 1e3:.1f} kN, {f * v / 1e3:.0f} kW')


def platform(args):
    from .offshore import MOTIONS, response, study
    x = study(args.file, args.wind, args.current, args.direction, args.depth)
    rows = None
    if args.response:
        rows = response(args.file, args.periods, args.height, args.direction, args.depth, workers=args.workers)
        x['response'] = [dict(zip(('period_s', *MOTIONS), map(float, r))) for r in rows]
    if args.json:
        print(json.dumps(x, indent=2))
        return
    print(f"{x['name']}, water depth {x['depth_m']:g} m, draft {x['draft_m']:.1f} m")
    print(f"  displacement {x['displacement_t']:,.0f} t, mass {x['mass_t']:,.0f} t, of it ballast {x['ballast_t']:,.0f} t")
    if abs(x['weight_out_of_balance_t']) > 0.001 * x['displacement_t']:
        print(f"  the weight is {x['weight_out_of_balance_t']:,.0f} t too small for this draft. The entry ballast can fill it")
    print(f"  metacentric height {x['metacentric_height_roll_m']:.2f} m for roll, {x['metacentric_height_pitch_m']:.2f} m for pitch, without the lines")
    if 'stiffness_of_lines' in x:
        k = x['stiffness_of_lines']
        print(f"  lines: {k['surge_kN_per_m']:.1f} kN/m in surge, {k['sway_kN_per_m']:.1f} kN/m in sway, {k['yaw_MNm_per_rad']:.0f} MN m/rad in yaw, pull down {x['pull_of_lines_down_kN']:,.0f} kN")
    print('  natural periods in s: ' + ', '.join(f'{n} {T:.1f}' for n, T in x['natural_periods_s'].items() if T is not None))
    if 'at_rest' in x:
        r = x['at_rest']
        print(f"  at rest in {args.wind:g} m/s wind and {args.current:g} m/s current: offset {r['offset_m']:.1f} m, roll {r['roll_deg']:.1f} deg, pitch {r['pitch_deg']:.1f} deg")
        if 'turbine_power_MW' in r:
            print(f"  turbine: {r['turbine_power_MW']:.2f} MW, thrust {r['turbine_thrust_kN']:,.0f} kN")
    for q in x.get('lines', ()):
        print(f"    {q['name']:12s} {q['tension_kN']:9,.0f} kN, {q['length_m']:7.1f} m" + ('' if q['safety_factor'] is None else f", {q['safety_factor']:5.1f} times below its strength"))
    if rows is not None:
        print(f'  motion in regular waves of {args.height:g} m, for each m of wave amplitude (m, and deg for the turns)')
        print('  period s' + ''.join(f'{n:>9s}' for n in MOTIONS))
        for r in rows:
            print(f'{r[0]:10.1f}' + ''.join(f'{q:9.3f}' for q in r[1:]))


def show(args):
    from .scenario import available_scenarios, load_scenario
    from .vehicles import available_vehicles, describe
    print('vehicles')
    for name in available_vehicles():
        print(f'  {name:26s} {describe(name)}')
    print('scenarios')
    for name in available_scenarios():
        print(f'  {name:26s} {str(load_scenario(name).get("description", "")).strip()}')


def main(argv=None):
    parser = argparse.ArgumentParser(prog='oceantwin', description='Simulator and digital twin for ROVs, AUVs, USVs and ships')
    commands = parser.add_subparsers(required=True, metavar='command')
    p = commands.add_parser('list', help='show the vehicles and scenarios')
    p.set_defaults(function=show)
    for name, function, text in (('run', run, 'run a scenario and print the results'),
                                 ('view', view, 'run a scenario and open the 3-D replay in the browser')):
        p = commands.add_parser(name, help=text)
        p.add_argument('scenario', help='name of a built-in scenario or a YAML file')
        p.add_argument('--duration', type=float, help='simulated time in s')
        p.add_argument('--seed', type=int, help='seed of the sea and of the sensor noise')
        p.set_defaults(function=function)
        if name == 'run':
            p.add_argument('--json', action='store_true', help='print the results as JSON')
            p.add_argument('--save', metavar='FOLDER', help='write CSV files and metrics.json')
            p.add_argument('--plot', metavar='FILE', help='save a figure')
            p.add_argument('--html', metavar='FILE', help='save the 3-D replay')
        else:
            p.add_argument('--output', metavar='FILE', help='name of the HTML file')
            p.add_argument('--no-browser', action='store_true')
    p = commands.add_parser('edit', help='draw a scenario on a chart: coast, bridges, ports, buoys, vehicles and routes')
    p.add_argument('scenario', nargs='?', default='my_scenario.yaml', help='a YAML file, new or old, or a built-in scenario to start from')
    p.add_argument('--port', type=int, default=8770)
    p.add_argument('--no-browser', action='store_true')
    p.set_defaults(function=edit)
    p = commands.add_parser('gazebo', help='write a scenario as a world for Gazebo Harmonic')
    p.add_argument('scenario', help='name of a built-in scenario or a YAML file')
    p.add_argument('-o', '--output', metavar='FOLDER')
    p.add_argument('--seed', type=int, help='seed of the sea')
    p.set_defaults(function=gazebo)
    p = commands.add_parser('ardupilot', help='write the parameters for ArduPilot and show how to start it')
    p.add_argument('scenario', help='a YAML file with the controller oceantwin_core.ardupilot:ArduPilot')
    p.add_argument('-o', '--output', metavar='FOLDER', default='.')
    p.set_defaults(function=ardupilot)
    p = commands.add_parser('benchmark', help='run the scenarios with several seeds in parallel')
    p.add_argument('scenarios', nargs='*', help="names or YAML files, 'imazu' for the 22 encounters of Imazu, 'fields' for random obstacles, 'swarm' for swarms with failures, or 'rov' for three controllers of the BlueROV2")
    p.add_argument('--seeds', type=int, default=3)
    p.add_argument('--workers', type=int)
    p.add_argument('--json', action='store_true')
    p.add_argument('--model', help='imazu, fields: the vehicle')
    p.add_argument('--avoid', metavar='FILE.py:CLASS', help='imazu: a method of your own, see examples/own_avoidance.py')
    p.add_argument('--planner', metavar='FILE.py:CLASS', help='fields: a planner of your own, see examples/own_planner.py')
    p.add_argument('--fields', type=int, default=20, help='fields: how many')
    p.add_argument('--runs', type=int, help='swarm: how many, 8 without this. rov: how many for each case, 15 or with --sea 5')
    p.add_argument('--sea', action='store_true', help='rov: with its own sensors and with waves, not as in the MATLAB study')
    p.add_argument('--plot', metavar='FILE', help='imazu: save a picture of all tracks')
    p.set_defaults(function=benchmark)
    p = commands.add_parser('identify', help='compare an ROV model with a recording of the real vehicle, and find better coefficients')
    p.add_argument('recordings', nargs='+', metavar='FILE.csv')
    p.add_argument('--model', required=True, help='vehicle to start from')
    p.add_argument('--columns', metavar='FILE.yaml', help='names, axes and units of the columns, see examples/columns_bluerov2.yaml')
    p.add_argument('--fit', metavar='FILE.yaml', help='find the coefficients and write them as a new vehicle')
    p.add_argument('--first', type=float, default=0.5, help='share of each recording for the search, the rest is for the test')
    p.add_argument('--length', type=float, default=1.0, help='length of the pieces in s')
    p.set_defaults(function=identify)
    p = commands.add_parser('roll', help='roll period and damping of a boat, its decay test, and the waves that can capsize it')
    p.add_argument('model', help='name of a boat or ship, or a YAML file')
    p.add_argument('--speed', type=float, default=0.0, help='speed in m/s, for the damping of the container ship')
    p.add_argument('--wind', type=float, default=0.0, help='steady wind from the side in m/s')
    p.add_argument('--height', type=float, help='height of a regular wave in m')
    p.add_argument('--period', type=float, help='period of a regular wave in s')
    p.add_argument('--map', metavar='FILE', help='picture of the states from which the boat comes back')
    p.add_argument('--release', type=float, metavar='DEG', help='heel the boat in the simulator, let it go and save the angle')
    p.add_argument('--save', metavar='FILE.csv', help='file for --release')
    p.add_argument('--decay', metavar='FILE.csv', help='recorded roll of a real boat: time in s and angle in deg. Finds period and damping')
    p.add_argument('--cubic', action='store_true', help='search for a linear and a cubic damping. Without this: linear and quadratic')
    p.add_argument('--fit', metavar='FILE.yaml', help='write the damping that was found as a new vehicle')
    p.add_argument('--json', action='store_true')
    p.set_defaults(function=roll)
    p = commands.add_parser('hull', help='entries for the file of a ship from the drawing of its hull')
    p.add_argument('drawing', help='STL file of the whole hull, x forward and z up')
    p.add_argument('--draft', type=float, required=True, help='draft in m')
    p.add_argument('--scale', type=float, default=1.0, help='0.001 for a drawing in mm')
    p.add_argument('--speed', type=float, nargs='+', help='also print the resistance at these speeds in m/s')
    p.add_argument('--json', action='store_true')
    p.set_defaults(function=hull)
    p = commands.add_parser('platform', help='weight, stability, natural periods, line tensions and motion in waves of an offshore platform')
    p.add_argument('file', help='vehicle of the type platform, or your own YAML file')
    p.add_argument('--wind', type=float, default=0.0, help='m/s at a height of 10 m')
    p.add_argument('--current', type=float, default=0.0, help='m/s')
    p.add_argument('--direction', type=float, default=0.0, help='wind, current and waves come from here, degrees, 0 is ahead')
    p.add_argument('--depth', type=float, help='depth of the water in m, otherwise from the file')
    p.add_argument('--response', action='store_true', help='also simulate regular waves')
    p.add_argument('--periods', type=float, nargs='+', default=[6, 8, 10, 12, 14, 16, 18, 20, 22, 25], help='of the regular waves in s')
    p.add_argument('--height', type=float, default=2.0, help='of the regular waves in m')
    p.add_argument('--workers', type=int, default=6, help='number of processes')
    p.add_argument('--json', action='store_true')
    p.set_defaults(function=platform)
    args = parser.parse_args(argv)
    try:
        args.function(args)
    except (FileNotFoundError, ValueError) as e:
        parser.exit(2, f'error: {e}\n')


if __name__ == '__main__':
    main()
