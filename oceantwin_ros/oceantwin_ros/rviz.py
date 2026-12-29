"""RViz settings for a scenario: every vehicle with its model, route and sensors."""
import yaml

from oceantwin_core.scenario import build_scenario, load_scenario

CLOUDS = {'sonar': '255; 170; 40', 'multibeam': '80; 220; 255', 'lidar': '120; 255; 120', 'radar': '255; 90; 90'}


def _topic(value, latched=False, best_effort=False):
    return {'Value': value, 'Depth': 5, 'History Policy': 'Keep Last',
            'Durability Policy': 'Transient Local' if latched else 'Volatile',
            'Reliability Policy': 'Best Effort' if best_effort else 'Reliable'}


def _display(kind, name, topic, enabled=True, **more):
    return {'Class': f'rviz_default_plugins/{kind}', 'Name': name, 'Enabled': enabled, 'Topic': topic, **more}


def config(scenario):
    """The settings as a dictionary, and the name of the main vehicle."""
    cfg = load_scenario(scenario)
    _, agents, _ = build_scenario(cfg)
    lead = (cfg.get('view') or {}).get('focus')
    lead = lead if lead in agents else next(iter(agents))
    displays = [_display('MarkerArray', 'coast and structures', _topic('/oceantwin/scene', latched=True)),
                _display('Marker', 'sea', _topic('/oceantwin/sea')),
                _display('Map', 'chart', _topic('/chart', latched=True), enabled=False),
                {'Class': 'rviz_default_plugins/TF', 'Name': 'frames', 'Enabled': False}]
    if any(a.objects for a in agents.values()):
        displays.append(_display('MarkerArray', 'loose objects', _topic('/oceantwin/objects')))
    for name, agent in agents.items():
        displays.append({'Class': 'rviz_default_plugins/RobotModel', 'Name': name, 'Enabled': True, 'Description Source': 'Topic',
                         'Description Topic': _topic(f'/{name}/robot_description', latched=True)})
        if agent.path is not None:
            displays.append(_display('Path', f'{name} route', _topic(f'/{name}/route', latched=True), Color='255; 200; 60',
                                     **{'Line Style': 'Billboards', 'Line Width': 0.05 if agent.kind == 'rov' else 0.3}))
        if agent.tether is not None:
            displays.append(_display('Path', f'{name} tether', _topic(f'/{name}/tether'), Color='255; 190; 20', **{'Line Style': 'Billboards', 'Line Width': 0.03}))
        if agent.sim.mooring is not None:
            displays.append(_display('Marker', f'{name} mooring', _topic(f'/{name}/mooring/lines')))
        if agent.planner is not None:
            displays.append(_display('Marker', f'{name} plans', _topic(f'/{name}/plans')))
        for sensor, color in CLOUDS.items():
            if sensor in agent.sensors.settings:
                displays.append(_display('PointCloud2', f'{name} {sensor}', _topic(f'/{name}/{sensor}/points', best_effort=True),
                                         **{'Color Transformer': 'FlatColor', 'Color': color, 'Style': 'Points', 'Size (Pixels)': 4,
                                            'Decay Time': 20 if sensor == 'multibeam' else 0}))
        for sensor in ('sidescan', 'imaging_sonar'):
            if sensor in agent.sensors.settings:
                displays.append(_display('Image', f'{name} {sensor}', _topic(f'/{name}/{sensor}/image', best_effort=True)))
    size = float(agents[lead].sim.vehicle.size[0])
    view = {'Class': 'rviz_default_plugins/ThirdPersonFollower', 'Target Frame': f'{lead}/base_link', 'Distance': 4.0 * size + 3.0,
            'Pitch': 0.35, 'Yaw': 3.6, 'Focal Point': {'X': 0, 'Y': 0, 'Z': 0}, 'Near Clip Distance': 0.05}
    tools = [{'Class': f'rviz_default_plugins/{t}'} for t in ('MoveCamera', 'Select', 'FocusCamera', 'Measure')]
    tools.append({'Class': 'rviz_default_plugins/SetGoal', 'Topic': _topic(f'/{lead}/goal_pose')})
    return {'Panels': [{'Class': 'rviz_common/Displays', 'Name': 'Displays'}, {'Class': 'rviz_common/Time', 'Name': 'Time'}],
            'Visualization Manager': {
                'Global Options': {'Fixed Frame': 'map', 'Background Color': '150; 178; 200', 'Frame Rate': 30},
                'Displays': displays, 'Tools': tools, 'Views': {'Current': view}},
            'Window Geometry': {'Width': 1600, 'Height': 950, 'Displays': {'collapsed': False}}}, lead


def write(scenario, path):
    settings, lead = config(scenario)
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(settings, f, sort_keys=False)
    return lead
