"""Pictures of the short guide. Run: python make_guide.py [names]

The picture of the editor, guide_editor.jpg, is a screenshot of `oceantwin edit my_harbor.yaml` with the quay picked."""
import subprocess

from PIL import Image

from style import *
from oceantwin_core.scenario import run_scenario
from oceantwin_core.view import export_html

want = sys.argv[1:]
def on(name): return not want or name in want
EXAMPLES, WORK = HERE.parent / 'examples' / 'guide', Path(os.environ['OCEANTWIN_BOOK_TEMP']) / 'guide'
WORK.mkdir(parents=True, exist_ok=True)

for name, scenario, time, view in (('rov', 'rov_inspection', 45, '{}'), ('first', EXAMPLES / 'first.yaml', 60, '{}'),
                                   ('harbor', EXAMPLES / 'my_harbor.yaml', 45, "{view:'area'}"), ('swarm', EXAMPLES / 'four_boats.yaml', 250, "{view:'area'}"),
                                   ('turbine', 'turbine_inspection', 150, '{camera: {dist: 36, el: .07, fov: 86}}'), ('ice', 'icebreaker', 300, '{camera: {dist: 150, el: .3, az: .5}}')):
    if on(name):
        export_html(run_scenario(str(scenario)), WORK / f'{name}.html')
        subprocess.run([sys.executable, str(HERE.parents[1] / 'tools' / 'capture.py'), str(WORK / f'{name}.html'), str(WORK / f'{name}.png'),
                        '--time', str(time), '--size', '1600x900', '--set', view], check=True)
        p = Image.open(WORK / f'{name}.png').convert('RGB')
        (p.crop((0, 200, 1600, 900)) if name == 'first' else p).save(HERE / f'guide_{name}.jpg', quality=88)

if on('sidescan'):
    run_scenario(str(EXAMPLES / 'survey.yaml')).save(WORK / 'survey')
    p = Image.open(WORK / 'survey' / 'auv_sidescan.png').convert('RGB')
    print('side-scan picture', p.size)
    p.crop((0, 2200, 1200, 2700)).save(HERE / 'guide_sidescan.jpg', quality=90)

if on('steer'):
    f, ax = fig(45, 1)
    ax.plot([0, 60], [45, 45], color=SOFT, lw=1, ls=(0, (6, 4)))
    d = run_scenario(str(EXAMPLES / 'steer.yaml')).vehicles['boat']
    yaw, s = np.degrees(d['euler'][:, 2]), d['time'] > 20
    print('mean heading after 20 s', yaw[s].mean())
    ax.plot(d['time'], yaw, color=BLUE, lw=1.6)
    label(ax, 61, 45.2, 'wanted'); label(ax, 61, yaw[-1] - 3.5, 'Otter')
    ax.set(xlim=(0, 68), xticks=range(0, 61, 10), ylim=(0, 56), xlabel='time (s)', ylabel='heading (degrees)', title='The controller of this chapter in waves of 0.5 m')
    save(f, 'guide_steer')
