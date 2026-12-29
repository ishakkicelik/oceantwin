"""The demo pages in docs/, ready for GitHub Pages: eight replays that run in the browser and one page that shows them.

    python tools/make_demo.py                                       about five minutes, eight processes
    python tools/make_demo.py --page-only --url https://NAME.github.io/oceantwin/

--page-only writes docs/index.html again and keeps the replays. --url adds the picture that other sites
show with a link to the page, because they want its full address. Needs the same programs as capture.py.
"""
import argparse
import base64
import html
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
VIEWER = ROOT / 'oceantwin_core' / 'oceantwin_core' / 'viewer'
# File, scenario, title, text, time and camera of the picture
SCENES = [
    ('harbor_passage', 'harbor_passage', 'Harbor passage',
     'A container ship of 175 m passes below a bridge while a survey boat crosses the harbor. The breakwaters keep the waves out.',
     135, '{camera: {dist: 300, el: .16}}'),
    ('rov_inspection', 'rov_inspection', 'ROV inspection',
     'A BlueROV2 Heavy follows the lanes of a wall inspection in current and swell. It steers with the position that its sensors give, not with the true one.', 80, '{}'),
    ('find_a_way', 'find_a_way', 'Find a way',
     'A boat crosses a field of piles. White lines are ways that its planner tries, the orange one is the way it takes.', 40, '{}'),
    ('swarm_search', 'swarm_search', 'Search with six boats',
     'Six boats share the lanes of a search area by radio. One of them fails, and the others take its lane.',
     60, '{camera: {dist: 22, el: .15}}'),
    ('swarm_school', 'media/scenarios/swarm_school_clear_water.yaml', 'School of twelve AUVs',
     'Twelve small AUVs keep their formation with an acoustic link. Two of them fail on the way.', 45, '{camera: {dist: 2.6, el: .12}}'),
    ('turbine_inspection', 'turbine_inspection', 'A boat scans a wind turbine',
     'A survey boat goes around a floating wind turbine of 5 MW. Its lidar scans tower, blades and columns, and the boat measures how the tower leans.', 150, '{camera: {dist: 28, el: .07, fov: 94}}'),
    ('mooring_inspection', 'mooring_inspection', 'A robot looks for a slack chain',
     'A working robot of 1.9 t follows two anchor chains of a drilling platform with its sonar. One of them has lost tension, and the robot finds out which.', 215, '{}'),
    ('icebreaker', 'icebreaker', 'Icebreaker',
     'The icebreaker NIVALIS opens a channel in ice of 0.7 m. A boat of 9 m follows and has to push the pieces aside.', 300, '{camera: {dist: 150, el: .3, az: .5}}'),
]
INTRO = 'A simulator and digital twin for underwater robots, survey boats and ships in a realistic sea.'

PAGE = '''<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>OceanTwin demo</title><meta name="description" content="@INTRO@">@CARD@
<link rel="icon" type="image/svg+xml" href="data:image/svg+xml;base64,@LOGO@">
<style>
@font-face{font-family:OceanTwin;src:url("data:font/woff;base64,@FONT@") format("woff")}
:root{color-scheme:dark;--ink:#ece7da;--dim:#a3a197;--plate:#16181a;--line:#33373a;--amber:#f0a52a}
*{box-sizing:border-box}body{margin:0;background:#0d1012;color:var(--ink);font:17px/1.5 OceanTwin,sans-serif}
main{max-width:1120px;margin:auto;padding:44px 20px 60px}header{display:grid;grid-template-columns:auto 1fr;gap:6px 18px;align-items:center;margin-bottom:34px}
header img{width:64px;height:64px;grid-row:span 2}h1{font-size:34px;font-weight:400;line-height:1.1;margin:0}header p{margin:0;color:var(--dim);max-width:62ch}
h2{font-size:21px;font-weight:400;margin:0 0 4px}a{color:inherit}a:focus-visible{outline:2px solid var(--amber);outline-offset:3px}
#scenes{display:grid;grid-template-columns:1fr 1fr;gap:20px}#scenes a{display:flex;flex-direction:column;background:var(--plate);border:1px solid var(--line);border-radius:3px;overflow:hidden;text-decoration:none}
#scenes a:hover{border-color:var(--amber)}#scenes a:first-child,#scenes a:last-child{grid-column:1/-1}#scenes img{display:block;width:100%;aspect-ratio:16/9;object-fit:cover}#scenes a:first-child img,#scenes a:last-child img{aspect-ratio:21/9}
#scenes div{padding:14px 18px 16px}#scenes p{margin:0;color:var(--dim)}#scenes small{color:var(--dim);font-size:14px;float:right;margin:5px 0 0 14px}
section{margin-top:44px;max-width:72ch}section p{margin:0 0 12px;color:var(--dim)}pre{background:var(--plate);border:1px solid var(--line);border-radius:3px;padding:14px 18px;overflow:auto;font:15px/1.6 ui-monospace,Consolas,monospace;margin:0 0 14px}
@media(max-width:700px){main{padding-top:26px}#scenes{grid-template-columns:1fr}#scenes a:first-child img,#scenes a:last-child img{aspect-ratio:16/9}h1{font-size:27px}header img{width:48px;height:48px}header p{grid-column:1/-1}header img{grid-row:auto}}
</style></head><body><main>
<header><img src="data:image/svg+xml;base64,@LOGO@" alt=""><h1>OceanTwin</h1><p>@INTRO@ Choose a run and look at it from all sides. Nothing has to be installed.</p></header>
<div id="scenes">
@SCENES@
</div>
<section><h2>What you see</h2><p>Each page is the replay of one simulated run. The waves in the picture are the waves that moved the vehicles. Drag to turn the view, scroll to come closer, and choose another vehicle in the list. The number at each run is the size of its page. A computer with a graphics chip shows it best.</p></section>
<section><h2>Run it on your computer</h2><p>Download the repository, open a terminal in its main folder and type:</p>
<pre>pip install -e oceantwin_core
oceantwin view rov_inspection</pre>
<p id="code" hidden><a>Code, guide and book on GitHub</a></p></section>
</main>
<script>
// On GitHub Pages the address of this page tells where the code is
const m = location.hostname.match(/^([^.]+)\\.github\\.io$/), code = document.getElementById('code');
if (m) { code.firstChild.href = 'https://github.com/' + m[1] + '/' + (location.pathname.split('/')[1] || location.hostname); code.hidden = false; }
</script></body></html>
'''


def run(*command):
    env = {**os.environ, 'OPENBLAS_NUM_THREADS': '1', 'PYTHONUTF8': '1',
           'PYTHONPATH': os.pathsep.join(filter(None, [str(ROOT / 'oceantwin_core'), os.environ.get('PYTHONPATH')]))}
    r = subprocess.run([sys.executable, *map(str, command)], cwd=ROOT, env=env, capture_output=True, text=True, encoding='utf-8')
    if r.returncode:
        raise RuntimeError(f'{command} failed:\n{r.stdout[-1000:]}\n{r.stderr[-3000:]}')


def make_scene(folder, name, scenario, title, text, time, camera):
    """The replay with a title of its own and a link back to the first page, and its picture."""
    page = folder / f'{name}.html'
    run('-m', 'oceantwin_core', 'view', scenario, '--output', page, '--no-browser')
    with tempfile.TemporaryDirectory() as temp:
        run('tools/capture.py', page, Path(temp, 'a.png'), '--time', time, '--size', '1280x720', '--bare', '--set', camera)
        Image.open(Path(temp, 'a.png')).convert('RGB').save(folder / f'{name}.jpg', quality=86, optimize=True)
    source = page.read_text(encoding='utf-8')
    size = f'{page.stat().st_size / 1e6:.0f} MB'
    for old, new in (
            ('<title>OceanTwin</title>', f'<title>{title} - OceanTwin</title><meta name="description" content="{html.escape(text)}">'),
            ('<h1 id="title"></h1>', f'<h1 id="title">Loading {size}</h1>'),  # the viewer writes the name of the scene over it
            ('<div id="brand">', '<a id="brand" href="index.html" title="All demo runs" style="color:inherit;text-decoration:none">'),
            ('OceanTwin</div>', 'OceanTwin</a>')):
        if source.count(old) != 1:
            raise RuntimeError(f'{old} is {source.count(old)} times in the page of the viewer, not once')
        source = source.replace(old, new)
    page.write_text(source, encoding='utf-8', newline='\n')
    print(f'{page.name}: {size}', flush=True)


def write_index(folder, url):
    cards = []
    for name, _, title, text, _, _ in SCENES:
        size = (folder / f'{name}.html').stat().st_size / 1e6
        cards.append(f'<a href="{name}.html"><img src="{name}.jpg" alt=""><div><small>{size:.0f} MB</small>'
                     f'<h2>{html.escape(title)}</h2><p>{html.escape(text)}</p></div></a>')
    card = ''
    if url:
        url = html.escape(url.rstrip('/') + '/')
        card = (f'\n<meta property="og:title" content="OceanTwin"><meta property="og:description" content="{INTRO}">'
                f'<meta property="og:url" content="{url}"><meta property="og:image" content="{url}{SCENES[0][0]}.jpg">'
                '<meta name="twitter:card" content="summary_large_image">')
    page = PAGE
    for key, value in (('INTRO', INTRO), ('CARD', card), ('SCENES', '\n'.join(cards)),
                       ('LOGO', base64.b64encode((ROOT / 'media' / 'logo_dark.svg').read_bytes()).decode()),
                       ('FONT', base64.b64encode((VIEWER / 'oceantwin.woff').read_bytes()).decode())):
        page = page.replace(f'@{key}@', value)
    (folder / 'index.html').write_text(page, encoding='utf-8', newline='\n')
    (folder / '.nojekyll').write_text('')  # GitHub shall send the files as they are


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--output', type=Path, default=ROOT / 'docs')
    p.add_argument('--url', help='address of the page')
    p.add_argument('--page-only', action='store_true', help='keep the replays')
    a = p.parse_args()
    folder = a.output.resolve()
    folder.mkdir(parents=True, exist_ok=True)
    if not a.page_only:
        with ThreadPoolExecutor(len(SCENES)) as pool:
            for job in [pool.submit(make_scene, folder, *s) for s in SCENES]:
                job.result()
    write_index(folder, a.url)
    print(f'open {folder / "index.html"}')


if __name__ == '__main__':
    main()
