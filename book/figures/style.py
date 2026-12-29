"""Common look of all figures. One figure is 133 mm wide, the width of the text."""
import os
import sys
from pathlib import Path

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
CORE = HERE.parents[1] / 'oceantwin_core'
sys.path.insert(0, str(CORE))

import matplotlib  # noqa: E402

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib import font_manager  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

for f in Path(r'C:\Windows\Fonts').glob('SourceSansPro-*.ttf'):
    font_manager.fontManager.addfont(str(f))

INK, SOFT, GRID, AXIS = '#191919', '#5c666f', '#e4e8eb', '#b9c2c9'
BLUE, ORANGE, AQUA, YELLOW, MAGENTA, GREEN, VIOLET, RED = '#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647'
SERIES = [BLUE, ORANGE, AQUA, YELLOW]
NAVY = '#10324b'
SEQ = LinearSegmentedColormap.from_list('blue', ['#ffffff', '#cce3fd', '#9dc8f7', '#6aabf1', '#338ced', '#2370cd', '#1757ac', '#0e3d7e'])
DIV = LinearSegmentedColormap.from_list('blue_red', ['#0f4a96', '#338ced', '#9dc8f7', '#efefef', '#f6b1a6', '#ec4647', '#9d1f22'])

plt.rcParams.update({
    'font.family': ['Source Sans Pro', 'Segoe UI'], 'font.size': 8.2, 'svg.fonttype': 'none', 'axes.titlesize': 8.6, 'axes.titleweight': 'semibold', 'axes.titlelocation': 'left',
    'axes.titlecolor': INK, 'axes.labelsize': 8.2, 'axes.labelcolor': SOFT, 'xtick.labelsize': 7.8, 'ytick.labelsize': 7.8, 'xtick.color': AXIS, 'ytick.color': AXIS,
    'xtick.labelcolor': SOFT, 'ytick.labelcolor': SOFT, 'axes.edgecolor': AXIS, 'axes.linewidth': 0.6, 'xtick.major.width': 0.6, 'ytick.major.width': 0.6,
    'xtick.major.size': 2.5, 'ytick.major.size': 2.5, 'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.5, 'axes.axisbelow': True, 'axes.spines.top': False,
    'axes.spines.right': False, 'lines.linewidth': 1.5, 'lines.solid_capstyle': 'round', 'legend.frameon': False, 'legend.fontsize': 7.8, 'legend.labelcolor': INK,
    'axes.prop_cycle': matplotlib.cycler(color=[BLUE, ORANGE, AQUA, YELLOW, MAGENTA, GREEN, VIOLET, RED]), 'figure.constrained_layout.use': True, 'savefig.transparent': False,
    'mathtext.fontset': 'custom', 'mathtext.rm': 'Source Sans Pro', 'mathtext.it': 'Source Sans Pro:italic', 'mathtext.bf': 'Source Sans Pro:bold'})


def fig(height, columns=1, rows=1, width=133, **more):
    """A figure with the size in mm."""
    return plt.subplots(rows, columns, figsize=(width / 25.4, height / 25.4), **more)


def save(f, name, dpi=300, **more):
    f.savefig(HERE / f'{name}.svg', dpi=dpi, **more)
    plt.close(f)
    print('  ', name)


def picture(f, name, dpi=300, **more):
    """For figures with very many points."""
    f.savefig(HERE / f'{name}.png', dpi=dpi, **more)
    plt.close(f)
    print('  ', name)


def label(ax, x, y, text, **more):
    return ax.text(x, y, text, **{'color': INK, 'fontsize': 7.8, 'va': 'center', **more})
