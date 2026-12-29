"""The imaging sonar in a basin, straight ways only and with mirrors. Run: python make_sonar.py"""
from style import *
from matplotlib.patches import Rectangle
from oceantwin_core import echo
from oceantwin_core.instruments import DEFAULTS
from oceantwin_core.world import Solids, World


def box(center, size):
    return {'shape': 'box', 'center': center, 'size': size, 'yaw': 0.0, 'pitch': 0.0}


basin = World(5.0)  # 18 m wide and 5 m deep, the end wall 12.5 m ahead of the sonar
basin.solids = Solids([box([13.0, 0, 2.5], [1, 20, 8]), box([4, 9.5, 2.5], [20, 1, 8]), box([4, -9.5, 2.5], [20, 1, 8]),
                       {'shape': 'cylinder', 'a': [8, 3.5, -1], 'b': [8, 3.5, 5], 'radius': 0.25, 'top': 0.25}])
f, axes = fig(52, 2)
for ax, mirror, title in zip(axes, (False, {}), ('Straight ways only', 'With mirrors')):
    s = {**DEFAULTS['imaging_sonar'], 'max_range': 20.0, 'tilt': 5.0, 'mirror': mirror}
    p = echo.ImagingSonar(s).ping(basin, None, np.array([0.0, 0.0, 2.0]), np.eye(3), 3.0, 0.1, np.random.default_rng(1), 1.0, (0.0, 0.04))
    image = echo.as_fan(p, 900, -50.0, -8.0)
    half = image.shape[1] / 900 * 20 / 2
    rgb = echo.copper(image)
    y, x = np.mgrid[0:900, 0:image.shape[1]]
    x, y = (x + 0.5) / 900 * 20 - half, 20 - (y + 0.5) / 900 * 20
    outside = (np.hypot(x, y) > 20.0) | (np.abs(np.arctan2(x, y)) > np.radians(65.0))
    rgb = np.where(outside[..., None], 255, rgb).astype(np.uint8)
    ax.imshow(rgb, extent=(-half, half, 0, 20), interpolation='antialiased')
    ax.set(title=title, xlabel='to the side (m)', xticks=range(-15, 16, 5), yticks=range(0, 21, 5), xlim=(-half, half), ylim=(0, 20.3))
    ax.grid(False)
axes[0].set_ylabel('ahead (m)')
def arrow(ax, text, at, to, color=INK):
    ax.annotate(text, to, at, arrowprops=dict(arrowstyle='-', color='#b9c2c9' if color == 'white' else SOFT, lw=0.7, shrinkA=1, shrinkB=1), color=color, fontsize=7.6,
                ha='center', va='center')
arrow(axes[0], 'post', (0.0, 4.5), (3.3, 7.9), 'white')
arrow(axes[0], 'end wall', (-15.0, 18.6), (-6.0, 12.6))
arrow(axes[1], 'flash', (0.0, 5.0), (0.0, 12.0), 'white')
arrow(axes[1], 'corner', (-15.4, 18.6), (-9.2, 12.9))
arrow(axes[1], 'ghosts', (15.4, 18.6), (6.2, 18.6))
save(f, 'sonar_ghosts')
