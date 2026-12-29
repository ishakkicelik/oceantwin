"""Figures of part 1: the parts of the program and the axes. Run: python make_idea.py [names]"""
from style import *
from matplotlib.patches import FancyBboxPatch, Polygon

want = sys.argv[1:]
def on(name): return not want or name in want


def box(ax, x, y, w, h, head, text='', fill='#ffffff', edge=NAVY, ink=INK):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0,rounding_size=1.6', fc=fill, ec=edge, lw=0.9))
    n = text.count('\n') + 1 if text else 0
    ax.text(x + w / 2, y + h / 2 + 1.55 * n, head, ha='center', va='center', fontsize=8.6, fontweight='semibold', color=ink)
    if text:
        ax.text(x + w / 2, y + h / 2 - 1.9, text, ha='center', va='center', fontsize=7.4, color=ink if ink != INK else SOFT, linespacing=1.25)


def arrow(ax, *points, text='', at=None, color=INK, ha='center', dash=False):
    p = np.array(points, float)
    if len(p) > 2:
        ax.plot(p[:-1, 0], p[:-1, 1], color=color, lw=1, solid_capstyle='butt', ls=(0, (4, 2.5)) if dash else '-')
    ax.annotate('', p[-1], p[-2], arrowprops={'arrowstyle': '-|>', 'color': color, 'lw': 1, 'mutation_scale': 8, 'shrinkA': 0, 'shrinkB': 0, 'ls': (0, (4, 2.5)) if dash else '-'})
    if text:
        ax.text(*at, text, ha=ha, va='center', fontsize=7.4, color=INK, zorder=6, bbox={'fc': 'white', 'ec': 'none', 'pad': 0.8})


if on('parts'):
    f = plt.figure(figsize=(133 / 25.4, 104 / 25.4), layout='none'); ax = f.add_axes([0, 0, 1, 1]); ax.set(xlim=(0, 133), ylim=(0, 104)); ax.axis('off')
    box(ax, 40, 91, 53, 11, 'Scenario', 'one YAML file', fill=NAVY, ink='#ffffff')
    box(ax, 1, 66, 58, 16, 'World and sea', 'wind, waves, current, tide,\ncoast, seabed, structures', fill='#e6f0f8')
    box(ax, 74, 66, 58, 16, 'Vehicle', 'forces, actuators, motion\nevery 0.02 s', fill='#e6f0f8')
    box(ax, 74, 41, 58, 13, 'Sensors', 'own rate, noise, gaps')
    box(ax, 1, 41, 58, 13, 'Navigation', 'truth or Kalman filter')
    box(ax, 1, 20, 58, 13, 'Mission, guidance, control', 'every 0.05 s')
    box(ax, 74, 20, 58, 13, 'Digital twin', 'losses, current, forecast', edge='#a81f63')
    box(ax, 1, 1, 131, 10, 'Files and numbers  ·  Browser  ·  ROS 2  ·  Gazebo', fill='#f3f5f7', edge=SOFT)
    arrow(ax, (52, 91), (52, 86.5), (30, 86.5), (30, 82)); arrow(ax, (81, 91), (81, 86.5), (103, 86.5), (103, 82))
    arrow(ax, (59, 76.5), (74, 76.5), text='loads', at=(66.5, 78.6)); arrow(ax, (74, 70.5), (59, 70.5), text='wake', at=(66.5, 72.6))
    arrow(ax, (103, 66), (103, 54), text='true state', at=(105, 60), ha='left')
    arrow(ax, (74, 47.5), (59, 47.5), text='readings', at=(66.5, 49.6))
    arrow(ax, (30, 41), (30, 33), text='estimated state', at=(28, 37), ha='right')
    arrow(ax, (59, 28), (66.5, 28), (66.5, 60), (88, 60), (88, 66), text='commands', at=(77, 62.1))
    arrow(ax, (66.5, 28), (74, 28)); ax.plot(66.5, 28, 'o', ms=3, color=INK); arrow(ax, (44, 41), (44, 37), (86, 37), (86, 33))
    arrow(ax, (74, 23), (59, 23), text='losses', at=(66.5, 25.1), color='#a81f63')
    arrow(ax, (30, 20), (30, 11)); arrow(ax, (103, 20), (103, 11))
    f.savefig(HERE / 'idea_parts.svg'); plt.close(f); print('   idea_parts')

if on('axes'):
    f, axes = fig(60, 2)
    def ship(ax, yaw):
        a = np.radians(yaw); h = np.array([[1.25, 0], [0.7, 0.33], [-0.95, 0.33], [-0.95, -0.33], [0.7, -0.33]])
        e, n = h[:, 0] * np.sin(a) + h[:, 1] * np.cos(a), h[:, 0] * np.cos(a) - h[:, 1] * np.sin(a)
        ax.add_patch(Polygon(np.column_stack([e, n]), closed=True, fc='#cce3fd', ec=NAVY, lw=1)); return a
    def ray(ax, start, end, name, c, ha='left', dx=0.12, dy=0.0):
        ax.annotate('', end, start, arrowprops={'arrowstyle': '-|>', 'color': c, 'lw': 1.4, 'mutation_scale': 9, 'shrinkA': 0, 'shrinkB': 0}); label(ax, end[0] + dx, end[1] + dy, name, ha=ha)
    for ax, title in zip(axes, ('Inside the program: NED and FRD', 'ROS 2: ENU and FLU')):
        a = ship(ax, 50); ax.set(title=title, xlim=(-3.1, 3.4), ylim=(-2.3, 2.9), aspect='equal'); ax.axis('off'); s, c = np.sin(a), np.cos(a)
        o = np.array([-2.7, -1.9])
        if ax is axes[0]:
            ray(ax, o, o + [0, 1.5], 'north', SOFT); ray(ax, o, o + [1.5, 0], 'east', SOFT); ax.plot(*o, 'o', ms=7, mfc='white', mec=SOFT); ax.plot(*o, 'x', ms=4, color=SOFT); label(ax, o[0] + 0.25, o[1] + 0.32, 'down')
            ray(ax, (0, 0), (2.1 * s, 2.1 * c), 'x forward', BLUE); ray(ax, (0, 0), (1.5 * c, -1.5 * s), 'y starboard', ORANGE)
            ax.plot(0, 0, 'o', ms=8, mfc='white', mec=AQUA, mew=1.4); ax.plot(0, 0, 'x', ms=4.5, color=AQUA); label(ax, -0.25, 0.36, 'z down', ha='right')
            t = np.linspace(0, a, 30); ax.plot([0, 0], [0, 2.5], color=SOFT, lw=0.7, ls=(0, (6, 4))); ax.plot(1.9 * np.sin(t), 1.9 * np.cos(t), color=SOFT, lw=0.9); label(ax, 0.62, 2.12, 'heading ψ')
        else:
            ray(ax, o, o + [0, 1.5], 'north (y)', SOFT); ray(ax, o, o + [1.5, 0], 'east (x)', SOFT); ax.plot(*o, 'o', ms=7, mfc='white', mec=SOFT); ax.plot(*o, 'o', ms=2.5, color=SOFT); label(ax, o[0] + 0.25, o[1] + 0.32, 'up')
            ray(ax, (0, 0), (2.1 * s, 2.1 * c), 'x forward', BLUE); ray(ax, (0, 0), (-1.5 * c, 1.5 * s), 'y port', ORANGE, ha='right', dx=-0.12)
            ax.plot(0, 0, 'o', ms=8, mfc='white', mec=AQUA, mew=1.4); ax.plot(0, 0, 'o', ms=2.8, color=AQUA); label(ax, 0.1, -0.45, 'z up')
            t = np.linspace(0, np.pi / 2 - a, 30); ax.plot([0, 2.7], [0, 0], color=SOFT, lw=0.7, ls=(0, (6, 4))); ax.plot(1.75 * np.cos(t), 1.75 * np.sin(t), color=SOFT, lw=0.9); label(ax, 1.85, 0.45, 'yaw')
    save(f, 'idea_axes')
