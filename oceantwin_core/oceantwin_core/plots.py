"""Figures of a run. Needs matplotlib."""
import numpy as np

COLORS = ('#257de0', '#f47230', '#00b894')  # one color for each vehicle, up to three
INK, MUTED, GRID = '#191919', '#666666', '#e4e4e4'


def _style(ax, x, y, title):
    ax.set_title(title, loc='left', fontsize=10, color=INK)
    ax.set_xlabel(x, fontsize=8.5, color=MUTED)
    ax.set_ylabel(y, fontsize=8.5, color=MUTED)
    ax.tick_params(labelsize=8, colors=MUTED, length=0)
    ax.grid(color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)
    for side in ax.spines.values():
        side.set_visible(False)


def _colors(names):
    if len(names) > len(COLORS):
        raise ValueError(f'a figure shows at most {len(COLORS)} vehicles, choose them with vehicles=[...]')
    return dict(zip(names, COLORS))


def plot_run(result, vehicles=None, path=None):
    """Track, depth, speed and actuator condition. Saves the figure when path is given."""
    from matplotlib.figure import Figure
    names = list(vehicles or result.vehicles)
    colors = _colors(names)
    twin = [n for n in names if 'loss' in result.vehicles[n]]
    fig = Figure(figsize=(10.5, 6.6), dpi=130, layout='constrained')
    grid = fig.add_gridspec(3 if twin else 2, 2, width_ratios=[1.25, 1])
    ax = fig.add_subplot(grid[:, 0])
    for n in names:
        a, d = result.agents[n], result.vehicles[n]
        if a.path is not None:
            ax.plot(a.path[:, 1], a.path[:, 0], '--', color='#a8a8a8', linewidth=1.2, zorder=1)
        ax.plot(d['position'][:, 1], d['position'][:, 0], color=colors[n], linewidth=2, label=n)
        ax.plot(*d['position'][-1, [1, 0]], 'o', color=colors[n], markersize=8, markeredgecolor='white',
                markeredgewidth=1.5)
    ax.plot([], [], '--', color='#a8a8a8', linewidth=1.2, label='planned path')
    ax.set_aspect('equal', adjustable='datalim')
    ax.legend(frameon=False, fontsize=8.5, labelcolor=INK)
    _style(ax, 'East (m)', 'North (m)', 'Track')

    ax = fig.add_subplot(grid[0, 1])
    for n in names:
        ax.plot(result.vehicles[n]['time'], result.vehicles[n]['position'][:, 2], color=colors[n], linewidth=1.6)
    ax.invert_yaxis()
    _style(ax, '', 'Depth (m)', 'Depth')
    ax = fig.add_subplot(grid[1, 1])
    for n in names:
        d = result.vehicles[n]
        ax.plot(d['time'], np.linalg.norm(d['nu'][:, :3], axis=1), color=colors[n], linewidth=1.6)
    _style(ax, '' if twin else 'Time (s)', 'Speed (m/s)', 'Speed over ground')
    if twin:
        ax = fig.add_subplot(grid[2, 1])
        for n in twin:
            d, a = result.vehicles[n], result.agents[n]
            for i, label in enumerate(a.sim.vehicle.command_names):
                found = i in a.detected
                ax.plot(d['time'], 100 * d['loss'][:, i], color=colors[n] if found else '#bdbdbd',
                        linewidth=2 if found else 1, zorder=3 if found else 2)
                if found:
                    t = a.detected[i]
                    y = 100 * np.interp(t, d['time'], d['loss'][:, i])
                    ax.plot(t, y, 'o', color=colors[n], markersize=8, markeredgecolor='white', zorder=4)
                    ax.annotate(f'{label} confirmed\nat {t:.0f} s', (t, y), xytext=(10, -4),
                                textcoords='offset points', fontsize=8, color=INK, va='top')
        ax.set_ylim(-25, 110)
        _style(ax, 'Time (s)', 'Loss (%)', 'Actuator loss estimated by the digital twin')
    fig.suptitle(result.name.replace('_', ' '), x=0.01, ha='left', fontsize=12, color=INK)
    if path is not None:
        fig.savefig(path, facecolor='white')
    return fig
