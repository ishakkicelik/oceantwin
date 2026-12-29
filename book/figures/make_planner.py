"""One moment of the planner: the 500 ways, what they cost and how much each one counts. Run: python make_planner.py"""
from style import *
from oceantwin_core import mppi
from oceantwin_core.scenario import load_scenario, run_scenario

MOMENT = 26.0  # s
kept = {}


class Watched(mppi.Mppi):
    """The planner, with a copy of its numbers at one moment."""

    def _cost(self, ways, courses, speeds, start, path, goal, ships):
        cost, hit = super()._cost(ways, courses, speeds, start, path, goal, ships)
        if len(ways) > 1 and self.t >= MOMENT and not kept:
            kept.update(t=self.t, ways=ways.copy(), cost=cost.copy(), hit=hit.copy(), start=start[0].copy(), chart=self.chart, last=self.plan.copy(), planner=self)
        return cost, hit

    def update(self, *a, **k):
        before = bool(kept)
        said = super().update(*a, **k)
        if kept and not before:
            kept['way'] = self.way.copy()
        return said


mppi.Mppi = Watched
from oceantwin_core import agent  # noqa: E402
if hasattr(agent, 'Mppi'):
    agent.Mppi = Watched
c = load_scenario('find_a_way')
c['duration'] = MOMENT + 1.0
run_scenario(c)

p, ways, cost, hit = kept['planner'], kept['ways'], kept['cost'], kept['hit']
w = np.exp(-(cost - cost.min()) / p.temperature); w /= w.sum()
order = np.argsort(-w)
most = np.searchsorted(np.cumsum(w[order]), 0.95) + 1
print('t %.2f' % kept['t'], 'ways', len(w), 'hit', hit.sum(), 'cost', cost.min(), np.median(cost), cost.max(), 'plans with 95 %% of the weight: %d, largest weight %.3f' % (most, w.max()))

f, ax = fig(80, 2, gridspec_kw={'width_ratios': [1.0, 1.0]})
a = ax[0]
start = np.broadcast_to(kept['start'], (len(ways), 1, 2))
lines = np.concatenate([start, ways], 1)
for bad, color, z in ((True, ORANGE, 2), (False, BLUE, 3)):
    for k in np.flatnonzero(hit == bad):
        a.plot(lines[k, :, 1], lines[k, :, 0], color=color, lw=0.35, alpha=0.4, zorder=z)
for pier in c['world']['structures']:
    if pier['type'] == 'pier':
        a.plot([pier['from'][1], pier['to'][1]], [pier['from'][0], pier['to'][0]], color='#5c666f', lw=4.2, solid_capstyle='butt', zorder=4)
a.plot(kept['way'][:, 1], kept['way'][:, 0], color=INK, lw=1.8, zorder=5)
a.plot(kept['start'][1], kept['start'][0], 'o', color=INK, ms=4, zorder=6)
label(a, 3.5, kept['start'][0] - 1.5, 'boat')
a.set(aspect='equal', xlim=(-44, 44), ylim=(24, 100), xlabel='east (m)', ylabel='north (m)', title='500 ways')
a = ax[1]
bins = np.logspace(np.log10(cost.min() * 0.95), np.log10(cost.max() * 1.05), 30)
a.hist([cost[~hit], cost[hit]], bins=bins, stacked=True, color=[BLUE, ORANGE], rwidth=0.86)
a.set(xscale='log', xlabel='cost', ylabel='number of ways', title='What they cost')
a.set_xticks([1, 3, 10, 30], ['1', '3', '10', '30']); a.minorticks_off()
label(a, 3.2, 83, 'free', ha='center'); label(a, 40, 54, 'hits something', ha='center')
a.set_ylim(0, 88)
if os.environ.get('LOOK'):
    f.savefig(os.environ['LOOK'], dpi=170)
save(f, 'planner_moment')
