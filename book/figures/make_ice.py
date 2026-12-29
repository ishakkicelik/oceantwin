"""Figures and numbers of the chapter on sea ice. Run: python make_ice.py (about two minutes, the circles need most of it), or
python make_ice.py spray for the last figure alone"""
import csv
import sys
from concurrent.futures import ProcessPoolExecutor
from math import radians, sqrt

from style import *
from oceantwin_core.floes import floe_resistance
from oceantwin_core.ice import Ice, Sheet, lindqvist
from oceantwin_core.icing import PPR, RATES, Icing, icing_rate
from oceantwin_core.ocean import Ocean
from oceantwin_core.scenario import load_scenario
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_vehicle

ICE = dict(length=120.0, beam=23.8, draft=8.5, stem=22.0, entrance=23.3)


def balance(ship, thickness):
    """Speed in m/s at which the thrust at full power is the resistance in the water and in the ice."""
    low, high = 0.0, 12.0
    free = lambda u: ship.thrust(1.0, u) * ship.pull - ship.surge_resistance(u) - sum(lindqvist(thickness, u, **ICE))
    if free(1e-3) < 0.0:
        return 0.0
    for _ in range(50):
        u = 0.5 * (low + high)
        low, high = (u, high) if free(u) > 0.0 else (low, u)
    return low


def circle(thickness, cell=1.0, dt=0.1):
    """Diameter of the circle in ship lengths with full rudder and full power."""
    ocean = Ocean.from_config({'ice': {'areas': [[[-400, -400], [1700, -400], [1700, 1900], [-400, 1900]]], 'thickness': thickness, 'cell': cell}})
    s = Simulator(load_vehicle('nivalis'), ocean, dt, velocity=(3, 0, 0, 0, 0, 0))
    ocean.ice.start[ocean.ice._range(-70, 70, 0), ocean.ice._range(-13, 13, 1)] = -1.0
    s.reset()
    s.vehicle.lag.state = np.full(2, 150.0)
    way = []
    while s.t < 2600:
        s.step([150, 150, radians(35)])
        if s.euler[2] > radians(70):
            way.append(s.position[:2].copy())
        if s.euler[2] > radians(165) or s.euler[2] < 0.0:
            break
    p = np.array(way)
    a, b, c = np.linalg.lstsq(np.column_stack([p, np.ones(len(p))]), -(p ** 2).sum(1), rcond=None)[0]
    return 2 * sqrt(a * a / 4 + b * b / 4 - c) / 120.0


def spray():
    """Ice from spray: the growth against the cases in the open ocean, and the righting arm of ARTEMIS 56 with ice."""
    with open(HERE.parents[1] / 'oceantwin_core' / 'test' / 'data' / 'spray_ice_cases.csv', encoding='utf-8') as file:
        rows = [r for r in csv.reader(file) if not r[0].startswith('#') and r[12] in ('o', 'ol', 'so')]
    x = np.array([[float(v) for v in r[:12]] for r in rows])
    ppr = np.maximum(x[:, 7], x[:, 8]) * (-1.8 - x[:, 5]) / (1.0 + 0.3 * (x[:, 6] + 1.8))
    rate = 0.5 * (x[:, 10] + x[:, 11]) / np.array([3.0 if r[12] == 'so' else 1.0 for r in rows])
    f, ax = fig(62, 2)
    ax[0].plot(ppr, rate, 'o', color=ORANGE, ms=3.6, mec='white', mew=0.5, label='measured')
    ax[0].plot([*PPR, 130], [*RATES, RATES[-1]], color=BLUE, label='program')
    ax[0].set(title='Growth of the ice (cm/h)', xlabel='predictor P (m °C/s)', xlim=(0, 130), ylim=(0, max(rate) * 1.05)); ax[0].legend(loc='upper left')
    print('cases', len(rows), 'sum of the program over measured', round(float(icing_rate(np.maximum(x[:, 7], x[:, 8]), x[:, 5], x[:, 6]).sum() / rate.sum()), 2))
    v, sea = load_vehicle('artemis'), Ocean.from_config(load_scenario('spray_ice')['ocean'], 1)
    a = np.arange(0.0, 71.0)
    for hours, color, at in ((0, AQUA, 48), (3, BLUE, 44), (6, YELLOW, 38), (9, ORANGE, 33), (12, INK, 20)):
        s = Simulator(v, sea, 0.04, attitude=(0.0, 0.0, radians(20)), icing={'hours': hours} if hours else None)
        ice = s.icing
        arm = np.array([(v.mass * v.righting_arm(radians(q)) + ice.mass * ice.place[2] * np.sin(radians(q))) / (v.mass + ice.mass) for q in a])
        ax[1].plot(a, np.where(arm > -0.02, arm, np.nan), color=color)
        label(ax[1], at + 1.5, arm[at] + 0.02, f'{hours} h' if hours else 'no ice')
        print(f'{hours} h: {ice.thickness:.1f} cm, {ice.mass / 1e3:.0f} t, {100 * ice.mass / v.mass:.1f} %, {100 * s.position[2]:.0f} cm deeper, gm {ice.gm:.2f} m, '
              f'largest arm {arm.max():.2f} m, no arm beyond {next((int(q) for q, y in zip(a, arm) if q > 5 and y < 0), 0)} deg')
    ax[1].axhline(0, color=INK, lw=0.6)
    ax[1].set(title='Righting arm of ARTEMIS 56 (m)', xlabel='heel (°)', xlim=(0, 70), ylim=(-0.02, 0.6))
    save(f, 'ice_spray')


if __name__ == '__main__':
    spray()
    if 'spray' in sys.argv:
        sys.exit()
    ship = load_vehicle('nivalis')

    # ---- resistance and speed in level ice
    f, ax = fig(60, 2)
    u = np.linspace(0.01, 8.0, 120)
    for h, color in ((0.5, AQUA), (1.0, BLUE), (1.5, ORANGE)):
        r = np.array([sum(lindqvist(h, x, **ICE)) for x in u]) / 1e3
        ax[0].plot(u, np.where(r < 2250, r, np.nan), color=color)
        k = np.argmin(np.abs(r - 2050)) if r[-1] > 2050 else -1
        ax[0].text(u[k] - 0.1, min(r[k], 2050) + 30, f'{h} m', color=INK, fontsize=7.8, ha='right')
    push = np.array([ship.thrust(1.0, x) * ship.pull - ship.surge_resistance(x) for x in u]) / 1e3
    ax[0].plot(u, push, color=INK, dashes=(5, 3)); label(ax[0], 7.9, 430, 'push that is left', ha='right')
    ax[0].set(title='Resistance of the ice (kN)', xlabel='speed (m/s)', xlim=(0, 8), ylim=(0, 2300))
    H = np.linspace(0.0, 2.2, 90)
    V = np.array([balance(ship, h) for h in H])
    ax[1].plot(H, V, color=BLUE)
    ax[1].set(title='Speed of NIVALIS with full power (m/s)', xlabel='thickness of the ice (m)', xlim=(0, 2.2), ylim=(0, 10))
    save(f, 'ice_level')
    for h in (0.0, 0.3, 0.5, 0.7, 0.8, 1.0, 1.5, 1.8, 2.0, 2.2):
        print('thickness', h, 'speed', round(balance(ship, h), 2), 'breaking and pushing down at 3 m/s in kN', [round(x / 1e3) for x in lindqvist(h, 3.0, **ICE)])

    # ---- turning circles. The bars are the measured ranges of figure 9 in Riska (2010), read from the print
    f, ax = fig(60)
    H = [0.45, 0.6, 0.7, 0.8, 0.95, 1.1, 1.25, 1.4]
    with ProcessPoolExecutor(8) as pool:
        D = list(pool.map(circle, H))
    print('circles', dict(zip(H, np.round(D, 1))))
    for h, a, b in ((0.45, 5, 5), (0.7, 4, 9), (0.95, 11, 12), (1.375, 13, 17)):
        ax.plot([h, h], [a - 0.12, b + 0.12], color=ORANGE, lw=5, solid_capstyle='butt', label='Healy, measured' if h == 0.45 else None)
    ax.plot([0.6, 0.7], [4.3, 5.0], 's', color=AQUA, ms=5, mec='white', mew=0.6, label='Kontio, measured')
    ax.plot(H, D, 'o-', color=BLUE, ms=4, mec='white', mew=0.6, label='NIVALIS, computed')
    ax.set(title='Diameter of the turning circle / ship length', xlabel='thickness of the ice (m)', xlim=(0.35, 1.5), ylim=(0, 18)); ax.legend(loc='upper left')
    save(f, 'ice_turn')

    # ---- waves between floes, and the waves that break a whole sheet
    f, ax = fig(58, 2)
    x = np.linspace(0, 10, 200)
    for T, i in ((3, 26), (4, 55), (6, 90), (10, 110)):
        k = Sheet.damping(2 * np.pi / T)
        ax[0].plot(x, np.exp(-k * 1e3 * x), color={3: ORANGE, 4: YELLOW, 6: AQUA, 10: BLUE}[T])
        label(ax[0], x[i] + 0.2, np.exp(-k * 1e3 * x[i]) + 0.05, f'{T} s')
        print('period', T, 'half after', round(np.log(2) / k), 'm')
    ax[0].set(title='Wave height between floes / height outside', xlabel='way in the ice (km)', xlim=(0, 10), ylim=(0, 1.05))
    for h, color in ((0.4, AQUA), (0.7, BLUE), (1.5, ORANGE)):
        ice = Ice([[[0, 0], [1, 0], [1, 1]]], h)
        first = 2 * np.pi / np.sqrt(9.81 / ice.stiff)
        T = np.linspace(first * 1.001, 16, 80)
        height = np.array([2 * np.sqrt(2) * ice.strength / ice.bending(1.0, 2 * np.pi / q) for q in T])
        ax[1].plot(T, np.where(height < 2.95, height, np.nan), color=color)
        k = np.argmin(np.abs(height - {0.4: 2.5, 0.7: 2.0, 1.5: 1.2}[h]))
        label(ax[1], T[k] + (-0.2 if h < 0.5 else 0.3), height[k], f'{h} m', ha='right' if h < 0.5 else 'left')
        print('ice', h, 'length', round(ice.stiff, 1), 'waves longer than', round(2 * np.pi * ice.stiff), 'm or', round(first, 1), 's; height that breaks it at 8, 10, 14 s',
              [round(float(np.interp(q, T, height)), 2) for q in (8, 10, 14)])
    ax[1].set(title='Significant height that breaks whole ice (m)', xlabel='period (s)', xlim=(4, 16), ylim=(0, 3))
    save(f, 'ice_waves')
    for u in (2, 4, 6):
        print('pieces of 3 m in ice of 0.7 m at', u, 'm/s:', round(floe_resistance(0.7, 3.0, 0.6, u, 120.0, 23.8, 22.0, 23.3) / 1e3, 1), 'kN')
