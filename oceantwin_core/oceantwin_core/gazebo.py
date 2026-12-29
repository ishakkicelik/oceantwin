"""Writes a scenario as a world for Gazebo Harmonic: sky, sea, ground, structures and vehicles.

    oceantwin gazebo harbor_passage -o my_world

The world needs the plugins of the package oceantwin_gazebo. They move the vehicles to the poses that the
simulator computes, and they draw the sea from the same wave components that act on the vehicles.
Axes in Gazebo: x east, y north, z up.
"""
import io
import json
import re
import struct
import warnings
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from . import rig
from .cache import kept
from .frames import euler_from_rotation
from .mesh import ground_grid, material_of, srgb, triangles_of
from .scenario import build_scenario, load_scenario
from .view import FOLDER as VIEWER
from .view import _vehicle
from .wake import POINTS

ASSETS = Path(__file__).parent / 'gazebo_assets'
TILES = (53.0, 19.0, 7.1, 2.63)          # m, size of the textures with the short waves
BANDS = (0.0, 1.6, 5.0, 18.0, 1e9)       # rad/m, waves in each of them
MOST_SHIPS = 12
CLOUDS = 260  # clouds of drops at the bow of each ship
LAYERS = 32  # of the water around a camera below the surface
MOST_LAMPS = 8  # that light the picture at the same time, those near a camera go first
SHADERS = [f'{name}.{kind}.glsl' for name in ('sea', 'spray', 'deck', 'water', 'seabed', 'solid') for kind in ('vert', 'frag')]

# ---------------------------------------------------------------- images


def _dds(path, levels, code, cube=False):
    """Texture file. levels: arrays (faces, height, width, 4), each one half as large as the one before.

    code: number of the DXGI format. 0 stands for 8 bits per channel, written the old way, because OGRE does not open 28.
    """
    faces, h, w, _ = levels[0].shape
    flags = 0x1 | 0x2 | 0x4 | 0x8 | 0x1000 | (0x20000 if len(levels) > 1 else 0)
    pitch = levels[0][0, 0].nbytes
    head = struct.pack('<7I44x', 124, flags, h, w, pitch, 1, len(levels))
    if code:
        head += struct.pack('<2I4s5I', 32, 0x4, b'DX10', 0, 0, 0, 0, 0)
    else:
        head += struct.pack('<2I4s5I', 32, 0x41, bytes(4), 32, 0xFF, 0xFF00, 0xFF0000, 0xFF000000)
    head += struct.pack('<5I', 0x1000 | (0x400008 if len(levels) > 1 else 0) | (0x8 if cube else 0), 0xFE00 if cube else 0, 0, 0, 0)
    if code:
        head += struct.pack('<5I', code, 3, 4 if cube else 0, 1, 0)
    with open(path, 'wb') as f:
        f.write(b'DDS ' + head)
        for face in range(faces):
            for level in levels:
                f.write(level[face].tobytes())


def _smaller(a):
    return 0.25 * (a[:, ::2, ::2] + a[:, 1::2, ::2] + a[:, ::2, 1::2] + a[:, 1::2, 1::2])


def _chain(a):
    out = [a]
    while out[-1].shape[1] > 1:
        out.append(_smaller(out[-1]))
    return out


def _half(levels):
    return [np.clip(a, -65000.0, 65000.0).astype('<f2') for a in levels]


_A = np.array([[.842479062253094, .0423282422610123, .0423756549057051], [.0784335999999992, .878468636469772, .0784336],
               [.0792237451477643, .0791661274605434, .879142973793104]])
_B = np.array([[1.19687900512017, -.0528968517574562, -.0529716355144438], [-.0980208811401368, 1.15190312990417, -.0980434501171241],
               [-.0990297440797205, -.0989611768448433, 1.15107367264116]])
_LUM = np.array([.2126, .7152, .0722])


def _curve(c):
    d, e = c * c, c ** 4
    return 15.5 * e * d - 40.14 * e * c + 31.96 * e - 6.868 * d * c + .4298 * d + .1191 * c - .00232


def display(light):
    """Values of an image file for scene light: AgX by T. Sobotka, fit by B. Wrensch, as in the viewer."""
    c = _curve(np.clip((np.log2(np.maximum(np.asarray(light, float) @ _A, 1e-10)) + 12.47393) / 16.5, 0.0, 1.0))
    l = np.maximum(c @ _LUM, 0.0)[..., None] ** 1.22
    return np.clip((l + 1.28 * (np.maximum(c, 0.0) ** 1.22 - l)) @ _B, 0.0, 1.0)


def _each(function, items):
    """The results of a function for each item, calculated at the same time on several cores."""
    with ThreadPoolExecutor(8) as pool:
        return list(pool.map(function, items))


def scene_light(picture):
    """Inverse of display(). Values at the ends of the curve are only a bound."""
    c = np.asarray(picture, float) @ np.linalg.inv(_B)
    l = np.maximum(c @ _LUM, 0.0)[..., None]
    for _ in range(12):
        p = np.maximum((c + 0.28 * l) / 1.28, 0.0)
        l = ((p ** (1.0 / 1.22)) @ _LUM)[..., None] ** 1.22
    p = np.maximum((c + 0.28 * l) / 1.28, 0.0) ** (1.0 / 1.22)
    x = np.linspace(0.02, 0.985, 4000)
    return np.maximum(2.0 ** (np.interp(p, _curve(x), x) * 16.5 - 12.47393) @ np.linalg.inv(_A), 0.0)


def _linear(picture):
    c = np.asarray(picture, float)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


# ---------------------------------------------------------------- sky


def _directions(n):
    """Directions of the pixels of a cube map, faces +x -x +y -y +z -z."""
    a = (2.0 * np.arange(n) + 1.0) / n - 1.0
    t, s = np.meshgrid(a, a, indexing='ij')
    one = np.ones_like(s)
    d = np.stack([np.stack(f, -1) for f in ((one, -t, -s), (-one, -t, s), (s, one, t), (s, -one, -t), (s, -t, one), (-s, -t, -one))])
    return d / np.linalg.norm(d, axis=-1, keepdims=True)


def _look_up(panorama, d, sun_from):
    """Color of the panorama in the directions d (east, north, up)."""
    h, w, _ = panorama.shape
    up = np.arcsin(np.clip(np.abs(d[..., 2]), 0.0, 1.0))  # the horizon is mirrored
    x = ((np.arctan2(d[..., 0], d[..., 1]) - np.radians(sun_from)) / (2.0 * np.pi) + 0.5) % 1.0 * w - 0.5
    y = np.clip((1.0 - np.sqrt(up / (0.5 * np.pi))) * h - 0.5, 0.0, h - 1.001)
    i, j = np.floor(y).astype(int), np.floor(x).astype(int)
    a, b = (y - i)[..., None], (x - j)[..., None]
    j0, j1 = j % w, (j + 1) % w
    return ((panorama[i, j0] * (1 - b) + panorama[i, j1] * b) * (1 - a) + (panorama[i + 1, j0] * (1 - b) + panorama[i + 1, j1] * b) * a)


def _sky(folder, view):
    from PIL import Image
    skies = json.loads((ASSETS / 'skies.json').read_text(encoding='utf-8'))
    if view.get('sun', 34) < 0:
        warnings.warn('Gazebo has no night yet: this world gets daylight with a low sun. The viewer shows the night.', stacklevel=2)
    name = min(skies, key=lambda k: abs(skies[k]['sun'] - view.get('sun', 34)))
    s = skies[name]
    sun_from = float(view.get('sun_from', 130))
    picture = np.asarray(Image.open(ASSETS / f'sky_{name}.jpg'), np.float32) / 255.0
    d = _directions(1024) * [1.0, 1.0, -1.0]  # Gazebo mirrors the cube of the sky
    flat = _linear(picture).astype(np.float32)
    sky = np.stack(_each(lambda f: np.dstack([_look_up(flat, f, sun_from), np.ones(f.shape[:-1])]), d))
    _dds(folder / 'sky.dds', _half([sky]), 10, cube=True)  # one of the few formats that OGRE can read
    half = 0.25 * (picture[::2, ::2] + picture[1::2, ::2] + picture[::2, 1::2] + picture[1::2, 1::2])
    light = np.concatenate(_each(scene_light, np.array_split(half, 16))) / s['gain']
    d = _directions(512)
    env = np.stack(_each(lambda f: np.dstack([_look_up(light, f, sun_from), np.ones(f.shape[:-1])]), d))
    chain = _chain(env)
    _dds(folder / 'light.dds', _half(chain), 10, cube=True)
    # Pictures of the sky for the reflections on paint and glass
    mirror = [np.concatenate([_linear(display(np.maximum(m[..., :3], 0.0) * s['gain'])), m[..., 3:]], -1) for m in chain[1:]]
    _dds(folder / 'mirror.dds', _half(mirror), 10, cube=True)
    e, a = np.radians(s['sun']), np.radians(sun_from)
    sun = np.array([np.sin(a) * np.cos(e), np.cos(a) * np.cos(e), np.sin(e)])
    # Light of the whole sky on a level surface. The brightness of the panorama is known in every direction.
    small, d = chain[4][..., :3], _directions(32)
    a = (2.0 * np.arange(32) + 1.0) / 32 - 1.0
    weight = (2.0 / 32) ** 2 / (1.0 + a[:, None] ** 2 + a[None, :] ** 2) ** 1.5 * np.maximum(d[..., 2], 0.0)
    return sun, np.array(s['sun_light']), s['gain'], np.einsum('fijc,fij->c', small, weight)


# ---------------------------------------------------------------- water


def optics(visibility):
    """Absorption, scattering and backscattering (red, green, blue) for a visibility in m, as in the viewer."""
    c = 4.8 / visibility
    yellow = 0.21 * c ** 1.5
    a = np.array([.27, .048, .010]) + yellow * np.array([.093, .247, .756]) * 4.2 * .24
    b = np.array([.93, 1.0, 1.13]) * max(c - a[1], 0.02)
    return a, b, .015 * b + .5 * np.array([.0008, .0019, .0036])


def elfouhaily(k, wind):
    """Wave spectrum of Elfouhaily, Chapron, Katsaros and Vandemark (1997): elevation spectrum and spreading."""
    g, km, cm = 9.81, 370.0, 0.23
    omega = 0.84
    kp = g * omega ** 2 / wind ** 2

    def speed(q):
        return np.sqrt(g / q * (1.0 + (q / km) ** 2))
    cp, c = speed(kp), speed(k)
    friction = np.sqrt((0.8 + 0.065 * wind) * 1e-3) * wind
    pm = np.exp(-1.25 * (kp / k) ** 2)
    sigma = 0.08 * (1.0 + 4.0 / omega ** 3)
    peak = 1.7 ** np.exp(-(np.sqrt(k / kp) - 1.0) ** 2 / (2.0 * sigma ** 2))
    low = 0.5 * 6e-3 * np.sqrt(omega) * cp / c * pm * peak * np.exp(-omega / np.sqrt(10.0) * (np.sqrt(k / kp) - 1.0))
    am = 0.01 * (1.0 + (1.0 if friction < cm else 3.0) * np.log(friction / cm))
    high = 0.5 * max(am, 1e-4) * cm / c * np.exp(-0.25 * (k / km - 1.0) ** 2) * pm * peak
    spread = np.tanh(np.log(2.0) / 4.0 + 4.0 * (c / cp) ** 2.5 + 0.13 * friction / cm * (cm / c) ** 2.5)
    return (low + high) / k ** 3, spread


def sun_lux(height):
    """Light of the sun in lux on a surface that faces it, for the height of the sun in degrees and a clear sky.

    127.5 klx exp(-0.21 / sin h) after Gillette, NBS Building Science Series 152 (1983), section 3.5.
    """
    return 127500.0 * float(np.exp(-0.210 / np.sin(np.radians(max(height, 1.0)))))


def _step(a, b, x):
    t = np.clip((x - a) / (b - a), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def _ripples(folder, wind, toward, longest, drift, n=256, seed=5):
    """Slopes of the waves that are too short for the wave components, and how fast they move.

    Every texture holds two sets of waves, to the left and to the right of the wind. They cross each
    other when they move, so the surface keeps changing.
    """
    rng = np.random.default_rng(seed)
    scroll, parts = [], []
    for m, tile in enumerate(TILES):
        dk = 2.0 * np.pi / tile
        q = dk * np.fft.fftfreq(n, 1.0 / n)
        ky, kx = np.meshgrid(q, q, indexing='ij')  # rows go north, columns go east
        k = np.maximum(np.hypot(kx, ky), 1e-9)
        c = (kx * toward[0] + ky * toward[1]) / k
        side = np.sign(kx * -toward[1] + ky * toward[0])
        used = (k >= max(BANDS[m], longest)) & (k < BANDS[m + 1]) & (k < 0.8 * dk * n / 2)
        S, spread = elfouhaily(k, max(wind, 0.6))
        power = np.where(used, S / k * _step(-0.2, 0.35, c) * (1.0 + spread * (2.0 * c * c - 1.0)) / np.pi * dk ** 2, 0.0) * _step(0.3, 2.0, wind)
        out, velocity = np.zeros((n, n, 4)), []
        for i, way in enumerate((1.0, -1.0)):
            p = np.where(side == way, power, 0.0)
            h = np.sqrt(p) * (rng.normal(size=(n, n)) + 1j * rng.normal(size=(n, n)))
            out[..., 2 * i] = np.real(np.fft.ifft2(1j * kx * h)) * n * n
            out[..., 2 * i + 1] = np.real(np.fft.ifft2(1j * ky * h)) * n * n
            weight, phase = p * k * k, np.sqrt(9.81 / k * (1.0 + (k / 370.0) ** 2))
            total = max(weight.sum(), 1e-30)
            velocity += [float((weight * phase * kx / k).sum() / total) + drift[0], float((weight * phase * ky / k).sum() / total) + drift[1]]
        parts.append((k.ravel(), (power * k * k).ravel()))
        scroll.append(velocity)
        _dds(folder / f'ripples{m}.dds', _half(_chain(out[None])), 10)
    return scroll, np.concatenate([p[0] for p in parts]), np.concatenate([p[1] for p in parts])


def _spectrum(tile, n, wind, toward, longest, components=None):
    """Variance of the height for the waves that fit into a square of the side tile, on the grid of its Fourier transform.

    components: arrays a, k, east, north of the waves that also move the vehicles. The shorter ones follow the wind.
    """
    dk = 2.0 * np.pi / tile
    q = dk * np.fft.fftfreq(n, 1.0 / n)
    ky, kx = np.meshgrid(q, q, indexing='ij')
    k = np.maximum(np.hypot(kx, ky), 1e-9)
    c = (kx * toward[0] + ky * toward[1]) / k
    S, spread = elfouhaily(k, max(wind, 0.6))
    power = np.where((k >= longest) & (k < 0.8 * dk * n / 2), S / k * _step(-0.2, 0.35, c) * (1.0 + spread * (2.0 * c * c - 1.0)) / np.pi * dk ** 2, 0.0) * _step(0.3, 2.0, wind)
    if components is not None:
        a, k0, e, m = components
        for a_, x, y in zip(a, np.rint(k0 * e / dk).astype(int), np.rint(k0 * m / dk).astype(int)):
            if x or y:
                power[y % n, x % n] += 0.5 * a_ * a_
    return kx, ky, k, power


# The light that the waves focus: two sets of pictures, for shallow and for deeper water
CAUSTIC_DEPTHS = np.array([[0.4, 0.8, 1.6, 3.2], [3.2, 6.4, 12.8, 25.6]])   # m
CAUSTIC_TILES, CAUSTIC_TIMES, CAUSTIC_FRAMES, CAUSTIC_SIZE = (2.6, 12.0), (1.28, 3.2), 32, 256   # m, s
FORWARD = 0.924   # mean cosine of the scattering angle in the sea


def ray_offset(gx, gy, sun, depth, height=0.0):
    """Where rays of the sun reach the depth below a surface with the slopes gx, gy, relative to where they enter. Snell's law."""
    s, n = -np.asarray(sun, float) / np.linalg.norm(sun), 1.0 / np.sqrt(1.0 + gx * gx + gy * gy)
    e = 1.0 / 1.34
    c = (s[0] * gx + s[1] * gy - s[2]) * n
    m = (e * c - np.sqrt(1.0 - e * e * (1.0 - c * c))) * n
    z = e * s[2] + m
    return -(e * s[0] - m * gx) / z * (depth + height), -(e * s[1] - m * gy) / z * (depth + height)


def caustics(depths, tile, sun, slopes, scatter, size, rough=0.0):
    """Light of the sun on level ground below waves, 1: the light without waves. Returns one square picture for each depth.

    slopes: gx, gy of the surface in a square with the side tile that repeats itself. One ray starts at each of these points and
    carries the light of its part of the surface. A place in the picture is the place where the ray of a flat surface enters.
    rough: mean square slope of still shorter waves, which only spread the light.
    The picture becomes softer by the size of the sun (0.53 deg) and by scattering in the water. For the phase function of
    Henyey and Greenstein at small angles the contrast of a pattern with the wave number k falls after the way s by
    exp(-b s (1 - (1 - exp(-t k s)) / (t k s))), t = (1 - g) / sqrt(g). This has the form of the model of W. H. Wells.
    """
    gx, gy = slopes
    m, sun = len(gx), np.asarray(sun, float) / np.linalg.norm(sun)
    y, x = np.meshgrid(np.arange(m) * (size / m), np.arange(m) * (size / m), indexing='ij')
    weight = np.clip(1.0 - (gx * sun[0] + gy * sun[1]) / sun[2], 0.0, None)
    weight *= size * size / weight.sum()
    q = 2.0 * np.pi / tile * np.fft.fftfreq(size, 1.0 / size)
    k = np.hypot(q[:, None], q[None, :size // 2 + 1])
    k[0, 0] = 1e-9
    down, spread, out = np.sqrt(1.0 - (1.0 - sun[2] ** 2) / 1.34 ** 2), (1.0 - FORWARD) / np.sqrt(FORWARD), []
    for depth in depths:
        dx, dy = np.subtract(ray_offset(gx, gy, sun, depth), np.reshape(ray_offset(0.0, 0.0, sun, depth), (2, 1, 1)))
        fx, fy = np.mod(x + dx * (size / tile), size), np.mod(y + dy * (size / tile), size)
        ix, iy = fx.astype(np.int64), fy.astype(np.int64)
        fx, fy = fx - ix, fy - iy
        ix, iy, jx, jy = ix % size, iy % size, (ix + 1) % size, (iy + 1) % size
        light = sum(np.bincount((b * size + a).ravel(), (weight * w).ravel(), size * size)
                    for a, b, w in ((ix, iy, (1 - fx) * (1 - fy)), (jx, iy, fx * (1 - fy)), (ix, jy, (1 - fx) * fy), (jx, jy, fx * fy)))
        way = depth / down
        softer = np.exp(-(k * way * 0.00466 / 1.34) ** 2 / 8.0 - 0.25 * (0.254 * depth * k) ** 2 * rough
                        - scatter * way * (1.0 + np.expm1(-spread * k * way) / (spread * k * way)))
        out.append(np.fft.irfft2(np.fft.rfft2(light.reshape(size, size)) * softer, (size, size)))
    return np.array(out)


def _noise(folder):
    """Random numbers for the patterns in the shaders: the value of a point and of its neighbors to the east, north and north-east."""
    r = np.random.default_rng(12).integers(0, 256, (512, 512), np.uint8)
    up = np.roll(r, -1, 0)
    _dds(folder / 'noise.dds', [np.dstack([r, np.roll(r, -1, 1), up, np.roll(up, -1, 1)])[None]], 0)


def _caustics(folder, wind, toward, longest, components, sun, scatter, seed=6):
    """Texture with the light under the waves: CAUSTIC_FRAMES moments for each set, four depths in its four channels.

    The motion repeats itself, so the frequency of each wave is moved to the next one that fits into the time of the set.
    Returns the smallest value and the range of each depth.
    """
    rng, n, m = np.random.default_rng(seed), CAUSTIC_SIZE, 2 * CAUSTIC_SIZE
    low, span, sets = [], [], []
    for depths, tile, time in zip(CAUSTIC_DEPTHS, CAUSTIC_TILES, CAUSTIC_TIMES):
        kx, ky, k, power = _spectrum(tile, m, wind, toward, longest, components)
        every_k = np.geomspace(0.8 * np.pi / tile * m, 2000.0, 60)
        rough = float(np.sum(elfouhaily(every_k, max(wind, 0.6))[0] * every_k ** 2 * np.gradient(every_k))) * float(_step(0.3, 2.0, wind))
        h = (np.sqrt(power) * (rng.normal(size=(m, m)) + 1j * rng.normal(size=(m, m)))).astype(np.complex64) * m * m
        turns = np.maximum(np.rint(np.sqrt(9.81 * k * (1.0 + (k / 370.0) ** 2)) * time / (2.0 * np.pi)), 1.0)

        def moment(i):
            now = h * np.exp(-2j * np.pi * i / CAUSTIC_FRAMES * turns).astype(np.complex64)
            return caustics(depths, tile, sun, [np.real(np.fft.ifft2(1j * q * now)) for q in (kx, ky)], scatter, n, rough)

        with ThreadPoolExecutor(6) as pool:
            light = np.stack(list(pool.map(moment, range(CAUSTIC_FRAMES)))).transpose(0, 2, 3, 1)
        a, b = light.min((0, 1, 2)), light.max((0, 1, 2))
        low, span = low + a.tolist(), span + (b - a + 1e-6).tolist()
        sets.append((light - a) / (b - a + 1e-6))
    # All moments in one picture, 8 in a row, each with an edge of 8 points that repeats the other side
    light, levels = np.concatenate(sets), []
    for i in range(4):
        edge = 8 >> i
        wide = np.pad(light, ((0, 0), (edge, edge), (edge, edge), (0, 0)), mode='wrap')
        rows = wide.reshape(-1, 8, *wide.shape[1:]).transpose(0, 2, 1, 3, 4)
        levels.append(np.rint(255.0 * rows.reshape(1, rows.shape[0] * rows.shape[1], -1, 4)).astype(np.uint8))
        light = _smaller(light)
    _dds(folder / 'caustics.dds', levels, 0)
    return low, span


def _foam(folder):
    from PIL import Image
    x = np.asarray(Image.open(ASSETS / 'foam.png'), np.float32)[None, ..., None] / 255.0
    _dds(folder / 'foam.dds', _half(_chain(np.repeat(x, 4, -1))), 10)


def _number(x):
    text = f'{float(x):.7g}'
    return text if any(c in text for c in '.en') else text + '.'


def _vec(name, values):
    values = np.asarray(values, float).ravel()
    return f'const vec{values.size} {name} = vec{values.size}({", ".join(map(_number, values))});\n'


def _array(name, values):
    return f'const float {name}[{len(values)}] = float[{len(values)}]({", ".join(map(_number, values))});\n'


def _bend(folder, waves):
    """The maps of the waves that turn in shallow water, for the shaders: the texture bend.dds and the text with its sizes."""
    bend = None if waves is None else waves.bend
    if bend is None:
        picture, P, H, at, size = np.zeros((4, 4, 4), '<f4'), 1, 1, [0.0, 0.0, 1.0], [2.0, 2.0]
    else:
        picture, P, H = bend.texture()
        at, size = [bend.origin[1], bend.origin[0], 1.0 / bend.spacing], [bend.maps.shape[1], bend.maps.shape[0]]
    _dds(folder / 'bend.dds', [picture[None]], 2)
    return f'const int BENT = {int(bend is not None)}, BP = {P}, BH = {H};\n' + _vec('BEND', at) + _vec('BEND_SIZE', size)


def _walls(folder, ocean, most=20, waves=480, ways=24):
    """The walls that throw waves back, for the shaders: the longest walls, and the highest of the waves that come from them.

    The waves are in the texture back.dds, one row for each: direction, wave number, frequency | phase, how the two ends of the
    wall look, walls that can stop it (one bit for each) | height along the wall, four values in a pixel, first the real parts and
    from pixel 27 on the imaginary parts.
    """
    m, rows, joints, paths = ocean.reflections, [], [], []
    table = np.zeros((1, 52, 4))
    if m is not None:
        kept = sorted(sorted(range(len(m.walls)), key=lambda i: -m.walls[i].length)[:most])
        place = {i: j for j, i in enumerate(kept)}
        i = np.zeros(0, int)
        if m.wall.size:
            i = np.flatnonzero(np.isin(m.wall, kept))
            i = np.sort(i[np.argsort(-np.abs(m.along[i]).mean(1) * np.sqrt(m.size[i]), kind='stable')[:waves]])
        if i.size:
            table = np.zeros((i.size, 52, 4))
            table[:, 0] = np.column_stack([m.ce[i], m.cn[i], m.k[i], m.omega_e[i]])
            bits = np.zeros(i.size)
            for x, can, _ in m.stops:
                j = next(j for j, w in enumerate(m.walls) if w is x)
                bits += np.where(can[i], 2.0 ** place[j], 0.0) if j in place else 0.0
            table[:, 1] = np.column_stack([np.mod(m.shift[i], 2.0 * np.pi), m.ends[i], bits])
            for first, part in ((2, m.along[i].real), (27, m.along[i].imag)):
                table[:, first:first + 25] = np.pad(part, ((0, 0), (0, 100 - part.shape[1]))).reshape(-1, 25, 4)
        for j in kept:
            w, on = m.walls[j], np.flatnonzero(m.wall[i] == j)
            a, b = (w.kind, 0.0) if np.isscalar(w.kind) else w.kind
            rows += [[w.a[1], w.a[0], w.d[1], w.d[0]], [w.n[1], w.n[0], w.length, on[0] if on.size else 0], [a, b, w.slope or 1.0, on.size]]
            joints.append([v for e in (0, 1) for v in (place.get(m.joined[j, e], -1), m.near[j, e] if m.joined[j, e] in place else 0)])
        paths = [[place[j] for j in way] + [-1] * (4 - len(way)) for way, _, _ in m.ways if all(j in place for j in way)][:ways]
    _dds(folder / 'back.dds', [table[None].astype('<f4')], 2)

    def array(kind, name, rows):
        rows = rows or [[0] * 4]
        write = _number if kind == 'vec4' else str
        return f'const {kind} {name}[{len(rows)}] = {kind}[{len(rows)}](' + ', '.join(f'{kind}(' + ', '.join(map(write, r)) + ')' for r in rows) + ');\n'
    return (f'const int WALLS = {len(rows) // 3};\nconst int WAYS = {len(paths)};\n' + array('vec4', 'WALL', rows or [[0.0] * 4] * 3)
            + array('ivec4', 'JOINED', joints) + array('ivec4', 'WAY', paths))


def _sea(folder, ocean, world, ships, sun, light, above, gain, lamps=0, white=0.2):
    """Shaders and textures of the water. Returns the constants that all shaders share."""
    w, b = ocean.waves, ocean.breaking
    a, k, e, n, o, p = [np.zeros(1), np.ones(1), np.ones(1), np.zeros(1), np.zeros(1), np.zeros(1)] if w is None else \
        [w.a, w.k, w.ce, w.cn, w.omega_e, w.phase]
    wind = np.array([ocean.wind.mean[1], ocean.wind.mean[0]])
    drift = np.array([ocean.current.surface[1], ocean.current.surface[0]])
    speed = float(np.hypot(*wind))
    toward = wind / speed if speed > 0.1 else np.array([1.0, 0.0])
    scroll, tail_k, tail = _ripples(folder, speed, toward, float(k.max()) if w is not None else 0.3, drift)
    lengths = 0.02 * (200.0 / 0.02) ** (np.arange(16) / 15.0)
    every_k, every = np.concatenate([k, tail_k]), np.concatenate([0.5 * (a * k) ** 2, tail])
    variance = [every[2.0 * np.pi / every_k < x].sum() for x in lengths]
    absorb, scatter, back = optics(ocean.visibility or 22.0)
    main = int(np.argmax(a))  # the wave that moves the water at the ground most
    swell = [e[main], n[main], k[main], float(np.sqrt(np.sum((a * o) ** 2)))]  # direction, wave number, speed at the surface
    rays = speed, toward, float(k.max()) if w is not None else 0.3, None if w is None else (a, k, e, n), sun, float(scatter[1])
    low, span = kept('caustics', rays, lambda: _caustics(folder, *rays), folder, ['caustics.dds'])
    kept('foam', (), lambda: _foam(folder), folder, ['foam.dds'])
    _noise(folder)
    # Map of the ground (first number), of the local wave height (second) and of the wind near the water (third, 1: free wind)
    ground, calm = getattr(world, 'ground', None), getattr(ocean.wind.shelter, 'still', None)
    if ground is not None or calm is not None:
        local = getattr(w, 'local', None)
        if ground is not None:
            N, E = (ground.origin[i] + ground.spacing * np.arange(ground.height.shape[i]) for i in (0, 1))
        else:
            rows = np.stack([calm.north, calm.east])
            low, high = rows.min(1) - 400.0, rows.max(1) + 400.0
            N, E = (np.linspace(low[i], high[i], min(int((high[i] - low[i]) / 3.0), 1024)) for i in (0, 1))
        NN, EE = np.meshgrid(N, E, indexing='ij')
        height = ground.height if ground is not None else np.full(NN.shape, -(ocean.seabed_depth or 4000.0))
        # The slope of the small waves grows with the wind (Cox and Munk 1954), in the lee the water is smooth.
        lee = np.ones(NN.shape) if calm is None else np.concatenate(_each(lambda q: calm.part(*q, 0.5), zip(np.array_split(NN, 16), np.array_split(EE, 16))))
        chart = np.dstack([height, np.ones(NN.shape) if local is None else local(NN, EE), np.clip(np.abs(lee), 0.04, 1.0), 0 * NN])
        chart_at = [E[0], N[0], 1.0 / (E[-1] - E[0]), 1.0 / (N[-1] - N[0])]
    else:
        chart, chart_at = np.zeros((4, 4, 4)), [0.0] * 4
        chart[..., 0], chart[..., 1], chart[..., 2] = -(ocean.seabed_depth or 4000.0), 1.0, 1.0
    _dds(folder / 'chart.dds', [chart[None].astype('<f4')], 2)
    text = (_walls(folder, ocean) + f'const int NW = {len(a)};\n' + _bend(folder, w) + f'const int SHIPS = {max(1, len(ships))};\nconst int CLOUDS = {CLOUDS};\nconst int LAYERS = {LAYERS};\nconst int LAMPS = {max(1, lamps)};\nconst float SNOW = {_number(np.clip(0.15 + 0.8 * scatter[1], 0.0, 0.9))};\n' + _array('WA', a) + _array('WK', k) + _array('WE', e)
            + _array('WN', n) + _array('WO', o) + _array('WP', p) + _array('VAR', variance) + _vec('SWELL', swell) + ''.join(_vec(f'NET_{n}{i}', v[4 * i:4 * i + 4]) for n, v in (('LOW', low), ('SPAN', span)) for i in (0, 1))
            + _vec('NET', [*CAUSTIC_TILES, *CAUSTIC_TIMES]) + f'const float WHITE = {_number(white)};\n' + _vec('SUN', sun) + _vec('SUN_LIGHT', light) + _vec('SKY_LIGHT', above)
            + _vec('ABSORB', absorb) + _vec('SCATTER', scatter) + _vec('BACK', back) + _vec('CHART', chart_at)
            + _vec('CHART_SIZE', [chart.shape[1], chart.shape[0]]) + _vec('TILES', TILES) + ''.join(_vec(f'SCROLL{i}', s) for i, s in enumerate(scroll))
            + _vec('DRIFT', drift if np.any(ocean.current.drift) else drift + 0.015 * wind) + f'const float GAIN = {_number(gain)};\n')
    # Below 5 m/s of wind less than 0.1 % of the sea is white. These single points would only flicker in the picture.
    broken = b is not None and b.limit is not None and np.isfinite(b.limit) and speed > 5.0
    text += ''.join(f'const float {name} = {_number(value)};\n' for name, value in (
        ('LIMIT', b.limit if broken else 0.0), ('SOFT', b.s['softness'] if broken else 0.2), ('FOAM_TIME', b.s['foam_time'] if broken else 3.0)))
    text += (ASSETS / 'common.glsl').read_text(encoding='utf-8')
    decks = [(i, w) for i, v in enumerate(ships) for w in v['wells']]
    outline, up = [], []
    for _, w in decks:
        c, x = w.corners, np.linspace(w.corners[0, 0, 0], w.corners[-1, 0, 0], 9)
        outline += np.interp(x, c[:, 0, 0], c[:, -1, 1]).tolist()
        up += np.interp(x, c[:, 0, 0], c[:, 0, 2]).tolist()
    text += f'const int DECKS = {len(decks)};\n' + _array('DECK_OF', [i for i, _ in decks] or [0]) + _array('DECK_HALF', outline or [0]) \
        + _array('DECK_UP', up or [0]) + _array('DECK_X', [w.corners[0, 0, 0] for _, w in decks] or [0]) \
        + _array('DECK_LONG', [w.corners[-1, 0, 0] - w.corners[0, 0, 0] for _, w in decks] or [1])
    points = max([w.corners[..., 0].size for _, w in decks] or [1])
    foam = (ASSETS / 'foam.glsl').read_text(encoding='utf-8')
    under = (ASSETS / 'under.glsl').read_text(encoding='utf-8')
    for name in SHADERS:
        source = (ASSETS / name).read_text(encoding='utf-8').replace('//COMMON', text).replace('//FOAM', foam).replace('//UNDER', under)
        # OGRE reads the size of an array as text and does not calculate it.
        source = re.sub(r'\[(\d+) \* SHIPS\]', lambda m: f'[{int(m[1]) * max(1, len(ships))}]', source).replace('[DECK_POINTS]', f'[{points}]')\
            .replace('[2 * LAMPS]', f'[{2 * max(1, lamps)}]')
        (folder / name).write_text('#version ogre_glsl_ver_330\n' + source, encoding='utf-8', newline='\n')
        if name == 'solid.frag.glsl':  # the same for materials with a picture
            (folder / 'picture.frag.glsl').write_text('#version ogre_glsl_ver_330\n#define PICTURE\n' + source, encoding='utf-8', newline='\n')
    return absorb


# ---------------------------------------------------------------- ground and structures


class Noise:
    """Smooth random values between 0 and 1, and sums of them."""
    table = np.random.default_rng(3).random((256, 256)).astype(np.float32)

    @classmethod
    def value(cls, x, y):
        i, j = np.floor(x), np.floor(y)
        f, g = (x - i).astype(np.float32), (y - j).astype(np.float32)
        f, g = f * f * (3 - 2 * f), g * g * (3 - 2 * g)
        i, j = i.astype(np.int32) & 255, j.astype(np.int32) & 255
        flat, i1, j1 = cls.table.ravel(), (i + 1) & 255, ((j + 1) & 255) << 8
        j = j << 8
        a, b = flat.take(j + i), flat.take(j1 + i)
        a += f * (flat.take(j + i1) - a)
        b += f * (flat.take(j1 + i1) - b)
        return a + g * (b - a)

    @classmethod
    def fbm(cls, x, y, octaves=5):
        s, a = 0.0, 0.5
        for _ in range(octaves):
            s = s + a * cls.value(x, y)
            x, y = 1.6 * x - 1.2 * y + 3.7, 1.2 * x + 1.6 * y + 3.7
            a *= 0.5
        return s


def _mix(a, b, t):
    t = np.asarray(t)[..., None]
    return np.asarray(a, float) * (1 - t) + np.asarray(b, float) * t


def _ground_picture(terrain, most=1600):
    """Color of beach, grass, scrub and rock (linear values), rows go north. As in the viewer."""
    ni, nj = terrain.height.shape
    rows, columns = (max(64, 64 * round(n * most / max(ni, nj) / 64)) for n in (ni, nj))
    N = np.linspace(0.0, (ni - 1) * terrain.spacing, rows) + terrain.origin[0]
    E = np.linspace(0.0, (nj - 1) * terrain.spacing, columns) + terrain.origin[1]
    n, x = np.meshgrid(N, E, indexing='ij')
    h = terrain(n, x)
    x, z = x.astype(np.float32), -n.astype(np.float32)
    s = (N[1] - N[0], E[1] - E[0])
    gn, ge = np.gradient(h, *s)
    big = 1.0 / np.sqrt(1.0 + gn ** 2 + ge ** 2)
    return np.concatenate(_each(lambda part: _ground_color(*part), zip(*(np.array_split(a, 16) for a in (x, z, h, big)))))


def _ground_color(x, z, h, big):
    fbm, noise = Noise.fbm, Noise.value
    land = _step(0.15, 0.6, h)
    dark = _step(0.45, 0.75, fbm(x * .16 + 4, z * .16 + 4))
    sand = _mix([.44, .36, .25], [.24, .21, .15], dark * (1 - land * .8)) * (.8 + .4 * fbm(x, z))[..., None]
    up = h + 1.6 * (fbm(x * .09, z * .09) - .5)
    green = _step(1.1, 2.4, up)
    steep = _step(-.80, -.62, -(big + .16 * (fbm(x * .3, z * .3) - .5)))
    bush = _step(.50, .62, fbm(x * .17 + 20, z * .17 + 20) * .75 + .25 * noise(x * .9, z * .9))
    grass = _mix([.17, .16, .07], [.085, .115, .04], fbm(x * .05 + 7, z * .05 + 7)) * (.7 + .6 * fbm(x * .9, z * .9))[..., None]
    scrub = np.array([.028, .048, .018]) * (.6 + .9 * noise(x * .8, z * .8))[..., None]
    rock = _mix([.30, .27, .23], [.17, .155, .14], fbm(h * 1.7, x * .3 + z * .3)) * (.75 + .5 * fbm(x * .7, z * .7))[..., None]
    base = _mix(sand, _mix(grass, scrub, bush), green)
    base = _mix(base, rock, steep * _step(-6.0, 1.0, h))
    damp = _step(-.55, -.15, -h) * (h > -.2)
    return base * .86 * _mix(np.ones(3), np.full(3, .5), damp)


def _jpeg(picture):
    from PIL import Image
    data = io.BytesIO()
    Image.fromarray(np.round(255.0 * np.clip(picture, 0.0, 1.0)).astype(np.uint8)).save(data, 'JPEG', quality=93, subsampling=0)
    return data.getvalue()


def _detail(kind, n=512, size=4.0):
    """Gray picture with stains, seams and boards for a material, one tile is size m wide. Mean about 1."""
    u = np.arange(n) / n
    y, x = np.meshgrid(u, u, indexing='ij')
    rng = np.random.default_rng(len(kind) + ord(kind[0]))

    def cloud(period):  # noise that repeats at the edge of the tile
        g = rng.random((period, period))
        a, b = y * period, x * period
        i, j = a.astype(int), b.astype(int)
        f, h = _step(0, 1, a - i), _step(0, 1, b - j)
        i1, j1 = (i + 1) % period, (j + 1) % period
        return (g[i, j] * (1 - h) + g[i, j1] * h) * (1 - f) + (g[i1, j] * (1 - h) + g[i1, j1] * h) * f
    soft = sum(cloud(p) * a for p, a in ((4, .4), (8, .25), (16, .15), (32, .1), (64, .06), (128, .04)))
    fine = .5 * cloud(128) + .5 * cloud(256)
    if kind == 'concrete':
        seam = np.minimum(np.abs(y * 2 % 1 - .5), np.abs(x * 1 % 1 - .5)) * size
        return (.72 + .5 * soft + .10 * (fine - .5)) * (1 - .35 * _step(-.030, -.006, -seam))
    if kind == 'asphalt':
        return .7 + .4 * soft + .5 * (fine - .5)
    if kind == 'wood':
        board = np.floor(x * 16)
        return (.7 + .5 * rng.random(16)[board.astype(int) % 16] * .6 + .25 * cloud(64)) * (1 - .6 * _step(-.08, -.02, -np.abs(x * 16 % 1 - .5) + .42 - .5 + .08))
    if kind == 'container':
        return (.80 + .35 * soft) * (.88 + .12 * np.sin(2 * np.pi * 16 * x))
    streak = cloud(64)[:1] * .6 + cloud(16)[:1] * .4
    return .86 + .16 * soft + .12 * (streak - .5)


def _detail_of(material):
    if material.startswith('container'):
        return 'container'
    if material in ('concrete', 'office') or material.startswith('house'):
        return 'concrete'
    return material if material == 'asphalt' else 'wood' if material.startswith('wood') else 'paint'


def write_glb(path, surfaces):
    """Binary glTF. surfaces: dictionaries with points (n, 3, 3), optional normals and uv, color, metal, rough, picture.
    With triangles (n, 3) the points are (m, 3) and shared by the triangles, and the normals are needed."""
    # Gazebo finds pictures and materials by name, so two files must not use the same names.
    own = Path(path).stem
    blob, views, accessors, primitives, materials, images, textures = bytearray(), [], [], [], [], [], []

    def add(data, target=None):
        while len(blob) % 4:
            blob.append(0)
        views.append({'buffer': 0, 'byteOffset': len(blob), 'byteLength': len(data), **({'target': target} if target else {})})
        blob.extend(data)
        return len(views) - 1

    def array(a, kind, limits=False):
        a = np.asarray(a, '<f4')
        accessors.append({'bufferView': add(a.tobytes(), 34962), 'componentType': 5126, 'count': len(a), 'type': kind,
                          **({'min': a.min(0).tolist(), 'max': a.max(0).tolist()} if limits else {})})
        return len(accessors) - 1
    seen = {}
    for s in surfaces:
        p, corners = np.asarray(s['points'], float), s.get('triangles')
        corners = np.arange(3 * len(p)) if corners is None else np.asarray(corners).ravel()
        normal = s.get('normals')
        if normal is None:
            normal = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
            normal = np.repeat((normal / np.maximum(np.linalg.norm(normal, axis=1), 1e-12)[:, None])[:, None], 3, 1)
        attributes = {'POSITION': array(p.reshape(-1, 3), 'VEC3', True), 'NORMAL': array(np.asarray(normal).reshape(-1, 3), 'VEC3')}
        look = {'baseColorFactor': [*map(float, s['color']), 1.0], 'metallicFactor': float(s['metal']), 'roughnessFactor': float(s['rough'])}
        if s.get('picture') is not None:
            attributes['TEXCOORD_0'] = array(np.asarray(s['uv']).reshape(-1, 2), 'VEC2')
            key = id(s['picture'])
            if key not in seen:
                images.append({'name': f'{own}_{len(images)}', 'bufferView': add(s['picture']), 'mimeType': 'image/jpeg'})
                textures.append({'name': f'{own}_{len(textures)}', 'source': len(images) - 1, 'sampler': 0})
                seen[key] = len(textures) - 1
            look['baseColorTexture'] = {'index': seen[key]}
        accessors.append({'bufferView': add(corners.astype('<u4').tobytes(), 34963), 'componentType': 5125, 'count': len(corners), 'type': 'SCALAR'})
        primitives.append({'attributes': attributes, 'indices': len(accessors) - 1, 'material': len(materials)})
        materials.append({'name': f"{own}_{s['name']}", 'pbrMetallicRoughness': look})
    out = {'asset': {'version': '2.0', 'generator': 'oceantwin'}, 'scene': 0, 'scenes': [{'nodes': [0]}], 'nodes': [{'name': own, 'mesh': 0}],
           'meshes': [{'name': own, 'primitives': primitives}], 'materials': materials, 'accessors': accessors, 'bufferViews': views,
           'buffers': [{'byteLength': len(blob)}]}
    if images:
        out.update(images=images, textures=textures, samplers=[{'magFilter': 9729, 'minFilter': 9987, 'wrapS': 10497, 'wrapT': 10497}])
    text = json.dumps(out, separators=(',', ':')).encode()
    text += b' ' * (-len(text) % 4)
    blob += b'\0' * (-len(blob) % 4)
    Path(path).write_bytes(struct.pack('<3I', 0x46546C67, 2, 28 + len(text) + len(blob)) + struct.pack('<2I', len(text), 0x4E4F534A) + text
                           + struct.pack('<2I', len(blob), 0x004E4942) + bytes(blob))


def _enu(p):
    """north, east, down to east, north, up. This keeps the outer side of the triangles."""
    return np.stack([p[..., 1], p[..., 0], -p[..., 2]], -1)


def _structures(path, world):
    _surfaces(path, triangles_of([p for s in world.structures for p in s['parts']]), _enu)


def _surfaces(path, triangles, turn):
    """A model file from the triangles of every material. turn: from the axes of the triangles to those of the file, with z up."""
    surfaces, details = [], {}
    for name, t in triangles.items():
        r, g, b, metal, rough = material_of(name)
        p = turn(t)
        kind = _detail_of(name)
        if kind not in details:
            gray = np.clip(_detail(kind), 0.0, 1.25) / 1.25
            details[kind] = _jpeg(np.repeat(srgb(gray)[..., None], 3, 2))
        normal = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
        across = np.where(np.abs(normal[:, 2]) > 0.7 * np.linalg.norm(normal, axis=1), 1, 0)
        flat = np.hypot(normal[:, 0], normal[:, 1]) + 1e-12
        along = np.stack([-normal[:, 1] / flat, normal[:, 0] / flat], 1)
        u = np.where(across[:, None] == 1, p[..., 0], np.einsum('nij,nj->ni', p[..., :2], along))
        v = np.where(across[:, None] == 1, p[..., 1], p[..., 2])
        surfaces.append({'name': name, 'points': p, 'color': np.minimum(1.25 * np.array([r, g, b]), 1.0), 'metal': metal, 'rough': rough,
                         'uv': np.stack([u, v], -1) / 4.0, 'picture': details[kind]})
    write_glb(path, surfaces)


def _flu(p):
    """forward, starboard, down to forward, port, up."""
    return p * [1.0, -1.0, -1.0]


def _platform(name, sim, folder):
    """A platform: the visual of the platform itself, and the models of nacelle, blades and lines. The simulator sends their poses, see rig.moving."""
    v, turbine = sim.vehicle, getattr(sim.vehicle, 'turbine', None)

    def mesh(part, triangles):
        path = folder / f'{name}_{part}.glb'
        _surfaces(path, triangles, _flu)
        return f'<geometry><mesh><uri>file://{path.resolve().as_posix()}</uri></mesh></geometry>'
    shapes = {}
    if turbine is not None:
        shapes['nacelle'] = mesh('nacelle', triangles_of(rig.nacelle(turbine), 24))
        shapes['blade'] = mesh('blade', {'steel_white': rig.blade(turbine)})
    lines, models = iter(rig.pieces(sim)), []
    for part, p, R in rig.moving(sim):
        if part.startswith('line'):
            length, width, color = next(lines)
            look = f'<pose>0 0 0 0 {np.pi / 2:.6f} 0</pose><geometry><cylinder><radius>{0.5 * width:.4f}</radius><length>{length:.3f}</length></cylinder></geometry>{_paint(color)}'
        else:
            look = shapes[part.split('_')[0]]
        e = euler_from_rotation(R)
        models.append(f'<model name="{name}_{part}"><static>true</static><pose>{_pose((p[1], p[0], -p[2]), np.pi / 2 - e[2], -e[1], e[0])}</pose>'
                      f'<link name="link"><visual name="visual">{look}</visual></link></model>')
    return mesh('frame', triangles_of(rig.fixed(v), 32)), models


def _ground(path, terrain):
    north, east, h = ground_grid(terrain, 520)
    # Cameras under water see the ground of seabed.frag.glsl. This one keeps below it, for them it would only shine through.
    N, E = np.meshgrid(north, east, indexing='ij')
    p = np.stack([E, N, h - np.clip(-0.3 * (h + 0.5), 0.0, 15.0)], -1).reshape(-1, 3)
    gn, ge = np.gradient(h, north, east)
    n = np.stack([-ge, -gn, np.ones_like(h)], -1).reshape(-1, 3)
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    size = terrain.spacing * (np.array(terrain.height.shape) - 1)
    uv = np.stack([(p[:, 0] - terrain.origin[1]) / size[1], (p[:, 1] - terrain.origin[0]) / size[0]], -1)
    k = np.arange(h.size).reshape(h.shape)
    a, b, c, d = (x.ravel() for x in (k[:-1, :-1], k[1:, :-1], k[1:, 1:], k[:-1, 1:]))
    write_glb(path, [{'name': 'ground', 'points': p, 'triangles': np.vstack([np.stack([a, c, b], -1), np.stack([a, d, c], -1)]), 'normals': n, 'uv': uv,
                      'color': (1, 1, 1), 'metal': 0.0, 'rough': 0.93, 'picture': _jpeg(srgb(_ground_picture(terrain)))}])


# ---------------------------------------------------------------- world


def _camera(name, topic, size=(1280, 720), fov=1.05, rate=30, frame='', noise=0.0):
    more = f'<optical_frame_id>{frame}</optical_frame_id>' if frame else ''
    grain = f'<noise><type>gaussian</type><mean>0</mean><stddev>{noise}</stddev></noise>' if noise else ''
    return (f'<sensor name="{name}" type="camera"><topic>{topic}</topic><update_rate>{rate}</update_rate><always_on>1</always_on>'
            f'<camera><camera_info_topic>{topic}_info</camera_info_topic>{more}<horizontal_fov>{fov}</horizontal_fov><image><width>{size[0]}</width><height>{size[1]}</height></image>'
            f'<clip><near>0.08</near><far>25000</far></clip>{grain}</camera></sensor>')


def _triple(p):
    return ' '.join(f'{x:.4f}' for x in p)


def _pose(p, yaw, pitch=0.0, roll=0.0):
    return ' '.join(f'{x:.4f}' for x in (*p, roll, pitch, yaw))


def _paint(rgb):
    c = ' '.join(f'{x:.4f}' for x in rgb)
    return f'<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse><specular>0.1 0.1 0.1 1</specular></material>'


def _object(o):
    """A loose object, see gripper.py. The simulator sends its poses together with those of the vehicles."""
    x, y, z = o.box
    shape = {'sphere': f'<sphere><radius>{x / 2}</radius></sphere>', 'cylinder': f'<cylinder><radius>{y / 2}</radius><length>{x}</length></cylinder>',
             'box': f'<box><size>{x} {y} {z}</size></box>'}[o.type]
    lying = f'<pose>0 0 0 0 {np.pi / 2:.6f} 0</pose>' if o.type == 'cylinder' else ''
    return (f'<model name="{o.name}"><static>true</static><pose>{_pose((o.position[1], o.position[0], -o.position[2]), np.pi / 2 - o.yaw)}</pose>'
            f'<link name="base_link"><visual name="visual">{lying}<geometry>{shape}</geometry>{_paint(o.color)}</visual></link></model>')


def _pad(p):
    """The deck for a drone on a boat, with its posts."""
    (x, y, z), (a, b) = p.at * [1.0, -1.0, -1.0], p.size
    out = f'<visual name="pad"><pose>{x:.4f} {y:.4f} {z - 0.03:.4f} 0 0 0</pose><geometry><box><size>{a} {b} 0.06</size></box></geometry>{_paint((0.12, 0.13, 0.14))}</visual>'
    out += (f'<visual name="pad_ring"><pose>{x:.4f} {y:.4f} {z + 0.003:.4f} 0 0 0</pose><geometry><cylinder><radius>{0.3 * min(a, b):.3f}</radius><length>0.004</length></cylinder>'
            f'</geometry>{_paint((0.85, 0.85, 0.82))}</visual><visual name="pad_middle"><pose>{x:.4f} {y:.4f} {z + 0.005:.4f} 0 0 0</pose><geometry><cylinder>'
            f'<radius>{0.24 * min(a, b):.3f}</radius><length>0.004</length></cylinder></geometry>{_paint((0.12, 0.13, 0.14))}</visual>')
    for k, (i, j) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1)) if p.posts else ()):
        out += (f'<visual name="pad_post_{k}"><pose>{x + 0.42 * i * a:.4f} {y + 0.42 * j * b:.4f} {z - 0.06 - 0.5 * p.posts:.4f} 0 0 0</pose><geometry><cylinder>'
                f'<radius>0.03</radius><length>{p.posts}</length></cylinder></geometry>{_paint((0.5, 0.52, 0.54))}</visual>')
    return out


def link_shapes(glb, folder, name, centers):
    """Write the pieces of each link of a robot with joints as a file of its own, seen from the middle of the link. Returns the paths.

    The nodes of the shape file name their link. centers: distance of the middle of each link ahead of the origin of the shape file, in m."""
    data = Path(glb).read_bytes()
    size = struct.unpack('<I', data[12:16])[0]
    j, blob, paths = json.loads(data[20:20 + size]), data[28 + size:], []
    for i, x in enumerate(centers):
        out = {k: j[k] for k in ('asset', 'extensionsUsed', 'materials') if k in j}
        out.update(scene=0, scenes=[{'nodes': [0]}], nodes=[{'name': f'{name}_link_{i + 1}', 'children': []}], meshes=[], accessors=[], bufferViews=[])
        rest = bytearray()

        def take(a):
            a = dict(j['accessors'][a])
            view = dict(j['bufferViews'][a['bufferView']])
            piece = blob[view.get('byteOffset', 0):view.get('byteOffset', 0) + view['byteLength']]
            view.update(buffer=0, byteOffset=len(rest))
            rest.extend(piece + b'\0' * (-len(piece) % 4))
            a['bufferView'] = len(out['bufferViews'])
            out['bufferViews'].append(view)
            out['accessors'].append(a)
            return len(out['accessors']) - 1

        for node in j['nodes']:
            if node.get('extras', {}).get('link') != i or 'mesh' not in node:
                continue
            mesh = {'name': node['name'], 'primitives': [{**q, 'attributes': {k: take(a) for k, a in q['attributes'].items()}, 'indices': take(q['indices'])}
                                                         for q in j['meshes'][node['mesh']]['primitives']]}
            at = node.get('translation', [0.0, 0.0, 0.0])
            out['nodes'][0]['children'].append(len(out['nodes']))
            out['nodes'].append({**{k: v for k, v in node.items() if k != 'extras'}, 'mesh': len(out['meshes']), 'translation': [at[0] - float(x), *at[1:]]})
            out['meshes'].append(mesh)
        out['buffers'] = [{'byteLength': len(rest)}]
        text = json.dumps(out, separators=(',', ':')).encode()
        text += b' ' * (-len(text) % 4)
        paths.append(Path(folder) / f'{name}_link_{i + 1}.glb')
        paths[-1].write_bytes(struct.pack('<3I', 0x46546C67, 2, 28 + len(text) + len(rest)) + struct.pack('<2I', len(text), 0x4E4F534A) + text
                              + struct.pack('<2I', len(rest), 0x004E4942) + bytes(rest))
    return paths


def _links(name, sim, folder, glb):
    """A robot with joints as one model for each link. The simulator sends their poses, see VehicleInterface.link_poses.

    Without a shape file every link is a cylinder."""
    v, out = sim.vehicle, []
    middle, turn = v.middles()
    ends = np.append(0.0, np.cumsum(v.length))
    centers = 0.5 * (ends[1:] + ends[:-1])
    shapes = link_shapes(glb, folder, name, centers - centers[v.base]) if glb.is_file() else None
    for i, (p, R) in enumerate(zip(sim.position + middle @ sim.R.T, sim.R @ turn)):
        e = euler_from_rotation(R)
        if shapes:
            out.append(f'<model name="{name}_link_{i + 1}"><static>true</static><pose>{_pose((p[1], p[0], -p[2]), np.pi / 2 - e[2], -e[1], e[0])}</pose><link name="link">'
                       f'<visual name="visual"><pose>0 0 0 {np.pi / 2:.6f} 0 0</pose><geometry><mesh><uri>file://{shapes[i].resolve().as_posix()}</uri></mesh></geometry>'
                       f'</visual></link></model>')
            continue
        out.append(f'<model name="{name}_link_{i + 1}"><static>true</static><pose>{_pose((p[1], p[0], -p[2]), np.pi / 2 - e[2], -e[1], e[0])}</pose><link name="link">'
                   f'<visual name="visual"><pose>0 0 0 0 {np.pi / 2:.6f} 0</pose><geometry><cylinder><radius>{v.radius}</radius><length>{0.94 * v.length[i]:.3f}</length></cylinder>'
                   f'</geometry>{_paint((0.02, 0.02, 0.023) if i % 2 else (0.8, 0.4, 0.006))}</visual></link></model>')
    return out


def _gripper(g):
    """The gripper in forward, left, up. Its jaws stand half open, they do not move in Gazebo."""
    x, y, z = g.at * [1.0, -1.0, -1.0]
    out = (f'<visual name="gripper_tube"><pose>{x - 0.17:.4f} {y:.4f} {z:.4f} 0 {np.pi / 2:.6f} 0</pose><geometry><cylinder><radius>0.019</radius><length>0.18</length>'
           f'</cylinder></geometry>{_paint((0.02, 0.1, 0.3))}</visual>')
    for k, s in enumerate((-1.0, 1.0)):
        a = 0.25 * g.opening
        out += (f'<visual name="gripper_jaw_{k}"><pose>{x - 0.035:.4f} {y + s * (0.5 * a + 0.006):.4f} {z:.4f} 0 0 {s * np.arctan2(a, 0.08):.4f}</pose>'
                f'<geometry><box><size>0.085 0.008 0.014</size></box></geometry>{_paint((0.03, 0.03, 0.035))}</visual>')
    return out


WAKE = 16 + 8 * POINTS  # numbers for each ship in the message to the plugin, the same as kWake in sea.cpp


def wake_values(agents):
    """What the plugin of the sea needs to draw the waves of the ships, WAKE numbers for each (east, north, up).

    The order is that of the ships in the world: surface vehicles in the order of the scenario.
    """
    out = []
    for a in [a for a in agents if a.sim.vehicle.on_surface and a.sim.vehicle.kind != 'platform'][:MOST_SHIPS]:
        near = a.sim.ocean.neighbors
        h = near.hull if near is not None else None
        if h is None or h.time is None:
            out += [0.0] * WAKE
            continue
        waves = h.makes_waves
        course = h.velocity / h.speed if h.speed > 1e-6 else (1.0, 0.0)
        height, distance, breaks = h.bow
        depth = h.table.depth if waves and np.isfinite(h.table.depth) else 1e9
        out += [h.east, h.north, course[1], course[0], h.speed if waves else 0.0, 9.81 / h.speed ** 2 if waves else 1.0, depth,
                h.table.edge if waves else 1.0, h.reach if waves else 0.0, height, distance, float(breaks),
                h.ground[1], h.ground[0], near.entry, h.time]
        if waves:  # two groups of four numbers for each row, the last two are the same everywhere
            more = np.broadcast_to([h.table.bend, 2.0 * h.table.fast + h.table.split], (POINTS, 2))
            out += np.column_stack([h.table.rows, more]).ravel().tolist()
        else:
            out += [0.0] * (8 * POINTS)
    return out


def deck_values(agents):
    """The water on the decks for the plugin of the sea: depth in m, speed forward and to port in m/s at every corner of the cells.

    The order is that of the ships in the world, and of the wells of each ship. The values follow those of wake_values().
    """
    out = []
    for a in [a for a in agents if a.sim.vehicle.on_surface and a.sim.vehicle.kind != 'platform'][:MOST_SHIPS]:
        sim = a.sim
        for w in sim.deck.wells:
            n, m = w.shape
            total, count = np.zeros((3, n + 1, m + 1)), np.zeros((n + 1, m + 1))
            for i, j in ((0, 0), (0, 1), (1, 0), (1, 1)):  # each corner gets the mean of its cells
                total[:, i:n + i, j:m + j] += np.stack([w.h, *w.q]) * w.open
                count[i:n + i, j:m + j] += w.open
            h, qx, qy = total / np.maximum(count, 1.0)
            if w.wet:
                # Where the sea stands higher than the edge, both surfaces meet there.
                rim = np.zeros((n + 1, m + 1), bool)
                rim[[0, -1]] = rim[:, [0, -1]] = True
                q = sim.position + w.corners[rim] * [1.0, 1.0, -1.0] @ sim.R.T
                level = q[:, 2] + sim.ocean.elevation(q[:, 0], q[:, 1], sim.t)
                wall = np.full((n + 1, m + 1), np.inf)
                wall[w.ei, w.ej] = wall[w.ei + 1, w.ej] = wall[w.ei, w.ej + 1] = wall[w.ei + 1, w.ej + 1] = w.wall.max()
                h[rim] = np.where(level > wall[rim], np.maximum(h[rim], level), h[rim])
            deep = np.maximum(h, 0.02)
            out += np.stack([h, qx / deep, -qy / deep], -1).ravel().tolist()
    return out


def _deck_text(ships):
    """Points and triangles of the decks for the plugin of the sea, in the axes of Gazebo."""
    out = ''
    for v in ships:
        for w in v['wells']:
            n, m = w.shape
            i, j = np.nonzero(w.open)
            a = i * (m + 1) + j
            both = np.concatenate([np.stack([a, a + 1, a + m + 1], 1), np.stack([a + 1, a + m + 2, a + m + 1], 1)])
            points = (w.corners * [1.0, -1.0, 1.0]).reshape(-1, 3)
            out += (f'<deck><ship>{v["name"]}</ship><columns>{m + 1}</columns><points>{" ".join(f"{x:.3f}" for x in points.ravel())}</points>'
                    f'<triangles>{" ".join(map(str, both.ravel()))}</triangles></deck>')
    return out


def write_world(scenario, folder, seed=None, cameras=(), chase=()):
    """Write the world of a scenario (name, file or dictionary) into a folder. Returns the path of world.sdf.

    cameras: more fixed cameras, tuples (name, east, north, up, yaw, pitch) with angles in degrees.
    chase: more cameras that follow a vehicle, tuples (name, vehicle, distance, height, angle). 0 deg is behind it.
    """
    cfg = scenario if isinstance(scenario, dict) else load_scenario(scenario)
    world, agents, _ = build_scenario(cfg, seed)
    folder = Path(folder).resolve()
    folder.mkdir(parents=True, exist_ok=True)
    ocean = next(iter(agents.values())).sim.ocean
    view = cfg.get('view') or {}
    loose = next((a.objects for a in agents.values() if a.objects), None) or {}
    names = [*agents, *loose, *(c[0] for c in (*cameras, *chase)), 'sea', 'ground', 'structures', 'sun', 'chase']
    twice = sorted({n for n in names[:len(agents) + len(loose) + len(cameras) + len(chase)] if names.count(n) > 1})
    if twice:
        raise ValueError(f"Gazebo needs a different name for every vehicle, object and camera. Rename: {', '.join(twice)}")
    entries = [_vehicle(n, a) for n, a in agents.items()]
    ships = [v for v in entries if v.get('hull')][:MOST_SHIPS]
    for v in ships:
        v['wells'] = agents[v['name']].sim.deck.wells
    look = {k: view.get(k) for k in ('sun', 'sun_from')}
    sun, light, gain, above = kept('sky', sorted(look.items()), lambda: _sky(folder, view), folder, ['sky.dds', 'light.dds', 'mirror.dds'])
    shining = [(n, q) for n, a in agents.items() if not a.sim.vehicle.on_surface for q in a.lamps]
    # The strength of a lamp in the unit of the sunlight of the picture
    unit = float(light @ [0.21, 0.72, 0.07]) / sun_lux(np.degrees(np.arcsin(sun[2])))
    _sea(folder, ocean, world, ships, sun, light, above, gain, min(len(shining), MOST_LAMPS), float(np.clip(view.get('white_balance', 0.2), 0.0, 1.0)))
    here = folder.as_uri() if folder.drive == '' else folder.as_posix()
    files = folder.as_posix()
    models = []
    if world is not None and world.terrain is not None:
        t = world.terrain
        kept('ground', (t.height, t.origin, t.spacing), lambda: _ground(folder / 'ground.glb', t), folder, ['ground.glb'])
        models.append(f'<model name="ground"><static>true</static><link name="link"><visual name="visual"><cast_shadows>false</cast_shadows>'
                      f'<geometry><mesh><uri>{here}/ground.glb</uri></mesh></geometry></visual></link></model>')
    if world is not None and world.structures:
        _structures(folder / 'structures.glb', world)
        models.append(f'<model name="structures"><static>true</static><link name="link"><visual name="visual"><geometry><mesh>'
                      f'<uri>{here}/structures.glb</uri></mesh></geometry></visual></link></model>')
    focus = view.get('focus') if view.get('focus') in agents else entries[0]['name']
    for v in entries:
        p, a = agents[v['name']].sim.position, agents[v['name']].sim.euler
        L, B, H = v['size']
        glb = VIEWER / 'models' / f"{v['model']}.glb"
        shape = (f'<pose>0 0 0 {np.pi / 2:.6f} 0 0</pose><geometry><mesh><uri>file://{glb.as_posix()}</uri></mesh></geometry>' if glb.is_file()
                 else f'<geometry><box><size>{L} {B} {H}</size></box></geometry>')
        eye = ''.join(f'<link name="{n}_link"><pose>{_pose(c.position * [1.0, -1.0, -1.0], -c.pan, c.tilt)}</pose>'
                      + _camera(n, f'{v["name"]}/{n}', (c.width, c.height), c.fov, c.rate, f'{v["name"]}/{n}', c.noise) + '</link>'
                      for n, c in agents[v['name']].cameras.items())
        if agents[v['name']].sim.vehicle.joints:
            models += _links(v['name'], agents[v['name']].sim, folder, VIEWER / 'models' / f"{v['model']}.glb")
            shape = '<geometry><sphere><radius>0.01</radius></sphere></geometry>'
        if agents[v['name']].kind == 'platform':
            shape, more = _platform(v['name'], agents[v['name']].sim, folder)
            models += more
        hand = '' if agents[v['name']].gripper is None else _gripper(agents[v['name']].gripper)
        hand += '' if agents[v['name']].pad is None else _pad(agents[v['name']].pad)
        models.append(f'<model name="{v["name"]}"><static>true</static><pose>{_pose((p[1], p[0], -p[2]), np.pi / 2 - a[2], -a[1], a[0])}</pose>'
                      f'<link name="base_link"><visual name="visual">{shape}</visual>{hand}</link>{eye}</model>')
    models += [_object(o) for o in loose.values()]
    lead = next(v for v in entries if v['name'] == focus)
    turbine = getattr(agents[focus].sim.vehicle, 'turbine', None)
    reach = 1.5 * max(*lead['size'], 0.0 if turbine is None else turbine.height) + 1.0
    own = view.get('camera') or {}
    chase = [('chase', focus, float(own.get('distance', reach)), float(own.get('height', 0.42 * reach)), float(own.get('angle', 32.0))), *chase]
    wide = {} if own.get('fov') is None else {'fov': round(2.0 * float(np.arctan(np.tan(np.radians(own['fov']) / 2.0) * 16.0 / 9.0)), 4)}
    for name, *_ in chase:
        models.append(f'<model name="{name}"><static>true</static><pose>0 0 {reach} 0 0 0</pose><link name="link">{_camera("camera", "/" + name, **(wide if name == "chase" else {}))}</link></model>')
    chasers = ''.join(f'<chase><name>{n}</name><target>{v}</target><distance>{d:.2f}</distance><height>{h:.2f}</height><angle>{a}</angle></chase>'
                      for n, v, d, h, a in chase)
    for name, east, north, up, yaw, pitch in cameras:
        models.append(f'<model name="{name}"><static>true</static><pose>{_pose((east, north, up), np.radians(yaw), np.radians(pitch))}</pose>'
                      f'<link name="link">{_camera("camera", "/" + name)}</link></model>')
    textures = ''.join(f'<texture><name>{n}</name><file>{files}/{f}</file>{extra}</texture>' for n, f, extra in (
        ('uEnv', 'light.dds', '<cube>true</cube>'), ('uFoam', 'foam.dds', ''), ('uChart', 'chart.dds', ''), ('uChart', 'chart.dds', '<vertex>true</vertex>'),
        ('uBack', 'back.dds', ''), ('uBack', 'back.dds', '<vertex>true</vertex>'), ('uBend', 'bend.dds', ''), ('uBend', 'bend.dds', '<vertex>true</vertex>'),
        ('uCaustic', 'caustics.dds', ''), ('uNoise', 'noise.dds', ''), *((f'uSlopes{i}', f'ripples{i}.dds', '') for i in range(len(TILES)))))
    hulls = ''.join(f'<ship><name>{v["name"]}</name><length>{v["hull"][0]}</length><beam>{v["hull"][1]}</beam><draft>{v["hull"][2]}</draft>'
                    f'<offset>{v["hull"][3]}</offset></ship>' for v in ships) + _deck_text(ships)
    hulls += ''.join(f'<lamp><vehicle>{n}</vehicle><place>{_triple(q["position"] * [1, -1, -1])}</place><direction>{_triple(q["direction"] * [1, -1, -1])}</direction>'
                     f'<strength>{q["candela"] * unit:.6g}</strength><width>{q["width"]:.4f}</width></lamp>' for n, q in shining)
    hulls += ''.join(f'<body><name>{v["name"]}</name><size>{_triple(v["size"])}</size></body>' for v in entries)
    # The camera of Gazebo has no exposure. The lights are chosen so that white paint has the same brightness as in the viewer.
    direct, around = lights(sun, light, above, gain)
    sdf = f'''<?xml version="1.0"?>
<!-- Written by: oceantwin gazebo. The vehicles are moved by the OceanTwin simulator, not by the physics of Gazebo. -->
<sdf version="1.10">
<world name="oceantwin">
<physics name="none" type="ignored"><max_step_size>0.01</max_step_size><real_time_factor>1.0</real_time_factor></physics>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<plugin filename="oceantwin_poses" name="oceantwin::Poses"><topic>/oceantwin/poses</topic>{chasers}</plugin>
<scene><ambient>{' '.join(f'{x:.4f}' for x in around)} 1</ambient><background>0.5 0.6 0.7 1</background><shadows>true</shadows><grid>false</grid><sky/></scene>
<light type="directional" name="sun"><cast_shadows>true</cast_shadows><direction>{' '.join(f'{-x:.5f}' for x in sun)}</direction><diffuse>{' '.join(f'{x:.4f}' for x in direct / direct.max())} 1</diffuse><specular>{' '.join(f'{x:.4f}' for x in direct / direct.max())} 1</specular><intensity>{direct.max():.4f}</intensity></light>
<model name="sea"><static>true</static><link name="link"><visual name="surface"><cast_shadows>false</cast_shadows><geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>
<plugin filename="oceantwin_sea" name="oceantwin::Sea"><vertex>{files}/sea.vert.glsl</vertex><fragment>{files}/sea.frag.glsl</fragment><spray_vertex>{files}/spray.vert.glsl</spray_vertex><spray_fragment>{files}/spray.frag.glsl</spray_fragment><deck_vertex>{files}/deck.vert.glsl</deck_vertex><deck_fragment>{files}/deck.frag.glsl</deck_fragment><water_vertex>{files}/water.vert.glsl</water_vertex><water_fragment>{files}/water.frag.glsl</water_fragment><seabed_vertex>{files}/seabed.vert.glsl</seabed_vertex><seabed_fragment>{files}/seabed.frag.glsl</seabed_fragment><solid_vertex>{files}/solid.vert.glsl</solid_vertex><solid_fragment>{files}/solid.frag.glsl</solid_fragment><picture_fragment>{files}/picture.frag.glsl</picture_fragment><clouds>{CLOUDS}</clouds><layers>{LAYERS}</layers><lamps>{min(len(shining), MOST_LAMPS)}</lamps><sky>{files}/sky.dds</sky><mirror>{files}/mirror.dds</mirror>{textures}{hulls}</plugin></visual></link></model>
{chr(10).join(models)}
</world>
</sdf>
'''
    path = folder / 'world.sdf'
    path.write_text(sdf, encoding='utf-8', newline='\n')
    return path


def lights(sun, light, above, gain):
    """Color of the sun and of the surroundings for Gazebo.

    Gazebo shows the light as it is, the viewer uses a film curve. For a gray surface both give the same picture.
    """
    gray = 0.35
    shade = gray / np.pi * 0.8 * above  # walls see half of the sky, and the sea below it
    lit = shade + gray / np.pi * light
    a, b = _linear(display(shade * gain)), _linear(display(lit * gain))
    return (b - a) / gray, a / gray
