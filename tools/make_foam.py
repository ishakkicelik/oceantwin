"""Make the foam picture of the sea: strands of bubbles around holes of many sizes, without a seam at the edge.

    python tools/make_foam.py [preview.png]

The gray value x of a pixel means: this place is white when more than the part 1 - x of the surface is covered.
So the shader needs only one threshold, and the covered area is exactly the wanted one.
"""
import sys
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial import cKDTree

OUT = Path(__file__).resolve().parents[1] / 'oceantwin_core' / 'oceantwin_core' / 'gazebo_assets' / 'foam.png'
N, SIZE = 1024, 4.0  # pixels, m


def noise(rng, waves, power=1.6):
    """Smooth periodic field with mean 0 and deviation 1, most of it at `waves` waves per tile and above."""
    k = np.hypot(*np.meshgrid(np.fft.fftfreq(N, 1 / N), np.fft.fftfreq(N, 1 / N), indexing='ij'))
    a = np.where(k > 0, (1 + (k / waves) ** 2) ** (-power), 0) * (k >= 0.6 * waves)
    f = np.real(np.fft.ifft2(np.fft.fft2(rng.normal(size=(N, N))) * a))
    return (f - f.mean()) / f.std()


def web(rng, p, cell, thick):
    """1 on the walls between bubbles of the size cell, falling to 0 inside them."""
    m = int(round(SIZE / cell))
    g = (np.stack(np.meshgrid(np.arange(m), np.arange(m), indexing='ij'), -1).reshape(-1, 2) + rng.random((m * m, 2))) * SIZE / m
    g = g[rng.random(len(g)) < 0.72] % SIZE  # missing points make holes of different size
    d, _ = cKDTree(g, boxsize=SIZE).query(p % SIZE, k=2, workers=-1)
    return np.exp(-((d[:, 1] - d[:, 0]) / (thick * cell)) ** 1.3).reshape(N, N)


def equalize(f):
    out = np.empty(N * N)
    out[np.argsort(f, axis=None)] = (np.arange(N * N) + 0.5) / (N * N)
    return out.reshape(N, N)


def make(seed=4):
    rng = np.random.default_rng(seed)
    q = (np.arange(N) + 0.5) * SIZE / N
    p = np.stack(np.meshgrid(q, q, indexing='ij'), -1)
    bend = np.stack([noise(rng, 3), noise(rng, 3)], -1) * 0.10 + np.stack([noise(rng, 12), noise(rng, 12)], -1) * 0.022
    p = (p + bend).reshape(-1, 2)
    thick = lambda waves, spread: np.exp(spread * noise(rng, waves)).ravel()
    big = web(rng, p, 0.50, 0.20 * thick(5, 0.45))
    middle = web(rng, p, 0.19, 0.24 * thick(9, 0.45))
    small = web(rng, p, 0.07, 0.30 * thick(20, 0.35))
    tiny = web(rng, p, 0.026, 0.34 * np.ones(N * N))
    patches = noise(rng, 2.0, 1.3)
    f = 0.62 * big + 0.42 * middle * (0.45 + 0.55 * big) + 0.20 * small + 0.10 * tiny + 0.17 * patches + 0.05 * noise(rng, 60, 1.0)
    return equalize(f)


def preview(foam, path):
    """The picture on dark water for four parts of covered area."""
    out = []
    for cover in (0.08, 0.25, 0.5, 0.8):
        x = foam - (1 - cover)
        a = np.clip(x / 0.16 + 0.12, 0, 1)
        a = a * a * (3 - 2 * a)
        light = 0.55 + 0.45 * np.clip(x / 0.45, 0, 1)
        c = np.array([0.015, 0.055, 0.075]) * (1 - a[..., None]) + np.array([0.80, 0.84, 0.86]) * (a * light)[..., None]
        out.append(np.where(c < 0.0031308, 12.92 * c, 1.055 * np.maximum(c, 1e-6) ** (1 / 2.4) - 0.055))
    Image.fromarray((255 * np.clip(np.vstack([np.hstack(out[:2]), np.hstack(out[2:])]), 0, 1)).astype(np.uint8)).resize((1400, 1400), Image.LANCZOS).save(path)


if __name__ == '__main__':
    foam = make()
    Image.fromarray(np.round(255 * foam).astype(np.uint8)).save(OUT, optimize=True)
    print(OUT, OUT.stat().st_size // 1000, 'kB')
    if len(sys.argv) > 1:
        preview(foam, sys.argv[1])
