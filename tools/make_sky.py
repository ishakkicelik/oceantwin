"""Draw the skies for Gazebo with the sky model of the viewer.

    python tools/make_sky.py replay.html

Writes one panorama for each height of the sun to oceantwin_core/gazebo_assets. The sun is in the middle, columns
are the azimuth, rows are the square root of the elevation, so there are more rows near the horizon.
"""
import base64
import io
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image

from capture import Browser

OUT = Path(__file__).resolve().parents[1] / 'oceantwin_core' / 'oceantwin_core' / 'gazebo_assets'
SKIES = {'low': (14, 0.35), 'mid': (33, 0.45), 'high': (56, 0.30)}  # height of the sun in deg, cloud cover

READ = """(async () => {
  sky.start(%f * Math.PI / 180, 0, %f, 1.2, 1); while (!sky.work(1)) { gl.finish(); await new Promise(f => setTimeout(f, 5)); }
  const w = SKY.W, h = SKY.H, p = new Float32Array(w * h * 4); gl.bindFramebuffer(gl.FRAMEBUFFER, sky.map.f || sky.map.fbo || sky.map.frame);
  gl.readPixels(0, 0, w, h, gl.RGBA, gl.FLOAT, p); const q = new Uint8Array(w * h * 6), v = new DataView(q.buffer);
  for (let i = 0; i < w * h; i++) for (let k = 0; k < 3; k++) v.setUint16(6 * i + 2 * k, Math.max(0, Math.min(65535, Math.round((Math.log2(Math.max(p[4 * i + k], 1e-7)) + 24) * 2000))), true);
  let s = ''; for (let i = 0; i < q.length; i += 32768) s += String.fromCharCode.apply(null, q.subarray(i, i + 32768));
  return {error: gl.getError(), light: sky.sunLight, around: sky.around, data: btoa(s), w, h}; })()"""


def agx(c):
    """Display transform of the viewer (AgX, fit by B. Wrensch), values as in an image file."""
    A = np.array([[.842479062253094, .0423282422610123, .0423756549057051], [.0784335999999992, .878468636469772, .0784336],
                  [.0792237451477643, .0791661274605434, .879142973793104]])
    B = np.array([[1.19687900512017, -.0528968517574562, -.0529716355144438], [-.0980208811401368, 1.15190312990417, -.0980434501171241],
                  [-.0990297440797205, -.0989611768448433, 1.15107367264116]])
    c = np.clip((np.log2(np.maximum(c @ A, 1e-10)) + 12.47393) / 16.5, 0, 1)
    d = c * c
    e = d * d
    c = 15.5 * e * d - 40.14 * e * c + 31.96 * e - 6.868 * d * c + .4298 * d + .1191 * c - .00232
    lum = c @ [.2126, .7152, .0722]
    c, lum = np.maximum(c, 0) ** 1.22, lum[..., None] ** 1.22
    return np.clip((lum + 1.28 * (c - lum)) @ B, 0, 1)


def main():
    b = Browser(Path(sys.argv[1]).resolve().as_uri(), (640, 360))
    info = {}
    try:
        b.ready()
        for name, (height, cover) in SKIES.items():
            r = b.run(READ % (height, cover))
            x = np.frombuffer(base64.b64decode(r['data']), '<u2').reshape(r['h'], r['w'], 3)
            sky = 2.0 ** (x / 2000.0 - 24.0)
            level = float(np.mean(np.log2(sky[: r['h'] // 2] @ [.27, .67, .06])))
            gain = 0.20 * 2.0 ** (-level) * 1.7
            picture = Image.fromarray(np.round(255 * agx(sky[::-1] * gain)).astype(np.uint8))
            data = io.BytesIO()
            picture.save(data, 'JPEG', quality=92, subsampling=0)
            (OUT / f'sky_{name}.jpg').write_bytes(data.getvalue())
            info[name] = {'sun': height, 'clouds': cover, 'gain': gain, 'sun_light': [float(q) for q in r['light']], 'around': [float(q) for q in r['around']]}
            print(name, r['error'], len(data.getvalue()) // 1000, 'kB', info[name], 'level', level, 'zenith', sky[-1].mean(0), 'horizon', sky[5].mean(0))
        (OUT / 'skies.json').write_text(json.dumps(info, indent=1), encoding='utf-8')
    finally:
        b.close()


if __name__ == '__main__':
    main()
