"""Pages of the book as pictures: python tools/look.py folder [first] [last] [pages on one picture]"""
import sys
from pathlib import Path

import fitz
from PIL import Image

import os
pdf = Path(os.environ.get('LOOK_AT') or Path(__file__).parents[1] / 'OceanTwin_Book.pdf')
folder = Path(sys.argv[1])
folder.mkdir(parents=True, exist_ok=True)
d = fitz.open(pdf)
first, last = int(sys.argv[2]) if len(sys.argv) > 2 else 1, int(sys.argv[3]) if len(sys.argv) > 3 else len(d)
per = int(sys.argv[4]) if len(sys.argv) > 4 else 3
for start in range(first, min(last, len(d)) + 1, per):
    pages = [d[i - 1].get_pixmap(dpi=112 if per > 2 else 150) for i in range(start, min(start + per, last + 1, len(d) + 1))]
    ims = [Image.frombytes('RGB', (p.width, p.height), p.samples) for p in pages]
    sheet = Image.new('RGB', (sum(i.width for i in ims) + 12 * (len(ims) - 1), ims[0].height), (120, 120, 120))
    x = 0
    for i in ims:
        sheet.paste(i, (x, 0))
        x += i.width + 12
    sheet.save(folder / f'p{start:03d}.png')
