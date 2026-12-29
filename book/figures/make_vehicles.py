"""One picture with all vehicles, made from the files of render_vehicles.py. Run: python make_vehicles.py"""
from style import *
from PIL import Image

NAMES = [('bluerov2', 'BlueROV2', '0.46 m'), ('bluerov2_heavy', 'BlueROV2 Heavy', '0.46 m'), ('rexrov2', 'RexROV 2', '2.6 m'),
         ('eelume', 'Eelume', '5.95 m'), ('remus100', 'REMUS 100', '1.6 m'), ('lauv_marie', 'LAUV Marie', '2.15 m'),
         ('micro_auv', 'Micro AUV', '0.9 m'), ('otter', 'Otter', '2.0 m'), ('survey_boat', 'Survey boat', '4.2 m'),
         ('survey_usv', 'Survey USV', '9.0 m'), ('artemis', 'ARTEMIS 56', '56 m'), ('supply_vessel', 'Supply vessel', '83 m'),
         ('nivalis', 'NIVALIS', '125 m'), ('container_ship', 'Container ship', '175 m')]
HIGH = 166  # mm
f = plt.figure(figsize=(133 / 25.4, HIGH / 25.4), layout='none')
places = [(0.335 * k, 0.83 - 0.2 * row, 0.325, 0.16) for row in range(4) for k in range(3)] + [(0.0, 0.025, 0.49, 0.165), (0.51, 0.025, 0.49, 0.165)]
for (name, title, size), box in zip(NAMES, places):
    im = Image.open(HERE / 'vehicles' / f'{name}.png').convert('RGBA')
    im = im.crop(im.getbbox())
    w, h = box[2] * 133, box[3] * HIGH
    im.thumbnail((int(w / 25.4 * 300), int(h / 25.4 * 300)), Image.LANCZOS)
    a = f.add_axes(box); a.imshow(im, interpolation='none'); a.axis('off')
    f.text(box[0] + box[2] / 2, box[1] - 0.013, f'{title}, {size}', ha='center', va='center', fontsize=8, color=INK)
f.savefig(HERE / 'vehicles.png', dpi=300); plt.close(f)
