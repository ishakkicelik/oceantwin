"""Pictures of the 3-D models of the vehicles on a white ground. Run with Blender:
blender -b --factory-startup -t 3 -P render_vehicles.py -- [names]"""
import sys
from math import radians
from pathlib import Path

import bpy
from mathutils import Vector

HERE = Path(__file__).resolve().parent
MODELS = HERE.parents[1] / 'oceantwin_core' / 'oceantwin_core' / 'viewer' / 'models'
names = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []
names = names or sorted(p.stem for p in MODELS.glob('*.glb'))

for name in names:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    s = bpy.context.scene
    bpy.ops.import_scene.gltf(filepath=str(MODELS / f'{name}.glb'))
    points = [o.matrix_world @ Vector(c) for o in s.objects if o.type == 'MESH' for c in o.bound_box]
    low, high = (Vector(f(p[i] for p in points) for i in range(3)) for f in (min, max))
    size, middle = high - low, 0.5 * (low + high)
    print('SIZE', name, tuple(round(x, 2) for x in size), tuple(round(x, 2) for x in middle))
    L = max(size)
    world = bpy.data.worlds.new('w'); s.world = world; world.use_nodes = True
    b = next(n for n in world.node_tree.nodes if n.type == 'BACKGROUND'); b.inputs[0].default_value = 0.93, 0.96, 1.0, 1.0; b.inputs[1].default_value = 0.75
    sun = bpy.data.lights.new('sun', 'SUN'); sun.energy, sun.angle = 3.0, radians(14)
    o = bpy.data.objects.new('sun', sun); o.rotation_euler = radians(42), radians(12), radians(-35); s.collection.objects.link(o)
    cam = bpy.data.cameras.new('c'); cam.type, cam.ortho_scale = 'PERSP', 1.0; cam.lens = 85
    c = bpy.data.objects.new('c', cam); s.collection.objects.link(c); s.camera = c
    way = Vector((0.80, -1.0, 0.42)).normalized()
    c.location = middle + way * L * (3.4 if size.z < 0.65 * L else 4.2)
    c.rotation_euler = (middle - c.location).to_track_quat('-Z', 'Y').to_euler()
    cam.clip_end = 100 * L; cam.clip_start = 0.01 * L
    engines = [e.identifier for e in s.render.bl_rna.properties['engine'].enum_items]
    s.render.engine = next((e for e in ('BLENDER_EEVEE', 'BLENDER_EEVEE_NEXT') if e in engines), 'BLENDER_EEVEE')
    s.render.resolution_x, s.render.resolution_y = 1400, 900
    s.render.film_transparent = True
    s.view_settings.view_transform = 'Standard'
    s.render.image_settings.file_format = 'PNG'; s.render.image_settings.color_mode = 'RGBA'
    s.render.threads_mode, s.render.threads = 'FIXED', 3
    s.render.filepath = str(HERE / 'vehicles' / f'{name}.png')
    bpy.ops.render.render(write_still=True)
