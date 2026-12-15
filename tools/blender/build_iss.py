"""Builds assets/models/iss.glb from the NASA 3D Resources "International Space Station (ISS) (D) (IGOAL)" model.

The source (2.7 M triangles, ~280 MB) is reduced for real-time use: hand rails and other tiny details
are dropped, dense meshes are decimated and textures are scaled down. Solar array wings are kept as
separate parts ("arraysPort" / "arraysStbd") so the renderer can turn them toward the Sun.

Usage: python build_iss.py -- <decompressed ISS glb> <out dir> [preview dir] [target triangles]
Game axes: X = flight direction, Y = zenith, Z = starboard (metres).
"""
import sys, os, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *

args = sys.argv[sys.argv.index('--') + 1:]
SRC, OUT = args[0], args[1]
PREV = args[2] if len(args) > 2 and args[2] != '-' else None
TARGET = int(args[3]) if len(args) > 3 else 450000

t0 = time.time()
reset()
objs = import_glb(SRC)
meshes = [o for o in objs if o.type == 'MESH']
print('imported', len(meshes), 'meshes in', round(time.time() - t0, 1), 's')

# drop details too small to see from a docking approach
DROP = ('Handrail', 'HandRail', 'Handrails', 'Connectors', 'Antenna_Small', 'Bolts', 'Cable')
for o in list(meshes):
    if any(k in o.name for k in DROP):
        bpy.data.objects.remove(o)
        meshes.remove(o)

# make every mesh single-user with world transforms applied
for o in meshes:
    if o.data.users > 1:
        o.data = o.data.copy()
bpy.ops.object.select_all(action='DESELECT')
for o in meshes:
    o.select_set(True)
bpy.context.view_layer.objects.active = meshes[0]
bpy.ops.object.parent_clear(type='CLEAR_KEEP_TRANSFORM')
bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)

# overall extent -> metres (truss + arrays span about 109 m along source Y)
mn = V((1e9,) * 3); mx = -mn
for o in meshes:
    for v in o.data.vertices:
        mn = V(map(min, mn, v.co)); mx = V(map(max, mx, v.co))
span = mx.y - mn.y
scale = 109.0 / span
centre = V(((mn.x + mx.x) / 2, (mn.y + mx.y) / 2, 0.0))
print('source extent', [round(c, 2) for c in mn], [round(c, 2) for c in mx], 'scale', round(scale, 3))
# source: Node 2 / PMA-2 toward -X, zenith +Z, port trusses +Y. The source is a mirror image of the real
# station (left-handed: starboard Columbus ends up on the left), so this mapping mirrors it back.
M = axes((-1, 0, 0), (0, 0, 1), (0, -1, 0), scale) @ mathutils.Matrix.Translation(-centre)
for o in meshes:
    o.data.transform(M)
    o.data.flip_normals()

for o in meshes:
    if o.name in ('IDA2', 'IDA3'):
        vs = [v.co for v in o.data.vertices]
        print('PORT', o.name, 'face x', round(max(v.x for v in vs), 2), 'y', round(sum(v.y for v in vs) / len(vs), 2), 'z', round(sum(v.z for v in vs) / len(vs), 2),
              'top y', round(max(v.y for v in vs), 2))
total = sum(len(o.data.polygons) for o in meshes)
print('after drop', total, 'faces')
ratio = min(1.0, TARGET / max(1, total))
# decimate the dense meshes harder than the simple ones
for o in meshes:
    n = len(o.data.polygons)
    if n < 400:
        continue
    r = ratio if n < 20000 else ratio * 0.7
    if r >= 0.98:
        continue
    m = o.modifiers.new('dec', 'DECIMATE')
    m.ratio = max(0.04, r)
    m.use_collapse_triangulate = True
bpy.ops.object.select_all(action='DESELECT')
for o in meshes:
    o.select_set(True)
bpy.context.view_layer.objects.active = meshes[0]
bpy.ops.object.convert(target='MESH')
total = sum(len(o.data.polygons) for o in meshes)
print('after decimate', total, 'faces', round(time.time() - t0, 1), 's')

# group: solar array wings by side, everything else into "core"
def is_array(o):
    n = o.name.lower()
    return ('solar' in n or 'saw' in n or 'irosa' in n or 'array' in n) and 'radiator' not in n and 'russian' not in n and 'sm_' not in n and 'fgb' not in n
import numpy as _np
def principal_normal(o):
    S = _np.zeros((3, 3))
    for p in o.data.polygons:
        n = _np.array(p.normal); S += p.area * _np.outer(n, n)
    w, v = _np.linalg.eigh(S)
    return v[:, -1], w[-1] / max(1e-9, w.sum())
# The source poses the main wings at a 90 degree beta angle (cells facing along the truss). Re-pose every wing,
# together with the IROSA panels and fittings mounted on it, to beta = 0 (cells facing +X) by turning it about
# its long axis, so the renderer only has to turn the alpha joints toward the Sun.
import re
WINGS = {}
for o in meshes:
    m = re.match(r'^(P4|P6|S4|S6)_(?:Array_)?(\d[AB])(?:_Array)?$', o.name)
    if m:
        WINGS[m.group(1) + m.group(2)] = o
def wing_key(name):
    m = re.match(r'^(P4|P6|S4|S6)_(?:Array_)?(\d[AB])', name)
    if m:
        return m.group(1) + m.group(2)
    m = re.search(r'([PS])(\d)(\d[AB])', name)   # IROSA_..._P44A -> P4 + 4A
    if m and 'IROSA' in name:
        return m.group(1) + m.group(2) + m.group(3)
    return None
for key, w in WINGS.items():
    n, q = principal_normal(w)
    vs = [v.co for v in w.data.vertices]
    mn = V((min(v.x for v in vs), min(v.y for v in vs), min(v.z for v in vs)))
    mx = V((max(v.x for v in vs), max(v.y for v in vs), max(v.z for v in vs)))
    ext = mx - mn
    axis = max(range(3), key=lambda k: ext[k])            # long axis of the wing
    ax = V((1 if axis == 0 else 0, 1 if axis == 1 else 0, 1 if axis == 2 else 0))
    nn = V((float(n[0]), float(n[1]), float(n[2])))
    # angle about the long axis taking the panel normal onto the X axis (either face)
    tgt = V((1, 0, 0)) if axis != 0 else V((0, 1, 0))
    nn = (nn - ax * nn.dot(ax)).normalized()
    ang = math.atan2(ax.dot(nn.cross(tgt)), nn.dot(tgt))
    if abs(ang) > math.pi / 2:
        ang -= math.copysign(math.pi, ang)
    # hinge: the wing root end nearest the truss centre line
    c = (mn + mx) / 2
    root = V(c); root[axis] = mn[axis] if abs(mn[axis]) < abs(mx[axis]) else mx[axis]
    R = mathutils.Matrix.Translation(c) @ mathutils.Matrix.Rotation(ang, 4, ax) @ mathutils.Matrix.Translation(-c)
    members = [o for o in meshes if wing_key(o.name) == key]
    for o in members:
        o.data.transform(R)
    print('WING', key, 'long axis', 'XYZ'[axis], 'beta turn', round(math.degrees(ang), 1), 'deg,', len(members), 'objects')
groups = {'core': [], 'arraysPort': [], 'arraysStbd': []}
for o in meshes:
    if is_array(o):
        c = sum((o.matrix_world @ V(b) for b in o.bound_box), V()) / 8
        if abs(c.z) > 20:
            groups['arraysStbd' if c.z > 0 else 'arraysPort'].append(o)
            continue
    groups['core'].append(o)
print({k: len(v) for k, v in groups.items()})
for k, v in groups.items():
    if k != 'core': print('GROUP', k, sorted(o.name for o in v))
print('CORE', sorted(o.name for o in groups['core'] if any(t in o.name.lower() for t in ('saw','solar','array','irosa','p4','p6','s4','s6'))))
out = []
for name, os_ in groups.items():
    if not os_:
        continue
    bpy.ops.object.select_all(action='DESELECT')
    for o in os_:
        o.select_set(True)
    bpy.context.view_layer.objects.active = os_[0]
    if len(os_) > 1:
        bpy.ops.object.join()
    ob = bpy.context.view_layer.objects.active
    ob.name = name
    out.append(ob)

for ob in out:
    if ob.name.startswith('arrays'):
        # rest orientation of the wings about the truss axis (renderer turns them toward the Sun)
        import math
        sxx = syy = sxy = 0.0
        for p in ob.data.polygons:
            n = p.normal; w = p.area
            sxx += w * n.x * n.x; syy += w * n.y * n.y; sxy += w * n.x * n.y
        nx, ny = math.cos(0.5 * math.atan2(2 * sxy, sxx - syy)), math.sin(0.5 * math.atan2(2 * sxy, sxx - syy))
        print('REST', ob.name, 'normal angle (deg) about Z', round(math.degrees(math.atan2(ny, nx)), 1))
for ob in out:
    me = ob.data
    while len(me.uv_layers) > 1:
        me.uv_layers.remove(me.uv_layers[-1])
    for a in [a for a in me.color_attributes]:
        me.color_attributes.remove(a)
for img in bpy.data.images:
    if img.size[0] == 0:
        continue
    img.file_format = 'JPEG'
    n = img.name.lower()
    lim = 256 if ('metal' in n or 'rough' in n) else 512
    w, h = img.size
    if max(w, h) > lim:
        img.scale(max(1, w * lim // max(w, h)), max(1, h * lim // max(w, h)))
export(f'{OUT}/iss.glb', out)
print('exported', round(time.time() - t0, 1), 's')
if PREV:
    preview(f'{PREV}/iss', out, [(0.7, 0.6, 0.9), (-0.4, 1.0, -0.6)], samples=16)
