"""Builds assets/models/{orbiter,external_tank,srb}.glb from the NASA 3D Resources models.

Inputs (decompressed from Draco first, see tools/fetch_nasa_models.sh):
  Space_Shuttle__D_.glb, shuttleD_door_prt.glb, shuttleD_door_stb.glb, shuttleD_eng.glb, shuttleD_rcs.glb,
  External_tank.glb, Solid_Rocket_Booster.glb
Source models: NASA 3D Resources (https://github.com/nasa/NASA-3D-Resources), released without copyright.

Usage: python build_shuttle.py -- <raw dir> <out dir> [preview dir]
"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *

args = sys.argv[sys.argv.index('--') + 1:]
RAW, OUT = args[0], args[1]
PREV = args[2] if len(args) > 2 else None
IN = 0.0254  # source units are inches

# ---------------- Orbiter ----------------
# source body: nose +X, up -Y, port +Z.  game: Z nose, Y up, X port.
reset()
ORB = axes((0, 0, 1), (0, -1, 0), (1, 0, 0), IN)
SHIFT = mathutils.Matrix.Translation((0, 0.6, 17.07))   # nose tip at z = 36.5, belly at y = -2.95
body = join_meshes(import_glb(f'{RAW}/Space_Shuttle__D_.glb'), 'body')
transform(body, SHIFT @ ORB)
# payload bay doors: source x long, y span (port -), z vertical (up -)
DOOR = axes((0, -1, 0), (0, 0, -1), (1, 0, 0), IN)
doors = []
for side, name in (('prt', 'doorPort'), ('stb', 'doorStbd')):
    d = join_meshes(import_glb(f'{RAW}/shuttleD_door_{side}.glb'), name)
    transform(d, SHIFT @ DOOR)
    doors.append(d)
# hinge lines for the renderer (door rotates about +/-Z through these points)
for d in doors:
    mn, mx = bbox(d)
    print('HINGE', d.name, 'x', round(mx.x if d.name == 'doorPort' else mn.x, 3), 'y', round(mn.y, 3), 'z', round(mn.z, 2), round(mx.z, 2))


def engine(src, name, places, scale_len=1.0):
    parts = []
    for i, (x, y, z) in enumerate(places):
        e = join_meshes(import_glb(src), f'{name}{i}')
        # source: thrust axis -X (exit at min x), throat/top at +x
        transform(e, axes((0, 0, 1), (0, -1, 0), (1, 0, 0), IN))
        mn, mx = bbox(e)
        transform(e, mathutils.Matrix.Translation((0, 0, -mx.z)))  # top at z = 0, exit below
        e.data.transform(mathutils.Matrix.Translation((x, y, z)))
        parts.append(e)
    return parts


def body_to_game(x, y, z):
    return (SHIFT @ ORB @ V((x, y, z, 1)))[:3] if False else tuple((SHIFT @ ORB @ V((x, y, z))))


ssme = []
for (x, y, z) in ((-500, -47, 0), (-500, 54, 53), (-500, 54, -53)):
    gx, gy, gz = body_to_game(x, y, z)
    ssme += engine(f'{RAW}/shuttleD_eng.glb', 'ssme', [(gx, gy, gz)])
oms = []
for (x, y, z) in ((-555, -105, 88), (-555, -105, -88)):
    gx, gy, gz = body_to_game(x, y, z)
    oms += engine(f'{RAW}/shuttleD_rcs.glb', 'oms', [(gx, gy, gz)])
eng = ssme + oms
bpy.ops.object.select_all(action='DESELECT')
for e in eng: e.select_set(True)
bpy.context.view_layer.objects.active = eng[0]
bpy.ops.object.join()
engines = bpy.context.view_layer.objects.active
engines.name = 'engines'
for e in ssme[:1]:
    pass
mn, mx = bbox(body)
print('ORBITER bbox', [round(c, 2) for c in mn], [round(c, 2) for c in mx])
shrink_images(2048)
objs = [body, engines] + doors
export(f'{OUT}/orbiter.glb', objs)
if PREV:
    preview(f'{PREV}/orbiter', objs, [(1, 0.5, -0.6), (0.6, 0.4, 1), (-0.8, -0.7, 0.4)])

# ---------------- External tank ----------------
reset()
et = join_meshes(import_glb(f'{RAW}/External_tank.glb'), 'tank')
# source: nose +X, axis at y = 23.3, orbiter side -Y.  game: Z nose, Y orbiter side, X = Y x Z
transform(et, mathutils.Matrix.Translation((0, 0, 0)) @ axes((0, 0, 1), (0, -1, 0), (1, 0, 0), IN) @ mathutils.Matrix.Translation((0, -23.3, 0)))
mn, mx = bbox(et)
transform(et, mathutils.Matrix.Translation((0, 0, -0.6 - mn.z)))
mn, mx = bbox(et)
print('ET bbox', [round(c, 2) for c in mn], [round(c, 2) for c in mx])
shrink_images(2048)
export(f'{OUT}/external_tank.glb', [et])
if PREV:
    preview(f'{PREV}/et', [et], [(1, 0.6, 0.3)])

# ---------------- SRB ----------------
reset()
srb = join_meshes(import_glb(f'{RAW}/Solid_Rocket_Booster.glb'), 'body')
transform(srb, axes((0, 0, -1), (0, 1, 0), (1, 0, 0), IN))
mn, mx = bbox(srb)
transform(srb, mathutils.Matrix.Translation((0, 0, -2.6 - mn.z)))
mn, mx = bbox(srb)
print('SRB bbox', [round(c, 2) for c in mn], [round(c, 2) for c in mx])
shrink_images(2048)
export(f'{OUT}/srb.glb', [srb])
if PREV:
    preview(f'{PREV}/srb', [srb], [(1, 0.6, 0.3)])
