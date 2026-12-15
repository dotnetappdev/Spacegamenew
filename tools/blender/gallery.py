"""Studio renders of the game's vehicle models (assets/models) for documentation.

Usage: python gallery.py -- <models dir> <out dir>
"""
import sys, os, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *

args = sys.argv[sys.argv.index('--') + 1:]
MD, OUT = args[0], args[1]
os.makedirs(OUT, exist_ok=True)


# the importer turns file (x, y, z) into Blender (x, -z, y); the files are already Z-up, so undo it
UNDO = mathutils.Matrix(((1, 0, 0, 0), (0, 0, 1, 0), (0, -1, 0, 0), (0, 0, 0, 1)))
_n = [0]


def place(file, m=mathutils.Matrix()):
    _n[0] += 1
    ob = join_meshes(import_glb(os.path.join(MD, file)), f'{file}_{_n[0]}')
    ob.data.transform(m @ UNDO)
    ob.data.update()
    return [ob]


def shot(name, objs, views, dist=1.5, res=(1600, 900)):
    # game files are Z-up already (exported without the Y-up conversion, imported back with it): undo
    preview(os.path.join(OUT, name), objs, views, res=res, samples=48, bg=(0.02, 0.025, 0.035), dist=dist)


T = mathutils.Matrix.Translation
Rz = lambda a: mathutils.Matrix.Rotation(a, 4, 'Z')
UP = mathutils.Matrix()

reset()
o = place('external_tank.glb', UP)
o += place('orbiter.glb', UP @ T((0, 7.75, -4.5)))
o += place('srb.glb', UP @ T((6.35, 0, 0)) @ Rz(math.pi))
o += place('srb.glb', UP @ T((-6.35, 0, 0)))
shot('model_shuttle_stack', o, [(0.6, -1.0, 0.25)], 1.25, res=(900, 1200))

reset()
o = place('orbiter.glb', UP)
shot('model_orbiter', o, [(0.9, -0.7, 0.45), (-0.5, -0.9, -0.5)], 1.9)

reset()
o = place('iss.glb', UP)
shot('model_iss', o, [(0.6, -0.8, 0.6)], 0.95)

reset()
o = place('falcon_booster.glb', UP)
o += place('falcon_stage2.glb', UP @ T((0, 0, 44.7)))
o += place('dragon.glb', UP @ T((0, 0, 44.7 + 15.6)))
shot('model_falcon9_dragon', o, [(0.7, -1.0, 0.15)], 1.05, res=(700, 1200))

reset()
o = place('falcon_booster.glb', UP)
o += place('falcon_side.glb', UP @ T((4.27, 0, 0)))
o += place('falcon_side.glb', UP @ T((-4.27, 0, 0)) @ Rz(math.pi))
o += place('falcon_stage2.glb', UP @ T((0, 0, 44.7)))
o += place('falcon_fairing.glb', UP @ T((0, 0, 44.7)))
shot('model_falcon_heavy', o, [(0.35, -1.0, 0.15)], 1.05, res=(800, 1200))
shot('model_falcon_heavy_base', o, [(0.3, -0.4, -1.0)], 0.9)

reset()
o = place('dragon.glb', UP)
shot('model_dragon', o, [(0.8, -0.9, 0.35)], 2.2)
