"""Builds generic Falcon-class launcher and Dragon-class capsule models (no logos or trademarks).

Outputs in <out dir>: falcon_booster.glb (core stage), falcon_side.glb (heavy side booster with nosecone),
falcon_stage2.glb, falcon_fairing.glb, dragon.glb.  Dimensions follow the public specifications
(3.66 m core, 5.2 m fairing, 4 m capsule).  Model space: +Z up the vehicle, metres, z = 0 at the
first-stage engine exit plane (booster) / stage base (upper stage, capsule).

Usage: python build_falcon.py -- <out dir> [preview dir]
"""
import sys, os, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
import numpy as np
import textures as tx

args = sys.argv[sys.argv.index('--') + 1:]
OUT = args[0]
PREV = args[1] if len(args) > 1 else None
TMP = os.path.join(OUT, '.tmp_tex')
os.makedirs(TMP, exist_ok=True)
TAU = 2 * math.pi
R = 1.83


# ---------------------------------------------------------------- geometry helpers
def mesh_from(name, verts, faces, uvs=None, mats=None, smooth=True):
    me = bpy.data.meshes.new(name)
    me.from_pydata(verts, [], faces)
    if uvs is not None:
        uvl = me.uv_layers.new(name='UV')
        for p in me.polygons:
            for li, vi in zip(p.loop_indices, p.vertices):
                uvl.data[li].uv = uvs[vi]
    if smooth:
        for p in me.polygons:
            p.use_smooth = True
    me.update()
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    if mats:
        for m in mats:
            me.materials.append(m)
    return ob


def lathe(name, prof, seg, mat, a0=0.0, a1=TAU, v_from_z=None, smooth=True, cap=False):
    """Surface of revolution around +Z. prof = [(r, z)] bottom to top. UV: u = angle, v = z mapped by v_from_z(z)."""
    verts, uvs, faces = [], [], []
    n = len(prof)
    zmin, zmax = prof[0][1], prof[-1][1]
    for i, (r, z) in enumerate(prof):
        v = v_from_z(z) if v_from_z else (z - zmin) / max(1e-6, zmax - zmin)
        for j in range(seg + 1):
            a = a0 + (a1 - a0) * j / seg
            verts.append((r * math.cos(a), r * math.sin(a), z))
            uvs.append((j / seg * (a1 - a0) / TAU, v))
    for i in range(n - 1):
        for j in range(seg):
            a = i * (seg + 1) + j
            faces.append((a, a + 1, a + seg + 2, a + seg + 1))
    ob = mesh_from(name, verts, faces, uvs, [mat], smooth)
    if not smooth:
        return ob
    # keep sharp edges between profile segments with large angle changes
    ob.data.shade_smooth()
    return ob


def box(name, size, mat, loc=(0, 0, 0)):
    bpy.ops.mesh.primitive_cube_add(size=1, location=loc)
    ob = bpy.context.object
    ob.name = name
    ob.scale = size
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    ob.location = (0, 0, 0)
    ob.data.transform(mathutils.Matrix.Translation(loc))
    ob.data.materials.append(mat)
    return ob


def cyl(name, r, z0, z1, mat, seg=24, axis='Z'):
    ob = lathe(name, [(0.0, z0), (r, z0), (r, z1), (0.0, z1)], seg, mat)
    if axis == 'X':
        ob.data.transform(mathutils.Matrix.Rotation(math.pi / 2, 4, 'Y'))
    elif axis == 'Y':
        ob.data.transform(mathutils.Matrix.Rotation(-math.pi / 2, 4, 'X'))
    return ob


def join(objs, name):
    bpy.ops.object.select_all(action='DESELECT')
    for o in objs:
        o.select_set(True)
    bpy.context.view_layer.objects.active = objs[0]
    bpy.ops.object.join()
    ob = bpy.context.view_layer.objects.active
    ob.name = name
    return ob


def xform(ob, m):
    ob.data.transform(m)
    return ob


def T(x, y, z):
    return mathutils.Matrix.Translation((x, y, z))


def Rz(a):
    return mathutils.Matrix.Rotation(a, 4, 'Z')


def Rx(a):
    return mathutils.Matrix.Rotation(a, 4, 'X')


def Ry(a):
    return mathutils.Matrix.Rotation(a, 4, 'Y')


def img_mat(name, img_path, rough=0.5, metal=0.0):
    img = bpy.data.images.load(img_path)
    return mat(name, (1, 1, 1), rough, metal, img)


def bell(name, r_throat, r_exit, length, matl, seg=32, top=0.0):
    prof = []
    for i in range(13):
        t = i / 12
        prof.append((r_throat + (r_exit - r_throat) * (1 - t) ** 0.75, top - length * (1 - t)))
    # inner wall (darker) via a second slightly smaller surface for thickness
    outer = lathe(name, prof, seg, matl)
    return outer


# ---------------------------------------------------------------- materials & textures
def paint_booster(path, length, interstage_z, seed=1):
    H, W = 4096, 1024
    img = tx.rgb(H, W, (0.80, 0.80, 0.79))
    n = tx.fbm(H, W, 64, 16, 4, seed)
    img *= (0.95 + 0.06 * n)[:, :, None]
    # vertical sheet seams and weld rings at tank barrels / domes
    for u in (0.0, 0.25, 0.5, 0.75):
        tx.vline(img, u + 0.06, 2, (0.62, 0.62, 0.62), 0.5, 0.05, interstage_z / length)
    for z in np.arange(2.8, interstage_z, 2.35):
        tx.hline(img, z / length, 2, (0.6, 0.6, 0.6), 0.45)
    for z in (13.0, 15.5, 16.2):  # common dome / intertank
        tx.hline(img, z / length, 4, (0.45, 0.45, 0.46), 0.6)
    # dark composite interstage
    y0 = int(interstage_z / length * H)
    inter = 0.055 + 0.02 * tx.fbm(H - y0, W, 40, 24, 3, seed + 9)
    img[y0:] = inter[:, :, None] * np.array([1.0, 1.0, 1.05])
    # bottom thrust-section band (dark), panel access doors
    img[:int(1.9 / length * H)] = (0.06, 0.06, 0.065)
    for u in (0.12, 0.37, 0.62, 0.87):
        x = int(u * W); y = int(3.0 / length * H)
        img[y:y + 30, x:x + 22] *= 0.8
    # light exhaust staining from the octaweb upward (re-used flights)
    stain = (np.clip(1 - np.linspace(0, 1, H) * length / 9.0, 0, 1) ** 2)[:, None]
    img *= (1 - 0.35 * stain * (0.6 + 0.4 * tx.fbm(H, W, 32, 64, 3, seed + 4)))[:, :, None]
    tx.save(img, path)


def paint_plain(path, base, H=1024, W=1024, cells=(24, 24), amp=0.05, seed=3, seams_u=(), seams_v=()):
    img = tx.rgb(H, W, base)
    n = tx.fbm(H, W, cells[0], cells[1], 4, seed)
    img *= (1 - amp + 2 * amp * n)[:, :, None]
    for u in seams_u:
        tx.vline(img, u, 2, tuple(np.array(base) * 0.7), 0.6)
    for v in seams_v:
        tx.hline(img, v, 2, tuple(np.array(base) * 0.7), 0.6)
    tx.save(img, path)
    return path


def paint_solar(path):
    H, W = 512, 1024
    img = tx.rgb(H, W, (0.012, 0.018, 0.05))
    for x in range(0, W, 16):
        img[:, x] = (0.08, 0.08, 0.1)
    for y in range(0, H, 16):
        img[y, :] = (0.08, 0.08, 0.1)
    img += 0.01 * tx.fbm(H, W, 8, 16, 3, 5)[:, :, None]
    tx.save(img, path)


def paint_heatshield(path):
    H, W = 512, 512
    img = tx.rgb(H, W, (0.05, 0.035, 0.025))
    n = tx.fbm(H, W, 30, 30, 5, 11)
    img *= (0.7 + 0.6 * n)[:, :, None]
    # PICA tile gaps
    for x in range(0, W, 48):
        img[:, x:x + 2] *= 0.5
    for y in range(0, H, 48):
        img[y:y + 2, :] *= 0.5
    tx.save(img, path)


paint_booster(f'{TMP}/booster.png', 47.7, 41.0)
paint_booster(f'{TMP}/side.png', 47.7, 41.0, seed=5)
paint_plain(f'{TMP}/s2.png', (0.81, 0.81, 0.8), 2048, 1024, (48, 12), 0.03, 4, seams_v=(0.2, 0.56, 0.6))
paint_plain(f'{TMP}/fairing.png', (0.85, 0.85, 0.84), 2048, 1024, (32, 16), 0.025, 6, seams_v=[k / 9 for k in range(1, 9)])
paint_plain(f'{TMP}/capsule.png', (0.86, 0.86, 0.85), 1024, 1024, (16, 32), 0.03, 8, seams_u=[k / 8 for k in range(8)])
paint_plain(f'{TMP}/trunk.png', (0.84, 0.84, 0.83), 1024, 1024, (16, 32), 0.03, 9, seams_u=[k / 12 for k in range(12)])
paint_solar(f'{TMP}/solar.png')
paint_heatshield(f'{TMP}/heatshield.png')

M = {}
def build_materials():
    M['booster'] = img_mat('booster', f'{TMP}/booster.png', 0.45)
    M['side'] = img_mat('side', f'{TMP}/side.png', 0.45)
    M['s2'] = img_mat('stage2', f'{TMP}/s2.png', 0.45)
    M['fairing'] = img_mat('fairing', f'{TMP}/fairing.png', 0.4)
    M['capsule'] = img_mat('capsule', f'{TMP}/capsule.png', 0.38)
    M['trunk'] = img_mat('trunk', f'{TMP}/trunk.png', 0.42)
    M['solar'] = img_mat('solar', f'{TMP}/solar.png', 0.22, 0.2)
    M['heat'] = img_mat('heatshield', f'{TMP}/heatshield.png', 0.85)
    M['black'] = mat('black', (0.03, 0.03, 0.033), 0.55)
    M['carbon'] = mat('carbon', (0.045, 0.045, 0.05), 0.4)
    M['titanium'] = mat('titanium', (0.32, 0.31, 0.30), 0.55, 0.9)
    M['nozzle'] = mat('nozzle', (0.16, 0.15, 0.15), 0.4, 0.8)
    M['nozzleIn'] = mat('nozzleIn', (0.05, 0.045, 0.04), 0.6, 0.5)
    M['copper'] = mat('copper', (0.55, 0.32, 0.18), 0.35, 1.0)
    M['niobium'] = mat('niobium', (0.22, 0.21, 0.22), 0.35, 0.9)
    M['steel'] = mat('steel', (0.55, 0.55, 0.57), 0.35, 0.9)
    M['grey'] = mat('grey', (0.35, 0.35, 0.36), 0.5)
    M['white'] = mat('white', (0.82, 0.82, 0.81), 0.45)
    M['window'] = mat('window', (0.01, 0.012, 0.02), 0.05, 0.0)
    M['draco'] = mat('draco', (0.06, 0.06, 0.065), 0.5, 0.3)


# ---------------------------------------------------------------- vehicles
def merlin(name, top=1.25, scale=1.0):
    """Sea-level Merlin: bell (exit at z = top - 1.25) + turbopump block above."""
    parts = []
    parts.append(bell(name + 'b', 0.2 * scale, 0.46 * scale, 1.25 * scale, M['nozzle'], 28, top))
    parts.append(lathe(name + 'i', [(0.44 * scale, top - 1.24 * scale), (0.19 * scale, top - 0.05)], 28, M['nozzleIn']))
    parts.append(lathe(name + 'c', [(0.2 * scale, top), (0.26 * scale, top + 0.25), (0.18 * scale, top + 0.55)], 16, M['steel']))
    return join(parts, name)


def booster(name, tex, side=False):
    """Core / side booster. Parts: body, engines, gridfin0..3 (hinged), leg0..3 (hinged)."""
    objs = []
    L = 47.7
    vz = lambda z: z / L
    if side:
        # side booster: tank to 41.0 then a composite nosecone instead of an interstage
        prof = [(R * 0.86, 1.0), (R, 1.25), (R, 41.0)]
        nose = []
        for i in range(1, 17):
            t = i / 16
            nose.append((R * math.sqrt(max(0.0, 1 - t * t * 0.97)) * (1 - 0.18 * t), 41.0 + 6.7 * t))
        nose[-1] = (0.05, 47.7)
        body = lathe('body', prof + nose, 64, M[tex], v_from_z=vz)
    else:
        body = lathe('body', [(R * 0.86, 1.0), (R, 1.25), (R, 47.7), (R * 0.97, 47.75), (1.0, 47.75)], 64, M[tex], v_from_z=vz)
    parts = [body]
    # octaweb heat shield and engine skirt
    parts.append(lathe('octaweb', [(0.0, 1.05), (R * 0.88, 1.05), (R * 0.88, 1.12)], 48, M['black']))
    # raceway (cable tray) and pressurisation lines
    parts.append(box('raceway', (0.32, 0.18, 38.5), M['white'], (0, R + 0.08, 2.5 + 19.25)))
    parts.append(box('race2', (0.12, 0.10, 38.5), M['grey'], (0.25, R + 0.04, 2.5 + 19.25)))
    # cold-gas thruster pods near the top of the tank section
    for s in (-1, 1):
        parts.append(box('rcs', (0.35, 0.5, 0.7), M['black'], (s * (R + 0.15), 0, 44.2 if not side else 39.6)))
    # leg attach fairings
    for i in range(4):
        a = TAU * i / 4 + math.pi / 4
        p = box('legroot', (0.55, 0.32, 1.2), M['black'], (0, 0, 0))
        xform(p, Rz(a) @ T(R + 0.12, 0, 1.6))
        parts.append(p)
    if side:
        # forward attach strut fitting toward the centre core
        parts.append(box('attach', (0.6, 0.8, 1.4), M['grey'], (-(R + 0.25), 0, 40.0)))
        parts.append(box('attach2', (0.6, 0.6, 0.9), M['grey'], (-(R + 0.25), 0, 3.0)))
    bodyo = join(parts, 'body')
    objs.append(bodyo)
    # engines: 1 centre + 8 ring (exit plane at z = 0)
    eng = [merlin('m0')]
    for i in range(8):
        a = TAU * i / 8
        m = merlin(f'm{i + 1}')
        xform(m, T(1.25 * math.cos(a), 1.25 * math.sin(a), 0))
        eng.append(m)
    objs.append(join(eng, 'engines'))
    # grid fins: titanium lattice on a hinge at the body surface
    fin_z = 46.6 if not side else 40.6
    for i in range(4):
        g = []
        frame_ = [box('f0', (1.6, 0.14, 0.08), M['titanium'], (0.8, 0, 0.6)), box('f1', (1.6, 0.14, 0.08), M['titanium'], (0.8, 0, -0.6)),
                  box('f2', (0.08, 0.14, 1.2), M['titanium'], (0.02, 0, 0)), box('f3', (0.08, 0.14, 1.2), M['titanium'], (1.58, 0, 0))]
        g += frame_
        for k in range(1, 9):
            bar = box('d', (2.3, 0.12, 0.035), M['titanium'], (0, 0, 0))
            xform(bar, T(0.8, 0, -0.6 + k * 0.14) @ Ry(math.pi / 4))
            g.append(bar)
            bar2 = box('d', (2.3, 0.12, 0.035), M['titanium'], (0, 0, 0))
            xform(bar2, T(0.8, 0, -0.6 + k * 0.14) @ Ry(-math.pi / 4))
            g.append(bar2)
        gf = join(g, f'gridfin{i}')
        # clip the diagonal bars to the frame: simple boolean-free trick, scale them into the frame bounds
        for v in gf.data.vertices:
            v.co.x = min(max(v.co.x, 0.0), 1.6)
            v.co.z = min(max(v.co.z, -0.6), 0.6)
        a = TAU * i / 4 + math.pi / 4
        gf.matrix_world = Rz(a) @ T(R, 0, fin_z)
        objs.append(gf)
    # landing legs: carbon-fibre A-frame stowed along the body, hinge at z = 1.6
    for i in range(4):
        l = []
        l.append(box('leg', (0.3, 0.6, 9.6), M['carbon'], (0.12, 0, 4.8)))
        l.append(box('legtip', (0.36, 0.7, 0.5), M['carbon'], (0.12, 0, 9.55)))
        l.append(lathe('pad', [(0.0, -0.08), (0.45, -0.08), (0.45, 0.06), (0.0, 0.06)], 20, M['black']))
        xform(l[-1], T(0.2, 0, 9.85) @ Ry(math.pi / 2))
        l.append(box('strut', (0.1, 0.1, 3.2), M['steel'], (0.35, 0, 3.0)))
        lg = join(l, f'leg{i}')
        a = TAU * i / 4 + math.pi / 4
        lg.matrix_world = Rz(a) @ T(R + 0.1, 0, 1.6)
        objs.append(lg)
    return objs


def stage2():
    objs = []
    body = lathe('body', [(0.9, 2.4), (R, 3.0), (R, 15.0), (1.2, 15.6)], 64, M['s2'], v_from_z=lambda z: (z - 2.4) / 13.2)
    base = lathe('base', [(0.0, 2.38), (0.9, 2.38), (0.9, 2.45)], 32, M['black'])
    adapter = lathe('pa', [(1.2, 15.6), (1.15, 15.75), (0.0, 15.75)], 48, M['steel'])
    objs.append(join([body, base, adapter], 'body'))
    # vacuum engine: regeneratively cooled copper section + niobium extension
    mv = [lathe('mvR', [(0.62, 2.0), (0.42, 2.6), (0.25, 2.75)], 32, M['copper'])]
    prof = []
    for i in range(13):
        t = i / 12
        prof.append((0.62 + (1.5 - 0.62) * (1 - t) ** 0.8, 2.0 - 3.0 * (1 - t)))
    mv.append(lathe('mvN', prof, 48, M['niobium']))
    mv.append(lathe('mvP', [(0.2, 2.75), (0.3, 3.0), (0.22, 3.3)], 16, M['steel']))
    o = join(mv, 'mvac')
    xform(o, T(0, 0, 1.0))
    objs.append(o)
    return objs


def fairing():
    prof = [(R, 15.0), (2.6, 16.0), (2.6, 21.0)]
    for i in range(1, 17):
        t = i / 16
        prof.append((2.6 * math.sqrt(max(0.0, 1 - t * t * 0.96)) * (1 - 0.5 * t * t), 21.0 + 7.0 * t))
    prof[-1] = (0.02, 28.0)
    vz = lambda z: (z - 15.0) / 13.0
    a = lathe('halfA', prof, 48, M['fairing'], -math.pi / 2, math.pi / 2, v_from_z=vz)
    b = lathe('halfB', prof, 48, M['fairing'], math.pi / 2, 3 * math.pi / 2, v_from_z=vz)
    # separation rail along each seam
    for o, ang in ((a, math.pi / 2), (b, -math.pi / 2)):
        for s in (1,):
            rail = box('rail', (0.1, 0.1, 6.0), M['grey'], (0, 0, 0))
            xform(rail, Rz(ang) @ T(2.62, 0, 18.5))
            j = join([o, rail], o.name)
    return [bpy.data.objects['halfA'], bpy.data.objects['halfB']]


def dragon():
    objs = []
    # trunk: 3.7 m dia, half covered in solar cells, 4 small aerodynamic fins at the base
    tr = [lathe('trunk', [(0.0, 0.02), (1.82, 0.02), (1.85, 0.0), (1.85, 3.4), (1.82, 3.45)], 64, M['trunk'])]
    tr.append(lathe('solar', [(1.86, 0.5), (1.86, 2.9)], 64, M['solar'], 0, math.pi))
    tr.append(lathe('ring', [(1.86, 3.3), (1.87, 3.45)], 64, M['grey']))
    for i in range(4):
        f = box('fin', (0.7, 0.08, 1.2), M['white'], (0, 0, 0))
        # swept fin: taper by moving the outer top vertices down
        for v in f.data.vertices:
            if v.co.x > 0 and v.co.z > 0:
                v.co.z -= 0.8
        xform(f, Rz(TAU * i / 4 + math.pi / 4) @ T(1.85 + 0.33, 0, 0.65))
        tr.append(f)
    objs.append(join(tr, 'trunk'))
    # capsule: heat shield, 15 deg sidewall, upper cone, nose cone
    cap = []
    hs = []
    for i in range(9):
        t = i / 8
        hs.append((2.0 * math.sin(t * math.pi / 2) ** 0.6 if i else 0.0, 3.45 + 0.28 * (1 - math.cos(t * math.pi / 2)) - 0.28 + 0.0))
    hs = [(0.0, 3.17)] + [(2.0 * t, 3.17 + 0.28 * t * t) for t in [k / 10 for k in range(1, 11)]]
    cap.append(lathe('hs', hs, 72, M['heat'], v_from_z=lambda z: (z - 3.17) / 0.3))
    side = [(2.0, 3.45), (2.02, 3.55), (1.86, 4.2), (1.35, 6.25), (1.2, 6.6)]
    cap.append(lathe('wall', side, 72, M['capsule'], v_from_z=lambda z: (z - 3.45) / 3.15))
    cap.append(lathe('top', [(1.2, 6.6), (1.05, 6.85), (0.72, 6.95)], 72, M['capsule']))
    # docking adapter ring (visible when the nose cone opens)
    cap.append(lathe('dock', [(0.72, 6.95), (0.72, 7.25), (0.62, 7.4), (0.0, 7.4)], 48, M['steel']))
    # windows (4) and thruster pods (4 SuperDraco-style pairs + Draco ports)
    for i in range(4):
        a = TAU * i / 4 + 0.35
        w = box('win', (0.06, 0.34, 0.42), M['window'], (0, 0, 0))
        xform(w, Rz(a) @ T(1.62, 0, 5.0) @ Ry(-0.24))
        cap.append(w)
        a2 = TAU * i / 4 + math.pi / 4
        pod = box('pod', (0.03, 0.62, 0.8), M['draco'], (0, 0, 0))
        xform(pod, Rz(a2) @ T(1.81, 0, 4.45) @ Ry(-0.24))
        cap.append(pod)
        for s in (-1, 1):
            noz = lathe('sd', [(0.0, 0.0), (0.13, 0.0), (0.09, 0.35)], 12, M['nozzleIn'])
            xform(noz, Rz(a2) @ T(1.84, s * 0.18, 4.1) @ Ry(-0.24 + math.pi) @ T(0, 0, 0))
            cap.append(noz)
    objs.append(join(cap, 'capsule'))
    # hinged nose cone (closed for launch); hinge at the forward edge of the top
    nc = []
    prof = []
    for i in range(11):
        t = i / 10
        prof.append((1.02 * math.cos(t * math.pi / 2) ** 0.8 if i < 10 else 0.0, 6.95 + 0.95 * math.sin(t * math.pi / 2)))
    nc.append(lathe('nose', prof, 48, M['capsule']))
    nco = join(nc, 'nosecone')
    # move the hinge to the origin of the part (hinge at x = 1.0, z = 6.95)
    xform(nco, T(-1.0, 0, -6.95))
    nco.matrix_world = T(1.0, 0, 6.95)
    objs.append(nco)
    return objs


def write(name, objs, views=None):
    export(f'{OUT}/{name}.glb', objs)
    if PREV and views:
        preview(f'{PREV}/{name}', objs, views, samples=24, dist=2.0)


reset(); build_materials(); write('falcon_booster', booster('core', 'booster'), [(1, -0.9, 0.15), (0.3, -0.3, -1)])
reset(); build_materials(); write('falcon_side', booster('side', 'side', side=True), [(1, -0.9, 0.15)])
reset(); build_materials(); write('falcon_stage2', stage2(), [(1, -0.9, 0.2)])
reset(); build_materials(); write('falcon_fairing', fairing(), [(1, -0.9, 0.2)])
reset(); build_materials(); write('dragon', dragon(), [(1, -0.9, 0.3), (0.3, 0.2, -1)])
import shutil
shutil.rmtree(TMP, ignore_errors=True)
shutil.rmtree(os.path.join(OUT, '.tmp_images'), ignore_errors=True)
