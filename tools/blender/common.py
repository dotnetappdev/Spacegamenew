"""Shared helpers for the Blender asset scripts (run with Blender's Python or the `bpy` wheel).

Model space used by the game: +Z = nose / thrust axis, +Y = "top" (orbiter cabin side), metres.
Models are exported as glTF binary *without* the Y-up conversion, so the file's axes are the game's.
"""
import bpy, bmesh, math, mathutils, os

V = mathutils.Vector


def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)


def import_glb(path):
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=path)
    return [o for o in bpy.data.objects if o not in before]


def join_meshes(objs, name):
    """Apply world transforms, join all meshes of objs into one object called name."""
    meshes = [o for o in objs if o.type == 'MESH']
    for o in objs:
        if o.type != 'MESH':
            continue
    bpy.ops.object.select_all(action='DESELECT')
    for o in meshes:
        o.select_set(True)
    bpy.context.view_layer.objects.active = meshes[0]
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    for o in meshes:
        o.parent = None
    bpy.ops.object.select_all(action='DESELECT')
    for o in meshes:
        o.select_set(True)
    bpy.context.view_layer.objects.active = meshes[0]
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    if len(meshes) > 1:
        bpy.ops.object.join()
    ob = bpy.context.view_layer.objects.active
    ob.name = name
    ob.data.name = name
    for o in objs:
        try:
            if o.type != 'MESH':
                bpy.data.objects.remove(o)
        except ReferenceError:   # already joined into ob
            pass
    return ob


def transform(ob, m):
    ob.data.transform(m)
    ob.data.update()


def axes(x, y, z, scale=1.0):
    """Matrix taking source axes -> game axes: game X/Y/Z = given source direction vectors."""
    m = mathutils.Matrix((x, y, z)).to_4x4()
    return mathutils.Matrix.Scale(scale, 4) @ m


def bbox(ob):
    vs = [v.co for v in ob.data.vertices]
    mn = V((min(v.x for v in vs), min(v.y for v in vs), min(v.z for v in vs)))
    mx = V((max(v.x for v in vs), max(v.y for v in vs), max(v.z for v in vs)))
    return mn, mx


def shrink_images(max_size=2048, skip=()):
    for img in bpy.data.images:
        if img.name in skip or img.size[0] == 0:
            continue
        w, h = img.size
        s = max(w, h)
        if s > max_size:
            img.scale(max(1, w * max_size // s), max(1, h * max_size // s))


def to_jpeg_images(tmpdir):
    """The engine decodes PNG/JPEG only: re-encode every other image (e.g. WebP) as JPEG and rewire materials."""
    import tempfile
    os.makedirs(tmpdir, exist_ok=True)
    repl = {}
    for img in list(bpy.data.images):
        if img.size[0] == 0 or img.file_format in ('JPEG', 'PNG') and not img.packed_file:
            continue
        path = os.path.join(tmpdir, f"img{len(repl)}.jpg")
        img.file_format = 'JPEG'
        img.save(filepath=path, quality=88)
        new = bpy.data.images.load(path)
        new.name = img.name + "_j"
        new.colorspace_settings.name = img.colorspace_settings.name
        repl[img] = new
    for m in bpy.data.materials:
        if m.node_tree:
            for n in m.node_tree.nodes:
                if n.type == 'TEX_IMAGE' and n.image in repl:
                    n.image = repl[n.image]


def export(path, objects):
    to_jpeg_images(os.path.join(os.path.dirname(path), '.tmp_images'))
    bpy.ops.object.select_all(action='DESELECT')
    for o in objects:
        o.select_set(True)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    bpy.ops.export_scene.gltf(filepath=path, export_format='GLB', use_selection=True, export_yup=False,
                              export_image_format='JPEG', export_jpeg_quality=88, export_apply=True,
                              export_texcoords=True, export_normals=True, export_materials='EXPORT',
                              export_cameras=False, export_lights=False, export_extras=False)


def mat(name, color, rough=0.5, metal=0.0, image=None):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*color, 1)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    if image is not None:
        t = m.node_tree.nodes.new("ShaderNodeTexImage")
        t.image = image
        m.node_tree.links.new(t.outputs["Color"], b.inputs["Base Color"])
    return m


def preview(path, objs, views, res=(960, 600), samples=24, bg=(0.04, 0.05, 0.07), dist=1.25):
    """Cycles preview renders (one image per view direction, stacked vertically)."""
    sc = bpy.context.scene
    bpy.context.view_layer.update()
    mn = V((1e9,) * 3); mx = -mn
    for o in objs:
        mw = o.matrix_world
        for v in o.data.vertices:
            w = mw @ v.co
            mn = V(map(min, mn, w)); mx = V(map(max, mx, w))
    ctr = (mn + mx) / 2; size = (mx - mn).length
    cam = bpy.data.objects.new("pcam", bpy.data.cameras.new("pcam")); sc.collection.objects.link(cam); sc.camera = cam
    cam.data.clip_end = size * 20; cam.data.lens = 35
    sun = bpy.data.objects.new("psun", bpy.data.lights.new("psun", "SUN")); sc.collection.objects.link(sun)
    sun.data.energy = 4.5; sun.rotation_euler = (0.9, 0.3, 0.6)
    if sc.world is None:
        sc.world = bpy.data.worlds.new("w")
    sc.world.use_nodes = True
    sc.world.node_tree.nodes["Background"].inputs[0].default_value = (*bg, 1)
    sc.world.node_tree.nodes["Background"].inputs[1].default_value = 1.0
    sc.render.engine = 'CYCLES'; sc.cycles.samples = samples; sc.cycles.device = 'CPU'
    sc.render.resolution_x, sc.render.resolution_y = res
    sc.view_settings.view_transform = 'AgX'
    outs = []
    for i, d in enumerate(views):
        d = V(d).normalized()
        cam.location = ctr + d * size * dist
        cam.rotation_euler = (ctr - cam.location).to_track_quat('-Z', 'Y').to_euler()
        sc.render.filepath = f"{path}_{i}.png"
        bpy.ops.render.render(write_still=True)
        outs.append(sc.render.filepath)
    bpy.data.objects.remove(cam); bpy.data.objects.remove(sun)
    return outs
