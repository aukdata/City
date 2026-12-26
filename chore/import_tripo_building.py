"""Turn a Tripo OBJ export (texture_packaging=zip, unpacked) into a game building (OBJ + one diffuse PNG + TOML). Run with Blender:

blender --background --python chore/import_tripo_building.py -- SOURCE.obj DEST_STEM \
    --size WIDTH HEIGHT DEPTH [--yaw 90] [--triangles 16000] [--texture 2048] [--sink 0.0] \
    [--floors LOW HIGH COUNT] [--shared-texture STEM] [--front-wall Z] [--preview OUT.png]

The model is placed with its base on Y = 0 and its centre on the origin, front facing -Z, in metres.
SIZE is the exact bounding box. The source UV layout is kept, so the texture is only resized.
"""
import argparse
import math
import sys
from pathlib import Path

import bpy
import bmesh
import numpy as np
from mathutils import Matrix, Vector


def arguments():
    parser = argparse.ArgumentParser()
    parser.add_argument('source', type=Path)
    parser.add_argument('stem', type=Path, help='output path without extension')
    parser.add_argument('--size', type=float, nargs=3, required=True, metavar=('WIDTH', 'HEIGHT', 'DEPTH'))
    parser.add_argument('--yaw', type=float, default=0, help='degrees to turn the source so its front faces the road')
    parser.add_argument('--triangles', type=int, default=16000)
    parser.add_argument('--texture', type=int, default=2048)
    parser.add_argument('--sink', type=float, default=0, help='cut away this fraction of the height at the base (ground slabs)')
    parser.add_argument('--gain', type=float, default=1, help='linear brightness multiplier of the texture')
    parser.add_argument('--saturation', type=float, default=1)
    parser.add_argument('--tint', type=float, nargs=3, default=(1, 1, 1), help='per channel multiplier of the texture')
    parser.add_argument('--keep-x', type=float, nargs=2, help='keep only this part of the width (fractions from the -X side)')
    parser.add_argument('--floors', type=float, nargs=3, metavar=('LOW', 'HIGH', 'COUNT'),
                        help='repeat the slice between two height fractions COUNT times (0 removes it); SIZE is before this')
    parser.add_argument('--sign', type=float, nargs=4, metavar=('LEFT', 'RIGHT', 'LOW', 'HIGH'),
                        help='blank signboard: width fractions from the -X side and height fractions, before --floors')
    parser.add_argument('--shared-texture', help='use the texture of this other stem in the same folder instead of writing one')
    parser.add_argument('--no-straighten', action='store_true')
    parser.add_argument('--front-wall', type=float, default=None, help='z of the facade plane; measured when omitted')
    parser.add_argument('--preview', type=Path)
    return parser.parse_args(sys.argv[sys.argv.index('--') + 1:])


def bounds(mesh):
    points = np.empty(len(mesh.vertices) * 3, dtype=np.float32)
    mesh.vertices.foreach_get('co', points)
    points = points.reshape(-1, 3)
    return points.min(axis=0), points.max(axis=0)


def load(path):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.wm.obj_import(filepath=str(path), forward_axis='NEGATIVE_Z', up_axis='Y')
    objects = [o for o in bpy.context.scene.objects if o.type == 'MESH']
    if not objects:
        raise RuntimeError(f'No mesh in {path}')
    bpy.ops.object.select_all(action='DESELECT')
    for obj in objects:
        obj.select_set(True)
    bpy.context.view_layer.objects.active = objects[0]
    if len(objects) > 1:
        bpy.ops.object.join()
    obj = bpy.context.object
    obj.data.transform(obj.matrix_world)
    obj.parent = None
    obj.matrix_world = Matrix()
    return obj


def base_texture(obj):
    for slot in obj.material_slots:
        for node in slot.material.node_tree.nodes:
            if node.type == 'BSDF_PRINCIPLED' and node.inputs['Base Color'].links:
                source = node.inputs['Base Color'].links[0].from_node
                while source.type != 'TEX_IMAGE':
                    source = next(i.links[0].from_node for i in source.inputs if i.links)
                return source.image
    raise RuntimeError('No base colour texture')


def fit(obj, args):
    mesh = obj.data
    # The game's front (-Z) is +Y in Blender. Tripo usually exports the front there already.
    mesh.transform(Matrix.Rotation(math.radians(args.yaw), 4, 'Z'))
    low, high = bounds(mesh)
    if args.keep_x:
        work = bmesh.new()
        work.from_mesh(mesh)
        for x, normal in ((low[0] + (high[0] - low[0]) * args.keep_x[0], 1), (low[0] + (high[0] - low[0]) * args.keep_x[1], -1)):
            bmesh.ops.bisect_plane(work, geom=work.verts[:] + work.edges[:] + work.faces[:], plane_co=(float(x), 0, 0),
                                   plane_no=(normal, 0, 0), clear_inner=True)
        work.to_mesh(mesh)
        work.free()
        low, high = bounds(mesh)
    if args.sink > 0:
        cut = float(low[2] + (high[2] - low[2]) * args.sink)
        work = bmesh.new()
        work.from_mesh(mesh)
        bmesh.ops.bisect_plane(work, geom=work.verts[:] + work.edges[:] + work.faces[:], plane_co=(0, 0, cut),
                               plane_no=(0, 0, 1), clear_inner=True)
        work.to_mesh(mesh)
        work.free()
        low, high = bounds(mesh)
    size = high - low
    width, height, depth = args.size
    print('SOURCE_SIZE', [round(float(v), 3) for v in size], 'stretch',
          [round(float(v), 3) for v in np.array([width, depth, height]) / size], flush=True)
    scale = Matrix.Diagonal((width / size[0], depth / size[1], height / size[2], 1))
    mesh.transform(scale @ Matrix.Translation((-(low[0] + high[0]) / 2, -(low[1] + high[1]) / 2, -low[2])))


def straighten(obj, member=.10, corner=.40):
    """Generated walls wobble by some centimetres. Snap wall vertices, and the ragged corners, to common planes."""
    mesh = obj.data
    work = bmesh.new()
    work.from_mesh(mesh)
    bmesh.ops.remove_doubles(work, verts=list(work.verts), dist=1e-4)
    bmesh.ops.triangulate(work, faces=work.faces[:])
    work.to_mesh(mesh)
    work.free()
    points = np.empty(len(mesh.vertices) * 3, dtype=np.float32)
    mesh.vertices.foreach_get('co', points)
    points = points.reshape(-1, 3).astype(np.float64)
    source = points.copy()
    normals, areas = np.empty(len(mesh.polygons) * 3), np.empty(len(mesh.polygons))
    mesh.polygons.foreach_get('normal', normals)
    mesh.polygons.foreach_get('area', areas)
    normals = normals.reshape(-1, 3)
    corners = np.array([list(p.vertices) for p in mesh.polygons])
    extent = source.max(axis=0) - source.min(axis=0)
    walls = {0: [], 1: []}
    for axis in (0, 1):
        facade = extent[1 - axis] * extent[2]
        for sign in (-1, 1):
            facing = normals[:, axis] * sign > .85
            position = source[corners[facing]][:, :, axis].mean(axis=1)
            weight, members = areas[facing].copy(), corners[facing]
            done = np.zeros(len(points), dtype=bool)
            while weight.sum() > facade * .01:
                grid = np.arange(source[:, axis].min(), source[:, axis].max() + .02, .02)
                density = np.array([weight[np.abs(position - g) < member / 2].sum() for g in grid])
                if density.max() < facade * .01:
                    break
                plane = grid[density.argmax()]
                near = np.abs(position - plane) < member
                plane = float(np.average(position[near], weights=weight[near] + 1e-9))
                vertices = np.unique(members[near])
                vertices = vertices[~done[vertices] & (np.abs(source[vertices, axis] - plane) < member * 1.5)]
                points[vertices, axis] = plane
                done[vertices] = True
                if weight[near].sum() > facade * .15:
                    walls[axis].append((plane, sign))
                weight[near] = 0
    top = source[:, 2].min() + extent[2] * .97
    for x, sx in walls[0]:
        for y, sy in walls[1]:
            # Only real outer corners: nothing of the wall continues past them.
            near = (np.abs(source[:, 0] - x) < corner) & (np.abs(source[:, 1] - y) < corner) & (source[:, 2] < top)
            inside = near & ((source[:, 0] - x) * sx < .03) & ((source[:, 1] - y) * sy < .03)
            edge = inside & ((np.abs(source[:, 0] - x) < corner * .5) | (np.abs(source[:, 1] - y) < corner * .5))
            on_x, on_y = np.abs(points[:, 0] - x) < 1e-6, np.abs(points[:, 1] - y) < 1e-6
            loose = edge & ~on_x & ~on_y
            points[loose, 0], points[loose, 1] = x, y
            points[edge & on_x & ~on_y & (np.abs(source[:, 1] - y) < corner * .4), 1] = y
            points[edge & on_y & ~on_x & (np.abs(source[:, 0] - x) < corner * .4), 0] = x
    print('STRAIGHTEN', round(float(np.abs(points - source).max()), 3), 'walls', len(walls[0]), len(walls[1]), flush=True)
    mesh.vertices.foreach_set('co', points.astype(np.float32).ravel())
    mesh.update()


def signboard(obj, area):
    """Game [x, y, z, width, height] of the blank board, on its plane facing the road."""
    low, high = bounds(obj.data)
    x = [float(low[0] + (high[0] - low[0]) * f) for f in area[:2]]
    z = [float(high[2] * f) for f in area[2:]]
    plane = [(face.area, face.center.y) for face in obj.data.polygons
             if face.normal.y > .8 and x[0] < face.center.x < x[1] and z[0] < face.center.z < z[1]]
    y = max(position for area_, position in plane if area_ > .02 * (x[1] - x[0]) * (z[1] - z[0]))
    return [sum(x) / 2, sum(z) / 2, -y, x[1] - x[0], z[1] - z[0]]


def stack_floors(obj, low, high, count):
    """Cut the building at two heights and stack the slice between them COUNT times."""
    total = bounds(obj.data)[1][2]
    base, top, count = float(total * low), float(total * high), int(count)
    result = bmesh.new()
    for lower, upper, lift in ([(None, base, 0)] + [(base, top, (top - base) * i) for i in range(count)]
                               + [(top, None, (top - base) * (count - 1))]):
        part = bmesh.new()
        part.from_mesh(obj.data)
        for z, normal in ((lower, 1), (upper, -1)):
            if z is not None:
                bmesh.ops.bisect_plane(part, geom=part.verts[:] + part.edges[:] + part.faces[:], plane_co=(0, 0, z),
                                       plane_no=(0, 0, normal), clear_inner=True)
        bmesh.ops.translate(part, verts=part.verts[:], vec=(0, 0, lift))
        mesh = bpy.data.meshes.new('part')
        part.to_mesh(mesh)
        part.free()
        result.from_mesh(mesh)
    bmesh.ops.triangulate(result, faces=result.faces[:])
    result.to_mesh(obj.data)
    result.free()


def reduce(obj, target):
    mesh = obj.data
    mesh.calc_loop_triangles()
    count = len(mesh.loop_triangles)
    if count > target:
        # UV seams can split vertices. Weld them so that the collapse cannot open cracks.
        work = bmesh.new()
        work.from_mesh(mesh)
        bmesh.ops.remove_doubles(work, verts=list(work.verts), dist=1e-4)
        work.to_mesh(mesh)
        work.free()
        modifier = obj.modifiers.new('Reduce', 'DECIMATE')
        modifier.ratio = target / count
        modifier.use_collapse_triangulate = True
        bpy.ops.object.modifier_apply(modifier=modifier.name)
    mesh = obj.data
    if mesh.has_custom_normals:
        bpy.ops.mesh.customdata_custom_splitnormals_clear()
    # Buildings read as flat planes: hard edges stay hard and only round pipes and tanks are smoothed.
    bpy.ops.object.shade_smooth_by_angle(angle=math.radians(28))
    print('TRIANGLES', count, '->', len(obj.data.polygons), flush=True)


def write_texture(image, path, args):
    if tuple(image.size) != (args.texture, args.texture):
        image.scale(args.texture, args.texture)
    pixels = np.empty(args.texture * args.texture * 4, dtype=np.float32)
    image.pixels.foreach_get(pixels)
    pixels = pixels.reshape(-1, 4)
    colour = pixels[:, :3]
    if args.saturation != 1:
        grey = colour @ np.array([.2126, .7152, .0722], dtype=np.float32)
        colour = grey[:, None] + (colour - grey[:, None]) * args.saturation
    colour = colour * np.array(args.tint, dtype=np.float32)
    if args.gain != 1:
        colour = colour * args.gain ** (1 / 2.2)
    pixels[:, :3] = np.clip(colour, 0, 1)
    pixels[:, 3] = 1
    output = bpy.data.images.new('diffuse', args.texture, args.texture, alpha=False)
    output.pixels.foreach_set(pixels.ravel())
    output.filepath_raw = str(path)
    output.file_format = 'PNG'
    output.save()
    return output


def front_wall(obj):
    """Game z of the facade: the plane with most wall area facing the road (Blender +Y), in the front third."""
    mesh = obj.data
    low, high = bounds(mesh)
    bins = {}
    for face in mesh.polygons:
        if face.normal.y > .9 and face.center.y > high[1] - (high[1] - low[1]) / 3:
            key = round(face.center.y / .1)
            bins[key] = bins.get(key, 0) + face.area
    if not bins:
        return -float(high[1])
    return -max(bins, key=bins.get) * .1


def finish(obj, image, args, sign):
    stem = args.stem
    material = bpy.data.materials.new(stem.name + '_baked')
    material.use_nodes = True
    shader = next(n for n in material.node_tree.nodes if n.type == 'BSDF_PRINCIPLED')
    shader.inputs['Roughness'].default_value = .85
    texture = material.node_tree.nodes.new('ShaderNodeTexImage')
    texture.image = image
    material.node_tree.links.new(shader.inputs['Base Color'], texture.outputs['Color'])
    obj.data.materials.clear()
    obj.data.materials.append(material)
    for face in obj.data.polygons:
        face.material_index = 0
    obj.name = obj.data.name = stem.name
    bpy.ops.object.select_all(action='DESELECT')
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.wm.obj_export(filepath=str(stem.with_suffix('.obj')), export_selected_objects=True,
                          forward_axis='NEGATIVE_Z', up_axis='Y', export_triangulated_mesh=True,
                          export_materials=False)
    texture_name = (args.shared_texture or stem.name) + '_diffuse.png'
    # Same matte response as the other baked buildings (REALISTIC_PACK.md).
    stem.with_suffix('.mtl').write_text(
        f'newmtl {material.name}\nNs 12.000000\nKa 1.000000 1.000000 1.000000\nKs 0.040000 0.040000 0.040000\n'
        f'Ke 0.000000 0.000000 0.000000\nNi 1.500000\nd 1.000000\nillum 2\nmap_Kd {texture_name}\n', encoding='utf-8')
    lines = stem.with_suffix('.obj').read_text(encoding='utf-8').splitlines()
    body = [line for line in lines if not line.startswith(('mtllib', 'usemtl', '#'))]
    first_face = next(i for i, line in enumerate(body) if line.startswith('f '))
    body.insert(first_face, f'usemtl {material.name}')
    stem.with_suffix('.obj').write_text(f'mtllib {stem.name}.mtl\n' + '\n'.join(body) + '\n', encoding='utf-8')
    wall = args.front_wall if args.front_wall is not None else front_wall(obj)
    stem.with_suffix('.toml').write_text(
        '# Tripo model; metres; front -Z\nsetback_from_road_m = 1.8\nscale = 1.0\n'
        f'front_wall_z_m = {wall:.4f}\n'
        '# The mesh already has its own entrance, so no generic door is placed in front of it.\n'
        'own_entrance = true\n'
        + (f'# Blank signboard: centre x, y, z, width, height. The game writes a shop name on it.\nsign_m = [{", ".join(f"{v:.4f}" for v in sign)}]\n'
           if sign else ''), encoding='utf-8')
    print('FRONT_WALL', round(wall, 3), flush=True)


def preview(obj, path):
    scene = bpy.context.scene
    low, high = bounds(obj.data)
    centre = Vector((low + high) / 2)
    radius = float(np.linalg.norm(high - low)) / 2
    world = bpy.data.worlds.new('Sky')
    scene.world = world
    world.use_nodes = True
    background = next(n for n in world.node_tree.nodes if n.type == 'BACKGROUND')
    background.inputs[0].default_value = (.75, .85, 1, 1)
    background.inputs[1].default_value = .7
    sun = bpy.data.objects.new('Sun', bpy.data.lights.new('Sun', 'SUN'))
    sun.data.energy = 3
    sun.rotation_euler = (math.radians(50), 0, math.radians(145))
    scene.collection.objects.link(sun)
    camera = bpy.data.objects.new('Camera', bpy.data.cameras.new('Camera'))
    scene.collection.objects.link(camera)
    scene.camera = camera
    camera.data.lens = 60
    scene.render.engine = 'BLENDER_EEVEE_NEXT'
    scene.view_settings.view_transform = 'Standard'
    scene.render.resolution_x = scene.render.resolution_y = 640
    for name, yaw in [('front', 150), ('back', -30)]:
        angle = math.radians(yaw)
        direction = Vector((math.sin(angle), -math.cos(angle), .45)).normalized()
        camera.location = centre + direction * radius * 4.2
        camera.rotation_euler = (centre - camera.location).to_track_quat('-Z', 'Y').to_euler()
        scene.render.filepath = str(path.with_name(f'{path.stem}_{name}.png'))
        bpy.ops.render.render(write_still=True)


def main():
    args = arguments()
    args.stem = args.stem.resolve()
    args.stem.parent.mkdir(parents=True, exist_ok=True)
    obj = load(args.source.resolve())
    image = base_texture(obj)
    fit(obj, args)
    if not args.no_straighten:
        straighten(obj)
    sign = signboard(obj, args.sign) if args.sign else None
    if args.floors:
        stack_floors(obj, *args.floors)
    reduce(obj, args.triangles)
    path = args.stem.with_name((args.shared_texture or args.stem.name) + '_diffuse.png')
    texture = bpy.data.images.load(str(path)) if args.shared_texture else write_texture(image, path, args)
    finish(obj, texture, args, sign)
    if args.preview:
        preview(obj, args.preview.resolve())


main()
