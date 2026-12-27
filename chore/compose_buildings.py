"""Compose different town buildings from storeys of the Tripo models. Run with Blender 4.5:

    blender --background --python chore/compose_buildings.py -- SOURCES OUTPUT [STEM ...]

SOURCES holds shop_001, shop_003, office_001, residential_008, urban_house_001 and urban_house_002 (OBJ, MTL and texture)
as they were in commit 06f4fbb. Every composed model uses one shared picture, downtown_atlas_diffuse.png, so more shapes
cost neither texture memory nor material changes. Colours of walls and awnings are varied by the shader per building.
"""
import math
import sys
from pathlib import Path

import bmesh
import bpy
import numpy as np

ATLAS = 'downtown_atlas_diffuse.png'
SIZE = 4096
# Texture and its place in the atlas: left, bottom, width, height (fractions).
TEXTURES = {
    'shop': ('shop_001', (0, 0, .5, .5)),
    'office': ('office_001', (.5, 0, .5, .5)),
    'flat': ('residential_008', (0, .5, .5, .5)),
    'machiya': ('urban_house_002', (.5, .5, .25, .5)),
    'house': ('urban_house_001', (.75, .5, .25, .5)),
}
MESHES = {'shop': 'shop_003', 'office': 'office_001', 'flat': 'residential_008', 'machiya': 'urban_house_002', 'house': 'urban_house_001'}
# Heights (m) of the storeys in the source models: name -> bottom, top. None is open ended.
STOREYS = {
    'shop': {'ground': (None, 4.62), 'f2': (4.62, 6.72), 'f3': (6.72, 9.92), 'f4': (9.92, 13.1), 'roof': (13.1, None)},
    'office': {'ground': (None, 4.7), 'f2': (4.7, 8.1), 'f3': (8.1, 11.35), 'f4': (11.35, 14.6), 'f5': (14.6, 17.6), 'roof': (21.2, None)},
    'flat': {'ground': (None, 3.6), 'f2': (3.6, 6.2), 'f3': (6.2, 8.8), 'f4': (8.8, 11.5), 'f5': (11.5, 14.2), 'roof': (19.9, None)},
    'machiya': {'all': (None, None), 'upper': (3.15, None)},
    'house': {'all': (None, None), 'upper': (2.95, None)},
}
# Part of the width (x from, x to) left out for a narrow front. Both side walls stay.
NARROW = {'shop': (-2.5, 2.9), 'office': (-2.3, 3.4), 'flat': (-1.0, 5.0)}
SIGN = (.5085, 3.8786, 4.9846, 9.7240, 1.0332)  # blank board of the shop front: x, z, y, width, height

SHOP, SLIM_SHOP, OFFICE, SLIM_OFFICE = (12, 11), (5.8, 12), (13.5, 10.5), (5.8, 13)
MODELS = {
    # Wide shops
    'shop_001': (SHOP, 'shop.ground shop.f2 flat.roof'),
    'shop_002': (SHOP, 'shop.ground flat.f2 flat.f3 flat.f4 flat.roof'),
    'shop_003': (SHOP, 'shop.ground shop.f2 shop.f3 shop.roof'),
    'shop_004': (SHOP, 'office.ground office.f2 office.f3 office.roof'),
    'shop_005': (SHOP, 'machiya.all | -machiya.all'),
    'shop_006': (SHOP, '-shop.ground -shop.f2 -shop.f3 -shop.f4 -office.roof'),
    'shop_007': (SHOP, '-shop.ground -office.f2 -office.f3 -office.f4 -office.roof'),
    'shop_008': (SHOP, 'shop.ground house.upper | -machiya.all'),
    # Narrow shops
    'shop_009': (SLIM_SHOP, 'shop.ground shop.f2 flat.roof'),
    'shop_010': (SLIM_SHOP, 'shop.ground flat.f2 flat.f3 flat.f4 flat.roof'),
    # shop_011 is the old wooden shop, a Tripo model of its own.
    'shop_012': (SLIM_SHOP, 'machiya.all'),
    'shop_013': (SLIM_SHOP, 'office.ground office.f2 office.f3 office.roof'),
    'shop_014': (SLIM_SHOP, '-shop.ground -house.upper'),
    'shop_015': (SLIM_SHOP, '-shop.ground -shop.f2 -shop.f3 -shop.f4 -shop.roof'),
    'shop_016': (SLIM_SHOP, 'shop.ground -machiya.upper'),
    # Wide offices
    'office_001': (OFFICE, 'office.ground office.f2 office.f3 office.f4 office.f5 office.f3 office.roof'),
    'office_002': (OFFICE, '-office.ground -office.f2 -office.f3 -office.f4 -flat.roof'),
    'office_003': (OFFICE, 'office.ground office.f2 office.f3 office.f4 office.f5 office.f2 office.f3 office.f4 office.roof'),
    'office_004': (OFFICE, 'office.ground shop.f3 shop.f4 shop.f3 shop.f4 flat.roof'),
    'office_005': (OFFICE, '-shop.ground -office.f2 -office.f3 -office.f4 -office.f5 -office.roof'),
    'office_006': (OFFICE, '-office.ground -shop.f3 -shop.f4 -shop.f3 -shop.f4 -shop.f3 -office.roof'),
    # Narrow offices
    'office_007': (SLIM_OFFICE, 'shop.ground office.f2 office.f3 office.f4 office.f5 office.roof'),
    'office_008': (SLIM_OFFICE, '-office.ground -office.f2 -office.f3 -office.f4 -flat.roof'),
    'office_009': (SLIM_OFFICE, 'shop.ground shop.f2 shop.f3 shop.f4 shop.f3 office.roof'),
    'office_010': (SLIM_OFFICE, '-office.ground -shop.f3 -shop.f4 -shop.f3 -shop.f4 -shop.f3 -flat.roof'),
    'office_011': (SLIM_OFFICE, 'shop.ground flat.f2 flat.f3 flat.f4 flat.f5 flat.f3 flat.roof'),
    'office_012': (SLIM_OFFICE, 'shop.ground shop.f2 shop.f3 shop.f4 shop.f3 shop.f4 shop.roof'),
    # Flats above shops and offices
    'residential_015': ((12, 13.5), 'shop.ground flat.f2 flat.f3 flat.f4 flat.f5 office.roof'),
    'residential_016': ((12, 13.5), '-office.ground -flat.f2 -flat.f3 -flat.f4 -flat.f5 -flat.f3 -flat.roof'),
    'residential_017': ((12, 13.5), '-shop.ground' + ' -flat.f2 -flat.f3 -flat.f4 -flat.f5' * 2 + ' -flat.f3 -office.roof'),
    'residential_018': ((12, 13.5), 'office.ground' + ' flat.f2 flat.f3 flat.f4 flat.f5' * 3 + ' office.roof'),
}


def load(sources, kind):
    bpy.ops.wm.obj_import(filepath=str(sources / (MESHES[kind] + '.obj')), forward_axis='NEGATIVE_Z', up_axis='Y')
    obj = bpy.context.selected_objects[0]
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    if kind in ('machiya', 'house'):
        # Used two at a time and never repeated upwards, so a lighter mesh keeps its joints.
        modifier = obj.modifiers.new('Reduce', 'DECIMATE')
        modifier.ratio = .55
        modifier.use_collapse_triangulate = True
        bpy.ops.object.modifier_apply(modifier=modifier.name)
    mesh = bmesh.new()
    mesh.from_mesh(obj.data)
    left, bottom, width, height = TEXTURES[kind][1]
    layer = mesh.loops.layers.uv.active
    for face in mesh.faces:
        for loop in face.loops:
            uv = loop[layer].uv
            uv.x, uv.y = left + min(max(uv.x, 0), 1) * width, bottom + min(max(uv.y, 0), 1) * height
    bpy.data.objects.remove(obj)
    return mesh


def planes(mesh):
    """Positions of the four main walls: x low, x high, y back, y front."""
    result = []
    for axis, sign in ((0, -1), (0, 1), (1, -1), (1, 1)):
        centre = [f.calc_center_median()[axis] for f in mesh.faces]
        middle = (min(centre) + max(centre)) / 2
        bins = {}
        for face, position in zip(mesh.faces, centre):
            if face.normal[axis] * sign > .9 and (position - middle) * sign > 0:
                key = round(position / .1)
                bins[key] = bins.get(key, 0) + face.calc_area()
        # The wall is the outermost plane that holds a good share of the area.
        limit = max(bins.values()) * .5
        result.append(max((key for key, area in bins.items() if area >= limit), key=lambda key: key * sign) * .1)
    return result


def cut(mesh, axis, position, keep_above):
    if position is None:
        return
    point, normal = [0, 0, 0], [0, 0, 0]
    point[axis], normal[axis] = position, 1 if keep_above else -1
    bmesh.ops.bisect_plane(mesh, geom=mesh.verts[:] + mesh.edges[:] + mesh.faces[:], plane_co=point, plane_no=normal, clear_inner=True)


def without_middle(mesh, low, high):
    parts = []
    for side in (0, 1):
        part = mesh.copy()
        cut(part, 0, high if side else low, bool(side))
        bmesh.ops.translate(part, verts=part.verts[:], vec=((low - high) * side, 0, 0))
        parts.append(part)
    return joined(parts)


def joined(parts):
    result = bmesh.new()
    for part in parts:
        mesh = bpy.data.meshes.new('part')
        part.to_mesh(mesh)
        result.from_mesh(mesh)
        bpy.data.meshes.remove(mesh)
        part.free()
    return result


def slab(body, z, plain):
    """Thin course between two storeys. It hides the open edges where they do not match."""
    mesh = bmesh.new()
    bmesh.ops.create_cube(mesh, size=1)
    x0, x1, y0, y1 = body
    for vertex in mesh.verts:
        vertex.co = ((x0 + x1) / 2 + vertex.co.x * (x1 - x0 + .16), (y0 + y1) / 2 + vertex.co.y * (y1 - y0 + .16), z + vertex.co.z * .18)
    layer = mesh.loops.layers.uv.new('UVMap')
    for face in mesh.faces:
        for loop in face.loops:
            loop[layer].uv = (plain[0] + (loop.vert.co.x + loop.vert.co.y) * .0004, plain[1] + loop.vert.co.z * .0004)
    return mesh


def stack(library, text, narrow, plain):
    """One building from bottom to top. Returns its mesh and the sign position."""
    parts, sign, body, height = [], None, None, 0
    for token in text.split():
        mirrored = token.startswith('-')
        kind, storey = token.lstrip('-').split('.')
        whole, gap = library[kind], NARROW.get(kind) if narrow else None
        mesh = whole.copy()
        low, high = STOREYS[kind][storey]
        cut(mesh, 2, low, True)
        cut(mesh, 2, high, False)
        box = list(library[kind + '.walls'])
        if gap:
            mesh = without_middle(mesh, *gap)
            box[1] -= gap[1] - gap[0]
        if body is None:
            body = [-(box[1] - box[0]) / 2, (box[1] - box[0]) / 2, box[2], box[3]]
        scale = [(body[1] - body[0]) / (box[1] - box[0]) * (-1 if mirrored else 1), (body[3] - body[2]) / (box[3] - box[2])]
        lift = height - (low or 0)

        def place(x, y, z):
            return (x - (box[0] + box[1]) / 2) * scale[0], body[2] + (y - box[2]) * scale[1], z + lift
        for vertex in mesh.verts:
            vertex.co = place(*vertex.co)
        if mirrored:
            bmesh.ops.reverse_faces(mesh, faces=mesh.faces[:])
        if kind == 'shop' and storey == 'ground':
            x, z, y, width, tall = SIGN
            if gap:
                x, width = x - (gap[1] - gap[0]) / 2, width - (gap[1] - gap[0])
            x, y, z = place(x, y, z)
            sign = [x, z, -y, width * abs(scale[0]), tall]
        if parts and storey != 'roof' and (kind != previous or low is None):
            parts.append(slab(body, height, plain))
        elif parts and kind != previous:
            parts.append(slab(body, height, plain))
        parts.append(mesh)
        previous = kind
        height = height + (high - (low or 0)) if high else height
    return joined(parts), sign


def limits(mesh):
    points = np.array([v.co[:] for v in mesh.verts])
    return points.min(0), points.max(0)


def compose(library, stem, output, plain):
    (width, depth), text = MODELS[stem]
    units, signs = text.split('|'), []
    meshes = []
    for index, unit in enumerate(units):
        mesh, sign = stack(library, unit, width < 7 or len(units) > 1, plain)
        low, high = limits(mesh)
        share = width / len(units) - (.08 if len(units) > 1 else 0)
        scale = share / (high[0] - low[0]), depth / (high[1] - low[1])
        if unit.strip().endswith('machiya.all'):
            scale = scale[0], min(scale[1], scale[0] * 1.35)
        centre = (index - (len(units) - 1) / 2) * width / len(units)
        shift = centre - (low[0] + high[0]) / 2 * scale[0], depth / 2 - high[1] * scale[1]
        for vertex in mesh.verts:
            vertex.co = vertex.co.x * scale[0] + shift[0], vertex.co.y * scale[1] + shift[1], vertex.co.z - low[2]
        if sign:
            signs.append([sign[0] * scale[0] + shift[0], sign[1] - low[2], sign[2] * scale[1] - shift[1], sign[3] * scale[0], sign[4]])
        meshes.append(mesh)
    mesh = joined(meshes)
    bmesh.ops.triangulate(mesh, faces=mesh.faces[:])
    bmesh.ops.dissolve_degenerate(mesh, edges=mesh.edges[:], dist=1e-5)
    bmesh.ops.triangulate(mesh, faces=mesh.faces[:])
    front = -planes(mesh)[3]
    folder = output / ('residential' if stem.startswith('residential') else 'commercial')
    folder.mkdir(parents=True, exist_ok=True)
    data = bpy.data.meshes.new(stem)
    mesh.to_mesh(data)
    mesh.free()
    obj = bpy.data.objects.new(stem, data)
    bpy.context.scene.collection.objects.link(obj)
    bpy.ops.object.select_all(action='DESELECT')
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.shade_smooth_by_angle(angle=math.radians(28))
    path = folder / (stem + '.obj')
    bpy.ops.wm.obj_export(filepath=str(path), export_selected_objects=True, forward_axis='NEGATIVE_Z', up_axis='Y',
                          export_triangulated_mesh=True, export_materials=False)
    lines = [line for line in path.read_text(encoding='utf-8').splitlines() if not line.startswith(('mtllib', 'usemtl', '#'))]
    lines.insert(next(i for i, line in enumerate(lines) if line.startswith('f ')), 'usemtl downtown_baked')
    path.write_text(f'mtllib {stem}.mtl\n' + '\n'.join(lines) + '\n', encoding='utf-8')
    texture = ('../commercial/' if folder.name == 'residential' else '') + ATLAS
    path.with_suffix('.mtl').write_text(
        'newmtl downtown_baked\nNs 12.000000\nKa 1.000000 1.000000 1.000000\nKs 0.040000 0.040000 0.040000\n'
        f'Ke 0.000000 0.000000 0.000000\nNi 1.500000\nd 1.000000\nillum 2\nmap_Kd {texture}\n', encoding='utf-8')
    path.with_suffix('.toml').write_text(
        '# Composed from Tripo models by chore/compose_buildings.py; metres; front -Z\nsetback_from_road_m = 1.8\nscale = 1.0\n'
        f'front_wall_z_m = {front:.4f}\n'
        '# The mesh already has its own entrance, so no generic door is placed in front of it.\nown_entrance = true\n'
        + (f'# Blank signboard: centre x, y, z, width, height. The game writes a shop name on it.\n'
           f'sign_m = [{", ".join(f"{v:.4f}" for v in signs[0])}]\n' if signs else ''), encoding='utf-8')
    print('MODEL', stem, len(data.polygons), 'height', round(max(v.co.z for v in data.vertices), 1), 'front', round(front, 2), flush=True)


def atlas(sources, path):
    picture = np.ones((SIZE, SIZE, 4), dtype=np.float32)
    for name, (left, bottom, width, height) in TEXTURES.values():
        image = bpy.data.images.load(str(sources / (name + '_diffuse.png')))
        size = round(width * SIZE), round(height * SIZE)
        image.scale(*size)
        pixels = np.empty(size[0] * size[1] * 4, dtype=np.float32)
        image.pixels.foreach_get(pixels)
        if name == 'office_001':
            # The blue bricks would tint every wall colour of the shader. The windows stay blue enough to read as glass.
            grey = pixels.reshape(-1, 4)[:, :3] @ np.array([.2126, .7152, .0722], dtype=np.float32)
            pixels.reshape(-1, 4)[:, :3] = np.clip((grey[:, None] + (pixels.reshape(-1, 4)[:, :3] - grey[:, None]) * .45) * 1.25, 0, 1)
        x, y = round(left * SIZE), round(bottom * SIZE)
        picture[y:y + size[1], x:x + size[0]] = pixels.reshape(size[1], size[0], 4)
    output = bpy.data.images.new('atlas', SIZE, SIZE, alpha=False)
    output.pixels.foreach_set(picture.ravel())
    output.filepath_raw = str(path)
    output.file_format = 'PNG'
    output.save()


def main():
    arguments = sys.argv[sys.argv.index('--') + 1:]
    sources, output, stems = Path(arguments[0]).resolve(), Path(arguments[1]).resolve(), arguments[2:]
    bpy.ops.wm.read_factory_settings(use_empty=True)
    (output / 'commercial').mkdir(parents=True, exist_ok=True)
    if not stems:
        atlas(sources, output / 'commercial' / ATLAS)
    library = {}
    for kind in MESHES:
        library[kind] = load(sources, kind)
        library[kind + '.walls'] = planes(library[kind])
        print('WALLS', kind, [round(v, 1) for v in library[kind + '.walls']], flush=True)
    # A plain spot of the flat roof, for the courses between storeys.
    layer = library['flat'].loops.layers.uv.active
    roof = max((f for f in library['flat'].faces if f.normal.z > .98 and 19.5 < f.calc_center_median().z < 21), key=lambda f: f.calc_area())
    plain = np.mean([loop[layer].uv[:] for loop in roof.loops], axis=0)
    for stem in stems or MODELS:
        compose(library, stem, output, plain)


main()
