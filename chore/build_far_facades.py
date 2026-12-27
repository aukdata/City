"""Build the farthest distance models (lod2) of all buildings. Run with Blender 4.5 after scripts/build_model_lods.py:

    blender --background --python chore/build_far_facades.py

Each building becomes a closed shell of one to three hundred triangles. Its five sides are pictured straight on and packed into
one texture for all buildings, so a distant town is a few meshes with a single material.
"""
import json
import math
from pathlib import Path

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

BUILDINGS = Path(__file__).resolve().parents[1] / 'App/assets/buildings'
LODS = BUILDINGS.parent / 'lod'
TEXTURE = LODS / 'buildings/far_facades_diffuse.png'
WIDTH, PAD = 2048, 4
# Direction from which a side is seen: normal, picture right, picture up (Blender axes; the front is +Y).
VIEWS = {
    'front': ((0, 1, 0), (-1, 0, 0), (0, 0, 1)), 'back': ((0, -1, 0), (1, 0, 0), (0, 0, 1)),
    'right': ((1, 0, 0), (0, 1, 0), (0, 0, 1)), 'left': ((-1, 0, 0), (0, -1, 0), (0, 0, 1)),
    'top': ((0, 0, 1), (1, 0, 0), (0, 1, 0)),
}


def clear():
    for obj in list(bpy.data.objects):
        if obj.type == 'MESH':
            bpy.data.objects.remove(obj)


def load(path):
    clear()
    bpy.ops.wm.obj_import(filepath=str(path), forward_axis='NEGATIVE_Z', up_axis='Y')
    obj = bpy.context.selected_objects[0]
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    return obj


def picture(camera, low, high, view, scale):
    """Straight view of one side, with the background filled from the nearest painted pixels."""
    normal, right, up = (Vector(v) for v in VIEWS[view])
    centre, size = (low + high) / 2, high - low
    width, height = (max(4, math.ceil(abs(size.dot(axis)) * scale)) for axis in (right, up))
    camera.matrix_world = Matrix.Translation(centre + normal * 100) @ Matrix((right, up, normal)).transposed().to_4x4()
    camera.data.ortho_scale = max(width, height) / scale
    render = bpy.context.scene.render
    render.resolution_x, render.resolution_y = width, height
    render.filepath = str(Path(bpy.app.tempdir) / 'side.png')
    bpy.ops.render.render(write_still=True)
    image = bpy.data.images.load(render.filepath)
    pixels = np.array(image.pixels[:], dtype=np.float32).reshape(height, width, 4)
    bpy.data.images.remove(image)
    # Background showing through at the edges would become dark seams.
    padded = np.zeros((height + PAD * 2, width + PAD * 2, 4), dtype=np.float32)
    padded[PAD:-PAD, PAD:-PAD] = pixels
    colour, known = padded[..., :3], padded[..., 3] > .95
    colour[~known] = 0
    while not known.all():
        total, count = np.zeros_like(colour), np.zeros(known.shape, dtype=np.float32)
        for dy, dx in ((0, 1), (0, -1), (1, 0), (-1, 0)):
            source = np.roll(known, (dy, dx), (0, 1)).copy()
            shifted = np.roll(colour, (dy, dx), (0, 1))
            if dy:
                source[0 if dy > 0 else -1] = False
            if dx:
                source[:, 0 if dx > 0 else -1] = False
            total += shifted * source[..., None]
            count += source
        new = ~known & (count > 0)
        if not new.any():
            break
        colour[new] = total[new] / count[new][:, None]
        known |= new
    return colour


def shell(obj, low, high, target):
    """Closed, light outline of the building."""
    obj.data.materials.clear()
    while obj.data.uv_layers:
        obj.data.uv_layers.remove(obj.data.uv_layers[0])
    thick = obj.modifiers.new('Thick', 'SOLIDIFY')
    voxel = max(.22, max(high - low) / 220)
    thick.thickness = voxel * 2.3
    remesh = obj.modifiers.new('Remesh', 'REMESH')
    remesh.mode = 'VOXEL'
    remesh.voxel_size = voxel
    for modifier in (thick, remesh):
        bpy.ops.object.modifier_apply(modifier=modifier.name)
    # Keep the outer skin, the largest connected piece.
    mesh = bmesh.new()
    mesh.from_mesh(obj.data)
    islands, seen = [], set()
    mesh.faces.ensure_lookup_table()
    for face in mesh.faces:
        if face.index in seen:
            continue
        group, queue = [], [face]
        seen.add(face.index)
        while queue:
            current = queue.pop()
            group.append(current)
            for edge in current.edges:
                for other in edge.link_faces:
                    if other.index not in seen:
                        seen.add(other.index)
                        queue.append(other)
        islands.append(group)
    largest = max(islands, key=lambda group: sum(f.calc_area() for f in group))
    bmesh.ops.delete(mesh, geom=[f for group in islands if group is not largest for f in group], context='FACES')
    mesh.to_mesh(obj.data)
    mesh.free()
    for ratio_target in (target * 8, target):
        modifier = obj.modifiers.new('Reduce', 'DECIMATE')
        obj.data.calc_loop_triangles()
        modifier.ratio = min(1, ratio_target / len(obj.data.loop_triangles))
        modifier.use_collapse_triangulate = True
        bpy.ops.object.modifier_apply(modifier=modifier.name)
    # Voxels and collapse shrink or grow the outline a little.
    points = np.array([v.co[:] for v in obj.data.vertices])
    start, end = points.min(0), points.max(0)
    for vertex in obj.data.vertices:
        for axis in range(3):
            vertex.co[axis] = low[axis] + (vertex.co[axis] - start[axis]) / (end[axis] - start[axis]) * (high[axis] - low[axis])


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.engine = 'BLENDER_WORKBENCH'
    scene.display.shading.light, scene.display.shading.color_type = 'FLAT', 'TEXTURE'
    scene.display.render_aa = '8'
    scene.view_settings.view_transform = 'Standard'
    scene.render.film_transparent = True
    camera = bpy.data.objects.new('Camera', bpy.data.cameras.new('Camera'))
    camera.data.type, camera.data.clip_end = 'ORTHO', 500
    scene.collection.objects.link(camera)
    scene.camera = camera
    sources = sorted(p for folder in ('residential', 'commercial') for p in (BUILDINGS / folder).glob('*.obj'))
    tiles, extents = [], {}
    for source in sources:
        obj = load(source)
        points = np.array([v.co[:] for v in obj.data.vertices])
        low, high = Vector(points.min(0)), Vector(points.max(0))
        extents[source] = low, high
        scale = min(8, 240 / max(high - low))
        for view in VIEWS:
            tiles.append((source, view, picture(camera, low, high, view, scale)))
    # Shelf packing, tallest first.
    spots = []
    places, x, y, shelf = {}, 0, 0, 0
    for source, view, colour in sorted(tiles, key=lambda t: -t[2].shape[0]):
        height, width = colour.shape[:2]
        if x + width > WIDTH:
            x, y, shelf = 0, y + shelf, 0
        spots.append((x, y, colour))
        places[source, view] = x + PAD, y + PAD, width - PAD * 2, height - PAD * 2
        x, shelf = x + width, max(shelf, height)
    rows = math.ceil((y + shelf) / 256) * 256
    atlas = np.full((rows, WIDTH, 4), 1, dtype=np.float32)
    atlas[..., :3] = .5
    for x, y, colour in spots:
        atlas[y:y + colour.shape[0], x:x + colour.shape[1], :3] = colour
    print('ATLAS', WIDTH, rows, flush=True)
    image = bpy.data.images.new('far', WIDTH, rows, alpha=False)
    image.pixels.foreach_set(atlas.ravel())
    image.filepath_raw, image.file_format = str(TEXTURE), 'PNG'
    image.save()
    manifest = json.loads((LODS / 'manifest.json').read_text(encoding='utf-8'))
    for source in sources:
        obj, (low, high) = load(source), extents[source]
        size = high - low
        shell(obj, low, high, 280 if max(size.x, size.y) > 13 else 90 if size.z < 12 else 130)
        mesh = bmesh.new()
        mesh.from_mesh(obj.data)
        # Nobody sees the underside.
        bmesh.ops.delete(mesh, geom=[f for f in mesh.faces if f.normal.z < -.9 and f.calc_center_median().z < low.z + .5], context='FACES')
        # The open rim stands on the ground.
        for vertex in mesh.verts:
            if vertex.co.z < low.z + .6 and any(edge.is_boundary for edge in vertex.link_edges):
                vertex.co.z = low.z
        layer = mesh.loops.layers.uv.new('UVMap')
        for face in mesh.faces:
            # A pitched roof is read from above, everything steep from its side.
            view = max(VIEWS, key=lambda v: face.normal.dot(Vector(VIEWS[v][0])) * (1.4 if v == 'top' else 1))
            left, bottom, width, height = places[source, view]
            _, right, up = (Vector(v) for v in VIEWS[view])
            for loop in face.loops:
                offset = loop.vert.co - (low + high) / 2
                u = offset.dot(right) / abs((high - low).dot(right)) + .5
                v = offset.dot(up) / abs((high - low).dot(up)) + .5
                loop[layer].uv = (left + u * width) / WIDTH, (bottom + v * height) / rows
        mesh.to_mesh(obj.data)
        mesh.free()
        bpy.ops.object.shade_flat()
        output = LODS / 'buildings' / source.parent.name / f'{source.stem}.lod2.obj'
        bpy.ops.wm.obj_export(filepath=str(output), export_selected_objects=True, forward_axis='NEGATIVE_Z', up_axis='Y',
                              export_triangulated_mesh=True, export_materials=False)
        lines = [line for line in output.read_text(encoding='utf-8').splitlines() if not line.startswith(('mtllib', 'usemtl', '#'))]
        lines.insert(next(i for i, line in enumerate(lines) if line.startswith('f ')), 'usemtl far_facades')
        output.write_text(f'mtllib {output.stem}.mtl\n' + '\n'.join(lines) + '\n', encoding='utf-8')
        output.with_suffix('.mtl').write_text(
            'newmtl far_facades\nNs 12.000000\nKa 1.000000 1.000000 1.000000\nKs 0.040000 0.040000 0.040000\n'
            f'Ke 0.000000 0.000000 0.000000\nNi 1.500000\nd 1.000000\nillum 2\nmap_Kd ../{TEXTURE.name}\n', encoding='utf-8')
        entry = next(e for e in manifest if e['source'] == source.relative_to(BUILDINGS.parent).as_posix())
        for level in entry['levels']:
            if level['level'] == 2:
                print('FAR', source.stem, level['triangles'], '->', len(obj.data.polygons), flush=True)
                level['triangles'] = len(obj.data.polygons)
    (LODS / 'manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')


main()
