"""Drop model faces that lie pressed against another part, and repave plank-like forecourts.

    python chore/remove_hidden_faces.py

Buildings are drawn from both sides. The back of a thin window band sits against its wall, and once the distance model
flattens the band, that unlit back flickers through the glass as black dashes. The underside of a ground slab does the
same to its paving. Nobody can see such faces, so they go.
Run again after rebuilding the near models or `build_model_lods.py`; a second run changes nothing.
"""
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageFilter, PngImagePlugin

ASSETS = Path(__file__).resolve().parents[1] / 'App/assets'
MODELS = ('commercial/office_tower', 'commercial/city_hall', 'commercial/hospital', 'commercial/school',
          'commercial/shopping_mall', 'commercial/convenience', 'commercial/fuel', 'commercial/public',
          'commercial/factory', 'residential/rural_house')
# Models whose ground slab carries a plank picture.
PAVED = ('office_tower', 'city_hall', 'hospital', 'school', 'convenience_urban', 'public', 'factory_0')
REACH = .05
INSET = np.array([(a, b, 1 - a - b) for a in np.linspace(.02, .96, 6) for b in np.linspace(.02, .96, 6) if a + b < .99])


def read(path):
    lines = path.read_bytes().decode('utf-8').splitlines(keepends=True)
    points, uvs, faces = [], [], []
    for number, line in enumerate(lines):
        key, *rest = line.split() or ['']
        if key == 'v':
            points.append([float(x) for x in rest[:3]])
        elif key == 'vt':
            uvs.append([float(x) for x in rest[:2]])
        elif key == 'f':
            faces.append((number, [[int(i or 0) - 1 for i in c.split('/')] for c in rest]))
    return lines, np.array(points), np.array(uvs), faces


def hidden_faces(points, faces, least):
    """Indices of faces wholly covered, between `least` and REACH metres ahead, by faces looking back at them."""
    owner, corners = [], []
    for index, (_, face) in enumerate(faces):
        for i in range(1, len(face) - 1):
            owner.append(index)
            corners.append([points[face[k][0]] for k in (0, i, i + 1)])
    owner, corners = np.array(owner), np.array(corners)
    edge1, edge2 = corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]
    normal = np.cross(edge1, edge2)
    length = np.linalg.norm(normal, axis=1)
    sound = length > 1e-9
    normal[sound] /= length[sound, None]
    d00, d01, d11 = (edge1 ** 2).sum(1), (edge1 * edge2).sum(1), (edge2 ** 2).sum(1)
    scale = np.where(sound, length ** 2, 1)
    low, high = corners.min(1) - REACH, corners.max(1) + REACH
    covered = np.zeros(len(owner), bool)
    for t in np.nonzero(sound)[0]:
        near = (low <= corners[t].max(0)).all(1) & (high >= corners[t].min(0)).all(1)
        ahead = np.nonzero(near & sound & (normal @ normal[t] < -.99))[0]
        if not len(ahead):
            continue
        offset = (INSET @ corners[t])[:, None] - corners[ahead, 0]
        gap = (offset * normal[ahead]).sum(2)
        a, b = (offset * edge1[ahead]).sum(2), (offset * edge2[ahead]).sum(2)
        v = (d11[ahead] * a - d01[ahead] * b) / scale[ahead]
        w = (d00[ahead] * b - d01[ahead] * a) / scale[ahead]
        inside = (v >= -1e-3) & (w >= -1e-3) & (v + w <= 1.001) & (gap > least) & (gap < REACH)
        covered[t] = inside.any(1).all()
    visible = {o for o, c, s in zip(owner, covered, sound) if s and not c}
    return {o for o, c, s in zip(owner, covered, sound) if s and c} - visible


def undersides(points, faces):
    """Numbers of the level faces that lie on the ground and look down."""
    result = set()
    for number, face in faces:
        p = points[[c[0] for c in face]]
        normal = sum(np.cross(p[i] - p[0], p[i + 1] - p[0]) for i in range(1, len(p) - 1))
        if normal[1] < -.99 * np.linalg.norm(normal) and p[:, 1].max() < .05:
            result.add(number)
    return result


def clean(path, least):
    lines, points, _, faces = read(path)
    drop = undersides(points, faces) | {faces[i][0] for i in hidden_faces(points, faces, least)}
    if not drop:
        return
    keep = [face for number, face in faces if number not in drop]
    used = [sorted({c[k] for face in keep for c in face if len(c) > k}) for k in range(3)]
    renumber = [{old: new + 1 for new, old in enumerate(ids)} for ids in used]
    seen, result = {'v': -1, 'vt': -1, 'vn': -1}, []
    for number, line in enumerate(lines):
        key = line.split(None, 1)[0] if line.strip() else ''
        if key in seen:
            seen[key] += 1
            if seen[key] not in renumber[('v', 'vt', 'vn').index(key)]:
                continue
        elif key == 'f':
            if number in drop:
                continue
            ending = line[len(line.rstrip('\r\n')):]
            corners = [[int(i) if i else 0 for i in c.split('/')] for c in line.split()[1:]]
            line = 'f ' + ' '.join('/'.join(str(renumber[k][i - 1]) if i else '' for k, i in enumerate(c))
                                   for c in corners) + ending
        result.append(line)
    path.write_bytes(''.join(result).encode('utf-8'))
    print(path.relative_to(ASSETS), len(faces), '->', len(keep))


def triangles(path):
    return sum(len(line.split()) - 3 for line in path.read_text(encoding='utf-8').splitlines() if line.startswith('f '))


def update_manifest(path):
    text = path.read_bytes().decode('utf-8')
    items = json.loads(text)
    for item in items:
        item['sourceTriangles'] = triangles(ASSETS / item['source'])
        for level in item['levels']:
            level['triangles'] = triangles(ASSETS / level['path'])
    result = json.dumps(items, indent=2, ensure_ascii=False) + ('\n' if text.endswith('\n') else '')
    path.write_bytes((result.replace('\n', '\r\n') if '\r\n' in text else result).encode('utf-8'))


def pave(model):
    """Paint concrete paving over the plank picture on the ground slab, keeping the baked soft shadows."""
    path = model.with_name(f'{model.stem}_diffuse.png')
    source = Image.open(path)
    if source.info.get('forecourt') == 'paved':
        return
    _, points, uvs, faces = read(model)
    picture = np.asarray(source.convert('RGB'), dtype=np.float32) / 255
    size, slabs = picture.shape[0], []
    for _, face in faces:
        for i in range(1, len(face) - 1):
            corners = [face[0], face[i], face[i + 1]]
            p = points[[c[0] for c in corners]]
            normal = np.cross(p[1] - p[0], p[2] - p[0])
            if normal[1] > max(20, .99 * np.linalg.norm(normal)):
                slabs.append((p[:, 1].max(), p, uvs[[c[1] for c in corners]] * (size, -size) + (0, size)))
    top, patches = min(s[0] for s in slabs), []
    for height, p, t in slabs:
        if height > top + .002:
            continue
        area = (t[1, 0] - t[0, 0]) * (t[2, 1] - t[0, 1]) - (t[2, 0] - t[0, 0]) * (t[1, 1] - t[0, 1])
        x0, y0 = np.maximum(np.floor(t.min(0)).astype(int) - 2, 0)
        x1, y1 = np.minimum(np.ceil(t.max(0)).astype(int) + 2, size)
        x, y = np.meshgrid(np.arange(x0, x1) + .5, np.arange(y0, y1) + .5)
        a = ((t[1, 0] - x) * (t[2, 1] - y) - (t[2, 0] - x) * (t[1, 1] - y)) / area
        b = ((t[2, 0] - x) * (t[0, 1] - y) - (t[0, 0] - x) * (t[2, 1] - y)) / area
        c = 1 - a - b
        border = 2.5 * max(np.linalg.norm(t[i] - t[(i + 1) % 3]) for i in range(3)) / abs(area)
        fill = (a >= -border) & (b >= -border) & (c >= -border)
        density = np.linalg.norm(t[1] - t[0]) / np.linalg.norm(p[1] - p[0])
        window = Image.fromarray((picture[y0:y1, x0:x1].mean(2) * 255).astype(np.uint8))
        light = np.asarray(window.filter(ImageFilter.GaussianBlur(.35 * density)), dtype=np.float32) / 255
        ground = a[..., None] * p[0] + b[..., None] * p[1] + c[..., None] * p[2]
        patches.append((slice(y0, y1), slice(x0, x1), fill, light, ground[..., [0, 2]] / .9))
    full = np.percentile(np.concatenate([light[fill] for _, _, fill, light, _ in patches]), 97)
    result = picture.copy()
    for rows, columns, fill, light, ground in patches:
        slab = np.floor(ground)
        tone = np.modf(np.abs(np.sin(slab @ (127.1, 311.7)) * 43758.5453))[0]
        joint = (np.abs(ground - slab - .5) > .47).any(2)
        grain = np.random.default_rng(1).normal(0, .012, tone.shape)
        shade = (.93 + .12 * tone + grain - .16 * joint) * np.clip(light / full * 1.1, .3, 1.05)
        result[rows, columns][fill] = (np.array([.47, .465, .45]) * shade[..., None])[fill]
    print(model.stem, 'ground at', top)
    mark = PngImagePlugin.PngInfo()
    mark.add_text('forecourt', 'paved')
    Image.fromarray((np.clip(result, 0, 1) * 255 + .5).astype(np.uint8)).save(path, optimize=True, pnginfo=mark)


def main():
    for prefix in PAVED:
        for model in sorted((ASSETS / 'buildings/commercial').glob(f'{prefix}*.obj')):
            pave(model)
    for prefix in MODELS:
        for path in sorted((ASSETS / 'buildings').glob(f'{prefix}_*.obj')):
            clean(path, .0005)
        for path in sorted((ASSETS / 'lod/buildings').glob(f'{prefix}_*.lod1.obj')):
            # Flattened bands may touch or cross their own backs: clear the ones well apart first.
            clean(path, .005)
            clean(path, .0005)
    update_manifest(ASSETS / 'lod/manifest.json')


main()
