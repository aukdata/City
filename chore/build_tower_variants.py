"""Build lower office towers for regional cities from the two tall ones.

    python chore/build_tower_variants.py

Whole storeys are taken out of the shaft, the plan is made narrower or shallower, and the shaft is repainted as stone or
white panels. The front stays on the same line, so the street setback does not change. Run it again after the tall towers
or their distance models have changed.
"""
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

ASSETS = Path(__file__).resolve().parents[1] / 'App/assets'
FOLDER = ASSETS / 'buildings/commercial'
LODS = ASSETS / 'lod/buildings/commercial'
STOREY, CUT = 3.6, 12.6  # metres; the cut starts between two window bands
# Name of the paint: source tower, colour of the shaft.
PAINTS = {'stone': ('office_tower_001', (.60, .54, .45)), 'panel': ('office_tower_002', (.72, .72, .69))}
# Model: paint, storeys taken out, width, depth.
VARIANTS = {
    'office_tower_003': ('stone', 15, 1.0, .60),
    'office_tower_004': ('panel', 23, .80, .72),
    'office_tower_005': ('stone', 17, .86, .80),
    'office_tower_006': ('panel', 19, .74, .74),
    'office_tower_007': ('stone', 12, .64, .92),
    'office_tower_008': ('panel', 21, 1.0, .56),
}


def read(path):
    lines = path.read_text(encoding='utf-8').splitlines()
    points = np.array([[float(v) for v in line.split()[1:4]] for line in lines if line.startswith('v ')])
    uvs = np.array([[float(v) for v in line.split()[1:3]] for line in lines if line.startswith('vt ')])
    faces = [[[int(i or 0) - 1 for i in c.split('/')] for c in line.split()[1:]] for line in lines if line.startswith('f ')]
    return lines, points, uvs, faces


def paint(name):
    stem, colour = PAINTS[name]
    _, points, uvs, faces = read(FOLDER / f'{stem}.obj')
    picture = Image.open(FOLDER / f'{stem}_diffuse.png').convert('RGB')
    size = picture.width
    mask = Image.new('L', picture.size)
    draw = ImageDraw.Draw(mask)
    for face in faces:
        height = points[[c[0] for c in face], 1]
        if height.max() - height.min() > 20:
            draw.polygon([(u * size, (1 - v) * size) for u, v in uvs[[c[1] for c in face]]], fill=255, outline=255)
    pixels = np.asarray(picture, dtype=np.float32) / 255
    shaft = np.asarray(mask) > 0
    grey = pixels[shaft] @ np.array([.2126, .7152, .0722], dtype=np.float32)
    result = pixels.copy()
    result[shaft] = np.clip(np.array(colour) * (.72 + .28 * grey / grey.mean())[:, None], 0, 1)
    Image.fromarray((result * 255 + .5).astype(np.uint8)).save(FOLDER / f'office_tower_{name}_diffuse.png')


def build(stem, source, target, texture):
    name, storeys, width, depth = VARIANTS[stem]
    lines, points, _, faces = read(source)
    removed = storeys * STOREY
    front = points[:, 2].min()
    height = points[:, 1]
    points[:, 1] = np.where(height <= CUT, height, np.where(height >= CUT + removed, height - removed, CUT))
    points[:, 0] *= width
    points[:, 2] = front + (points[:, 2] - front) * depth
    output, corner = [f'mtllib {target.stem}.mtl'], 0
    kept, face = 0, 0
    for line in lines:
        key = line.split(' ', 1)[0]
        if key == 'v':
            output.append('v {:.6f} {:.6f} {:.6f}'.format(*points[corner]))
            corner += 1
        elif key == 'f':
            p = points[[c[0] for c in faces[face]]]
            face += 1
            if np.linalg.norm(np.cross(p[1] - p[0], p[2] - p[0])) > 1e-7:
                output.append(line)
                kept += 1
        elif key == 'o':
            output.append(f'o {stem}')
        elif key == 'usemtl':
            output.append(f'usemtl office_tower_{name}')
        elif key not in ('mtllib', '#'):
            output.append(line)
    target.write_text('\n'.join(output) + '\n', encoding='utf-8')
    target.with_suffix('.mtl').write_text(
        f'newmtl office_tower_{name}\nNs 40.000000\nKa 1.000000 1.000000 1.000000\nKs 0.100000 0.100000 0.100000\n'
        f'Ke 0.000000 0.000000 0.000000\nNi 1.500000\nd 1.000000\nillum 2\nmap_Kd {texture}\n', encoding='utf-8')
    return kept, points[:, 1].max()


def main():
    for name in PAINTS:
        paint(name)
    manifest = ASSETS / 'lod/manifest.json'
    records = [r for r in json.loads(manifest.read_text(encoding='utf-8')) if Path(r['source']).stem not in VARIANTS]
    for stem, (name, *_) in VARIANTS.items():
        source, picture = PAINTS[name][0], f'office_tower_{name}_diffuse.png'
        triangles, height = build(stem, FOLDER / f'{source}.obj', FOLDER / f'{stem}.obj', picture)
        (FOLDER / f'{stem}.toml').write_text((FOLDER / f'{source}.toml').read_text(encoding='utf-8'), encoding='utf-8')
        # There are only a few towers in a city, so the middle model also serves the farthest distance in its own colours.
        levels = []
        for level in (1, 2):
            path = LODS / f'{stem}.lod{level}.obj'
            count, _ = build(stem, LODS / f'{source}.lod1.obj', path, f'../../../buildings/commercial/{picture}')
            levels.append({'level': level, 'path': path.relative_to(ASSETS).as_posix(), 'triangles': count})
        records.append({'source': f'buildings/commercial/{stem}.obj', 'sourceTriangles': triangles, 'levels': levels})
        print(stem, 'height', round(height, 1), 'triangles', triangles, levels[0]['triangles'])
    manifest.write_text(json.dumps(records, indent=2) + '\n', encoding='utf-8')


main()
