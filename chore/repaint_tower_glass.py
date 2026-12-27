"""Repaint the blotchy window bands of the office towers as separate panes with glass and blinds.

    python chore/repaint_tower_glass.py

A window band is a run of upright faces whose baked picture is a mottled blue-grey. Every texel is painted from its
position on the building, so panes line up between neighbouring faces and with the distance models.
"""
from pathlib import Path

import numpy as np
from PIL import Image

FOLDER = Path(__file__).resolve().parents[1] / 'App/assets/buildings/commercial'
PANE = 1.6


def noise(*values):
    """Repeatable value from 0 to 1 for whole numbers."""
    total = sum(np.asarray(v, dtype=np.float64) * k for v, k in zip(values, (127.1, 311.7, 74.7)))
    return np.modf(np.abs(np.sin(total) * 43758.5453))[0]


def main():
    for stem in ('office_tower_001', 'office_tower_002'):
        points, uvs, faces = [], [], []
        for line in (FOLDER / f'{stem}.obj').read_text(encoding='utf-8').splitlines():
            key, *rest = line.split() or ['']
            if key == 'v':
                points.append([float(v) for v in rest[:3]])
            elif key == 'vt':
                uvs.append([float(v) for v in rest[:2]])
            elif key == 'f':
                corners = [[int(i or 0) - 1 for i in c.split('/')[:2]] for c in rest]
                faces += [(corners[0], corners[i], corners[i + 1]) for i in range(1, len(corners) - 1)]
        points, uvs = np.array(points), np.array(uvs)
        path = FOLDER / f'{stem}_diffuse.png'
        picture = np.asarray(Image.open(path).convert('RGB'), dtype=np.float32) / 255
        size = picture.shape[0]
        result, painted, glass = picture.copy(), np.zeros(picture.shape[:2], bool), 0
        for face in faces:
            p = points[[c[0] for c in face]]
            t = uvs[[c[1] for c in face]] * size
            t[:, 1] = size - t[:, 1]
            normal = np.cross(p[1] - p[0], p[2] - p[0])
            length = np.linalg.norm(normal)
            area = (t[1, 0] - t[0, 0]) * (t[2, 1] - t[0, 1]) - (t[2, 0] - t[0, 0]) * (t[1, 1] - t[0, 1])
            if length < 1e-9 or abs(area) < 1e-6 or abs(normal[1]) > .3 * length:
                continue
            x0, y0 = np.maximum(np.floor(t.min(0)).astype(int) - 2, 0)
            x1, y1 = np.minimum(np.ceil(t.max(0)).astype(int) + 2, size)
            x, y = np.meshgrid(np.arange(x0, x1) + .5, np.arange(y0, y1) + .5)
            a = ((t[1, 0] - x) * (t[2, 1] - y) - (t[2, 0] - x) * (t[1, 1] - y)) / area
            b = ((t[2, 0] - x) * (t[0, 1] - y) - (t[0, 0] - x) * (t[2, 1] - y)) / area
            c = 1 - a - b
            inside = (a >= 0) & (b >= 0) & (c >= 0)
            window = picture[y0:y1, x0:x1]
            if inside.sum() < 12:
                continue
            texels = window[inside]
            red, green, blue = np.median(texels, 0)
            if not (texels.std(0).mean() > .055 and .15 < green < .75 and abs(green - red) < .075 and blue >= red - .01):
                continue
            glass += 1
            # A border of two texels keeps the old picture from bleeding in.
            border = 2.5 * max(np.linalg.norm(t[i] - t[(i + 1) % 3]) for i in range(3)) / abs(area)
            near = (a >= -border) & (b >= -border) & (c >= -border)
            position = a[..., None] * p[0] + b[..., None] * p[1] + c[..., None] * p[2]
            side = 2 if abs(normal[0]) > abs(normal[2]) else 0
            along, height = position[..., side] / PANE, position[..., 1]
            pane, storey = np.floor(along), np.floor(p[:, 1].mean() / 1.7)
            low, high = p[:, 1].min(), p[:, 1].max()
            level = np.clip((height - low) / max(high - low, .1), 0, 1)
            wall = side * 2 + (normal[2 - side] > 0)
            tone = noise(pane, storey, wall)
            colour = np.array([.26, .32, .355]) * (.80 + .35 * level[..., None] + .22 * tone[..., None])
            blind = (noise(pane, storey, wall + 9) > .62) & (level > 1 - .75 * noise(pane, storey, wall + 17))
            colour = np.where(blind[..., None], np.array([.50, .53, .53]) * (.92 + .1 * tone[..., None]), colour)
            frame = np.abs(along - pane - .5) > .46
            colour = np.where(frame[..., None], np.array([.36, .42, .43]), colour)
            fill = near & (inside | ~painted[y0:y1, x0:x1])
            result[y0:y1, x0:x1][fill] = colour[fill]
            painted[y0:y1, x0:x1] |= inside
        print(stem, 'glass faces', glass, 'of', len(faces))
        Image.fromarray((np.clip(result, 0, 1) * 255 + .5).astype(np.uint8)).save(path, optimize=True)


main()
