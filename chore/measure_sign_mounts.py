"""Find where a projecting sign and a rooftop billboard can stand on each composed shop and office.

Casts rays at the OBJ and writes two lines into the TOML next to it:
  sleeve_m    = [x, bottom, top, z]  outermost front corner that stays solid over the upper floors
  roof_sign_m = [y, z, width]        flat roof just behind the front parapet
Run with Python + NumPy from the repository root.
"""
import re
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1] / 'App/assets/buildings'
STEP = .5
# A sign must clear the pavement by 3 m and stay above the shop fascia.
LOWEST = 3.2
FASCIA_CLEARANCE = .25


def load(path):
    vertices, faces = [], []
    for line in path.read_text().splitlines():
        if line.startswith('v '):
            vertices.append([float(v) for v in line.split()[1:4]])
        elif line.startswith('f '):
            index = [int(p.split('/')[0]) for p in line.split()[1:]]
            index = [i - 1 if i > 0 else len(vertices) + i for i in index]
            faces += [(index[0], index[k], index[k + 1]) for k in range(1, len(index) - 1)]
    return np.array(vertices), np.array(faces)


def first_hit(points, faces, u, v, axes):
    """Smallest value along axes[2] where the line at (u, v) crosses the mesh."""
    a, b, c = (points[faces[:, i]][:, axes] for i in range(3))
    d = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (c[:, 0] - a[:, 0]) * (b[:, 1] - a[:, 1])
    keep = np.abs(d) > 1e-9
    a, b, c, d = a[keep], b[keep], c[keep], d[keep]
    s = ((u - a[:, 0]) * (c[:, 1] - a[:, 1]) - (c[:, 0] - a[:, 0]) * (v - a[:, 1])) / d
    t = ((b[:, 0] - a[:, 0]) * (v - a[:, 1]) - (u - a[:, 0]) * (b[:, 1] - a[:, 1])) / d
    inside = (s >= 0) & (t >= 0) & (s + t <= 1)
    value = a[:, 2] + s * (b[:, 2] - a[:, 2]) + t * (c[:, 2] - a[:, 2])
    return value[inside].min() if inside.any() else None


def sleeve(points, faces, wall, lowest):
    top_y = points[:, 1].max()
    best = None
    for side in (-1, 1):
        for inset in np.arange(.15, 1.6, .1):
            x = side * (points[:, 0].max() - inset)
            heights, front = [], []
            for y in np.arange(lowest + .1, top_y, STEP):
                z = first_hit(points, faces, x, y, [0, 1, 2])
                if z is None or z > wall + 1.0:
                    break
                heights.append(y)
                front.append(z)
            if len(heights) < 4:
                continue
            # Stop below eaves and cornices that stick out past the wall the sign is bolted to.
            face = float(np.median(front))
            ledge = next((i for i, z in enumerate(front) if i > 0 and z < face - .45), len(front))
            heights, front = heights[:ledge], [z for z in front[:ledge] if z > face - .45]
            if len(heights) < 3:
                continue
            # The plate stands one board thickness in from the corner.
            found = (x - side * .2, lowest, heights[-1] - .2, min(front))
            # Prefer the taller run, then the side whose solid corner is nearer the edge.
            if best is None or (found[2] > best[0][2] + 2.0) or (found[2] > best[0][2] - 2.0 and inset < best[1]):
                best = (found, inset)
            break
    return best and best[0]


def flat_roof(points, faces):
    half = points[:, 0].max() * .8
    top = points.copy()
    top[:, 1] *= -1
    front = points[:, 2].min()
    for z in np.arange(front + 1.4, front + 4.0, .4):
        rows = [[first_hit(top, faces, x, zz, [0, 2, 1]) for x in np.linspace(-half, half, 9)] for zz in (z, z + .8)]
        level = [-y for row in rows for y in row if y is not None]
        if len(level) == 18 and max(level) - min(level) < .35 and max(level) > 6:
            return max(level), z, half * 2
    return None


def main():
    for toml in sorted([*ROOT.glob('commercial/shop_0*.toml'), *ROOT.glob('commercial/office_0*.toml'),
                        ROOT / 'residential/residential_015.toml', ROOT / 'residential/residential_017.toml']):
        raw = toml.read_bytes().decode('utf-8')
        eol = '\r\n' if '\r\n' in raw else '\n'
        text = raw.replace('\r\n', '\n')
        text = re.sub(r'(# Projecting sign:|# Flat roof for a billboard:|sleeve_m|roof_sign_m).*\n', '', text).rstrip('\n') + '\n'
        points, faces = load(toml.with_suffix('.obj'))
        wall = float(re.search(r'front_wall_z_m = (\S+)', text)[1])
        board = re.search(r'sign_m = \[(.*)\]', text)
        lowest = LOWEST
        if board:
            _, y, _, _, height = map(float, board[1].split(','))
            lowest = max(lowest, y + height / 2 + FASCIA_CLEARANCE)
        mount = sleeve(points, faces, wall, lowest)
        if mount:
            text += '# Projecting sign: x, bottom, top, facade z (chore/measure_sign_mounts.py)\n'
            text += 'sleeve_m = [%.2f, %.2f, %.2f, %.2f]\n' % mount
        roof = flat_roof(points, faces)
        if roof:
            text += '# Flat roof for a billboard: y, z, usable width (chore/measure_sign_mounts.py)\n'
            text += 'roof_sign_m = [%.2f, %.2f, %.2f]\n' % roof
        toml.write_bytes(text.replace('\n', eol).encode('utf-8'))
        print(toml.stem, 'sleeve', mount and [round(float(v), 2) for v in mount], 'roof', roof and [round(float(v), 2) for v in roof])


if __name__ == '__main__':
    main()
