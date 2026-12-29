"""Build lower office towers for regional cities from the two tall ones.

    python chore/build_tower_variants.py

Keep the entrances and the two existing material atlases. Variants 3 and 6 retain
the ribbon windows. The other four have new upper floors above a common podium.
Use --geometry-only to rebuild the models without repainting any textures.
"""
import json
import sys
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


# The podium and its road entrance are shared. Beyond the podium keep the site,
# total height and approximate rentable area, but vary the plan, core and crown.
# Values refer to a section of each existing UV atlas, never to a new texture.
SURFACES = {
    'stone': {'wall': (.009, .04, .097, .36), 'rim': (.016, .43, .096, .52),
              'metal': (.435, .70, .49, .76), 'dark': (.56, .92, .60, .97),
              'roof': (.34, .70, .40, .77)},
    'panel': {'wall': (.101, .04, .164, .47), 'rim': (.403, .53, .47, .60),
              'metal': (.66, .39, .716, .43), 'dark': (.196, .53, .31, .63),
              'roof': (.66, .30, .714, .36)},
}


class TowerMesh:
    """Indexed OBJ. All three distances use the same physical storey lines."""

    def __init__(self, surface, source, lines, points, faces):
        self.positions, self.texels, self.normals, self.faces = {}, {}, {}, []
        self.materials = SURFACES[surface]
        original = {k: [tuple(map(float, line.split()[1:])) for line in lines if line.startswith(k + ' ')]
                    for k in ('vt', 'vn')}
        for face in faces:
            if max(points[i, 1] for i, _, _ in face) <= 9.08:
                self.faces.append([self.corner(points[i], original['vt'][j], original['vn'][k]) for i, j, k in face])

        # Select full window strips from the detailed baked source, even for
        # the two simplified meshes. Some strips in the atlas are rotated.
        _, vertices, uv, triangles = read(source)
        self.windows = []
        for face in triangles:
            p = vertices[[c[0] for c in face]]
            if p[:, 2].max() > -9.02 or p[:, 1].min() < 9.9 or np.ptp(p[:, 0]) < 18 or np.ptp(p[:, 1]) < 1.7:
                continue
            low, high = uv[[c[1] for c in face]].min(axis=0), uv[[c[1] for c in face]].max(axis=0)
            if high[0]-low[0] > .07 and .006 < high[1]-low[1] < .01:
                self.windows.append((*low, *high))

    def corner(self, pos, uv, normal):
        return '/'.join(str(table.setdefault(tuple(value), len(table)+1))
                        for table, value in ((self.positions, pos), (self.texels, uv), (self.normals, normal)))

    def save(self, stem, target, surface):
        lines = [f'mtllib {target.stem}.mtl', f'o {stem}']
        for key, values in [('v', self.positions), ('vt', self.texels), ('vn', self.normals)]:
            lines.extend(key + ' ' + ' '.join(f'{v:.6f}' for v in value) for value in values)
        lines.append(f'usemtl office_tower_{surface}')
        lines.extend('f ' + ' '.join(face) for face in self.faces)
        target.write_text('\n'.join(lines) + '\n', encoding='utf-8')

    def quad(self, points, normal, finish):
        u, v, s, t = self.materials[finish] if isinstance(finish, str) else finish
        corners = [self.corner(p, uv, normal) for p, uv in zip(points, [(u,t),(s,t),(s,v),(u,v)])]
        self.faces.extend([corners[:3], [corners[0], corners[2], corners[3]]])

    def box(self, x, z, w, d, bottom, top, finish, cap=None):
        a, b, c, e = x-w/2, x+w/2, z-d/2, z+d/2
        low = [(a,bottom,c), (a,bottom,e), (b,bottom,e), (b,bottom,c)]
        high = [(px,top,pz) for px, _, pz in low]
        self.quad(high, (0,1,0), cap or finish)
        self.quad(low[::-1], (0,-1,0), finish)
        for i, normal in enumerate([(-1,0,0),(0,0,1),(1,0,0),(0,0,-1)]):
            j = (i+1) % 4
            self.quad([low[i],low[j],high[j],high[i]], normal, finish)

    def section(self, x, z, width, depth, base, height, floors, style, lod):
        # A continuous wall sits behind the glazing. The deep piers on the
        # skyline survive at all distances, only the narrow frames disappear.
        pitch = (height-base)/floors
        self.box(x,z,width,depth,base,height,'roof' if style==4 else 'wall','roof')
        self.box(x,z,width+.43,depth+.43,height-.33,height+.04,'rim','roof')
        for side, (nx,nz) in enumerate([(-1,0),(0,1),(1,0),(0,-1)]):
            span, reach = (width,depth/2) if nz else (depth,width/2)
            cx, cz = x+nx*reach, z+nz*reach
            def rib(t, w, d, lo, hi, material):
                self.box(cx+nz*t+nx*d*.38,cz-nx*t+nz*d*.38,
                         w if nz else d,d if nz else w,lo,hi,material)
            for floor in range(floors):
                lo = base+pitch*(floor+.19)
                hi = base+pitch*(floor+(.91 if style in (4,7) else .77))
                a, b = (span-.75)/2, .055
                p = [(cx+nz*t+nx*b,y,cz-nx*t+nz*b) for t,y in [(-a,lo),(a,lo),(a,hi),(-a,hi)]]
                self.quad(p,(nx,0,nz),self.windows[(floor*7+side*11) % len(self.windows)])
                if style==8 or (style==5 and lod==0):
                    rib(0, span+.11, .40 if style==8 else .2, lo-.14,lo+.035, 'metal')
            count = max(3,round(span/(2.6 if style==4 else 3.8)))
            for j in range(count+1):
                t = (j/count-.5)*(span-.44)
                if style in (4,7):
                    rib(t,.36 if style==7 else .20,.66,base,height-.04,'rim')
                elif j in (0, count):
                    rib(t,.46,.26,base,height-.04,'wall')
                elif lod==0:
                    rib(t,.12,.19,base,height-.28,'metal')
                if lod==0 and j<count:
                    rib(t+(span-.44)/count*.5, .065,.12,base,height-.31,'dark')


def skyline(stem, lines, points, faces, target):
    surface, _, sx, sz = VARIANTS[stem]
    source = FOLDER / (PAINTS[surface][0]+'.obj')
    mesh = TowerMesh(surface, source, lines, points, faces)
    style = int(stem[-3:])
    lod = 2 if '.lod2.' in target.name else 1 if '.lod1.' in target.name else 0
    total = round(points[:,1].max(), 1)
    roof = total-5.2
    base, z = 9.01, -17.9 + 18.9*sz
    floors = round((roof-base)/STOREY)
    w, d = 22*sx, 20*sz
    if style == 4:
        # A glazed slab with a bright stair and lift core on the blind end.
        mesh.section(-1,z,w-1.2,d+.4,base,roof,floors,style,lod)
        mesh.box(w/2-1.05,z+1,3.45,d*.55,base,total-.18,'rim','metal')
        mesh.box(w/2-1.05,z+1,3.65,d*.55+.2,total-.18,total,'metal')
        x = -2
    elif style == 5:
        # Terraces step away from the street, the service wall stays plumb.
        w, d = w+2.6, d+1.9
        for i, n in enumerate([floors-4,2,2]):
            top = roof-(4-2*i)*STOREY
            mesh.section(0,z,w,d,base,top,n,style,lod)
            base = top
            if i < 2:
                w, d, z = w-2.8, d-2.5, z+1.25
        x = 0
    elif style == 7:
        # The narrow corner tower has a lower wing and a taller lantern.
        lower = roof-3*STOREY
        mesh.section(0,z,w+.75,d+1.6,base,lower,floors-3,style,lod)
        x, z, w, d = -1.45,z+1.6,w-2.4,d-3.2
        mesh.section(x,z,w,d,lower,roof,3,style,lod)
    else:
        # A wide shallow site accommodates two offset wings.
        split = w*.11
        mesh.section(-w*.25+split*.5,z-1,w*.5+split,d,base,roof,floors,style,lod)
        mesh.section(w*.25+split*.5,z+.9,w*.5-split,d,base,roof-2*STOREY,floors-2,style,lod)
        x, z, w = -w*.25+split*.5,z-1,w*.5+split

    # Penthouse, cooling units, roof screen and service masts. Keep the
    # highest point exactly on the economic and placement model's envelope.
    top = total-1.95
    mesh.box(x,z+.17*d,w*.53,d*.37,roof,top,'wall','metal')
    mesh.box(x,z+.17*d,w*.53+.16,d*.37+.16,top,top+.15,'rim','roof')
    mesh.box(x-.17*w,z+.22*d,.17,.17,top+.14,total,'metal')
    for i in (-1,0,1):
        cx, cz = x+i*1.98,z-d*.22
        mesh.box(cx,cz,1.65,2.34,roof,roof+1.48,'metal','rim')
        if lod==0:
            for dz in (-.48,.48):
                mesh.box(cx,cz+dz,.83,.78,roof+1.47,roof+1.54,'roof')
    if lod<2:
        for i in range(5):
            mesh.box(x,z-.02*d,w*.46,.12,roof+.4+.34*i,roof+.56+.34*i,'dark')
    mesh.save(stem, target, surface)
    return len(mesh.faces), total


def build(stem, source, target, texture):
    name, storeys, width, depth = VARIANTS[stem]
    lines, points, _, faces = read(source)
    removed = storeys * STOREY
    front = points[:, 2].min()
    height = points[:, 1]
    points[:, 1] = np.where(height <= CUT, height, np.where(height >= CUT + removed, height - removed, CUT))
    points[:, 0] *= width
    points[:, 2] = front + (points[:, 2] - front) * depth
    target.with_suffix('.mtl').write_text(
        f'newmtl office_tower_{name}\nNs 40.000000\nKa 1.000000 1.000000 1.000000\nKs 0.100000 0.100000 0.100000\n'
        f'Ke 0.000000 0.000000 0.000000\nNi 1.500000\nd 1.000000\nillum 2\nmap_Kd {texture}\n', encoding='utf-8')
    if stem[-3:] in ('004', '005', '007', '008'):
        return skyline(stem, lines, points, faces, target)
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
    return kept, points[:, 1].max()


def main():
    if '--geometry-only' not in sys.argv:
        for name in PAINTS:
            paint(name)
    manifest = ASSETS / 'lod/manifest.json'
    records = [r for r in json.loads(manifest.read_text(encoding='utf-8')) if Path(r['source']).stem not in VARIANTS]
    for stem, (name, *_) in VARIANTS.items():
        source, picture = PAINTS[name][0], f'office_tower_{name}_diffuse.png'
        triangles, height = build(stem, FOLDER / f'{source}.obj', FOLDER / f'{stem}.obj', picture)
        (FOLDER / f'{stem}.toml').write_text((FOLDER / f'{source}.toml').read_text(encoding='utf-8'), encoding='utf-8')
        # The distant models share a lighter podium and omit narrow frames.
        levels = []
        for level in (1, 2):
            path = LODS / f'{stem}.lod{level}.obj'
            count, _ = build(stem, LODS / f'{source}.lod1.obj', path, f'../../../buildings/commercial/{picture}')
            levels.append({'level': level, 'path': path.relative_to(ASSETS).as_posix(), 'triangles': count})
        records.append({'source': f'buildings/commercial/{stem}.obj', 'sourceTriangles': triangles, 'levels': levels})
        print(stem, 'height', round(height, 1), 'triangles', triangles, levels[0]['triangles'])
    manifest.write_text(json.dumps(records, indent=2) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
