#!/usr/bin/env python3
"""標識令別表第六（110、204）の寸法例から進行方向別の矢印を生成する。

座標は m 単位で +X が前方、+Y が運転者の右。図の輪郭画素には依存しない。
出典図は reference/38_道路標示_規制標示_110-111.png と 44_道路標示_指示標示_205-206.png。
"""
from math import cos, pi, sin
from pathlib import Path

OUT = Path(__file__).resolve().parents[1] / "App" / "assets" / "road_markings"
FRONT, TAIL = 2.5, -2.5
SHAFT = 0.15 / 2
HEAD = 0.45 / 2
TURN_HALF = 2.2 / 2


def bend(center, outside, split):
    """横向きの矢じりに入る軸の角を四分楕円で丸める。丸みは図を参考にした近似。"""
    side = SHAFT if outside and not split else -SHAFT
    radius = 0.30 if outside else 0.15
    end = center + (0.30 if outside else -0.30)
    if outside and split:
        radius = -radius
    return [(end - radius + radius * sin(i * pi / 12),
             -0.30 + (0.30 + side) * cos(i * pi / 12)) for i in range(7)]


def arrow(straight, turn):
    """直進の先端は軸上、左折の先端は横向きの矢じりの底辺中央に置く。"""
    vertices = [(TAIL, SHAFT), (TAIL, -SHAFT)]
    if turn:
        center = TAIL + 0.30 + TURN_HALF if straight else FRONT - TURN_HALF
        vertices += bend(center, False, straight)
        vertices += [(center - TURN_HALF, -0.30), (center, -0.60),
                     (center + TURN_HALF, -0.30)]
        vertices += bend(center, True, straight)[::-1]
    if straight:
        base = FRONT - (2.2 if turn else 2.5)
        vertices += [(base, -SHAFT), (base, -HEAD), (FRONT, 0),
                     (base, HEAD), (base, SHAFT)]
    return vertices


def shoelace_2x(verts):
    s = 0.0
    n = len(verts)
    for i in range(n):
        x0, y0 = verts[i]
        x1, y1 = verts[(i + 1) % n]
        s += x0 * y1 - x1 * y0
    return s


def mirror_y(verts):
    """y 反転 + 順序反転で CCW 保持"""
    return [(x, -y if y else 0) for x, y in reversed(verts)]


def write_toml(id_str: str, verts, filename=None):
    sl = shoelace_2x(verts)
    assert sl > 0, f"{id_str}: shoelace <= 0 (CW). sl={sl}"
    fn = filename or f"{id_str.lower()}.toml"
    path = OUT / fn
    lines = [f'id = "{id_str}"', "verts = ["]
    for x, y in verts:
        lines.append(f"    [{x:.4f}, {y:.4f}],")
    lines.append("]")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"wrote {path} (verts={len(verts)}, area={sl*0.5:.4f})")


def main():
    OUT.mkdir(parents=True, exist_ok=True)

    v_straight = arrow(True, False)
    v_left = arrow(False, True)
    v_straight_left = arrow(True, True)

    write_toml("Straight",       v_straight)
    write_toml("Left",           v_left)
    write_toml("Right",          mirror_y(v_left))
    write_toml("StraightLeft",   v_straight_left)
    write_toml("StraightRight",  mirror_y(v_straight_left))


if __name__ == "__main__":
    main()
