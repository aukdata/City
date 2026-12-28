"""Draw every fictional shop sign, advertisement and parking plate into one texture.

Output: App/assets/buildings/commercial/sign_atlas.png, laid out for src/render/BuildingSignage.hpp.
Run with Python + Pillow. Fonts are rasterised locally, never bundled (Debian/Ubuntu packages:
fonts-noto-cjk fonts-noto-cjk-extra fonts-reggae fonts-rocknroll fonts-yusei-magic fonts-kouzan-mouhitsu).
All names are invented; do not add real companies or brands.
"""
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / 'App/assets/buildings/commercial/sign_atlas.png'
BLOCK_W, BLOCK_H, COLUMNS, ROWS = 512, 384, 8, 8

F = '/usr/share/fonts/'
FONTS = {
    'black': (F + 'opentype/noto/NotoSansCJK-Black.ttc', 0),
    'bold': (F + 'opentype/noto/NotoSansCJK-Bold.ttc', 0),
    'serif': (F + 'opentype/noto/NotoSerifCJK-Black.ttc', 0),
    'pop': (F + 'truetype/rocknroll/RocknRollOne-Regular.ttf', 0),
    'reggae': (F + 'truetype/reggae/ReggaeOne-Regular.ttf', 0),
    'hand': (F + 'truetype/yusei-magic/YuseiMagic-Regular.ttf', 0),
    'brush': (F + 'truetype/kouzan-mouhitsu/kouzan-mouhitsu-gyosho.ttf', 0),
}
RED, WHITE, BLACK = '#d5121e', '#fbfaf5', '#17171a'
NAVY, BLUE, SKY = '#12316f', '#0b57b7', '#2aa3dc'
GREEN, LEAF, YELLOW = '#0c7a3d', '#6db52c', '#ffd400'
ORANGE, PINK, WINE = '#ee7300', '#e4538f', '#6c1229'
WOOD, CREAM, GOLD = '#4a2d1a', '#f5ead0', '#e2b64a'
PURPLE, TEAL, GREY = '#5b2d86', '#0b8a8d', '#5c6067'

# kind, name, short name for square plates (lines), vertical text, tagline, flag text, font, ground, ink, accent
SHOPS = [
    ('food', '中華そば 麺屋たけ', '麺屋|たけ', 'らーめん', '自家製麺・ぎょうざ・替玉', 'らーめん', 'brush', RED, WHITE, YELLOW),
    ('food', '居酒屋 よりみち', '居酒屋|よりみち', '居酒屋よりみち', '焼鳥・刺身・宴会承ります', '生ビール', 'brush', WOOD, WHITE, RED),
    ('food', 'とんかつ 錦', 'とんかつ|錦', 'とんかつ', 'ロースかつ・ヒレかつ・お弁当', 'とんかつ', 'serif', CREAM, WOOD, RED),
    ('food', '回転寿司 海幸丸', '回転寿司|海幸丸', '回転寿司', '港直送 朝とれのネタ', '寿司', 'brush', BLUE, WHITE, RED),
    ('food', '炭火焼肉 牛和', '焼肉|牛和', '炭火焼肉', '食べ放題コースあります', '焼肉', 'brush', BLACK, WHITE, RED),
    ('food', 'カレーの店 マドラ', 'カレー|マドラ', 'カレーハウス', '本格スパイスカレーとナン', 'カレー', 'reggae', YELLOW, RED, GREEN),
    ('food', 'そば処 やぶ川', 'そば処|やぶ川', '手打そば', '手打そば・うどん・天ぷら', '手打そば', 'brush', CREAM, BLACK, WINE),
    ('food', '喫茶 ひなた', '喫茶|ひなた', '珈琲', 'モーニング 朝7時より', 'モーニング', 'serif', '#6b4423', CREAM, GOLD),
    ('food', 'お好み焼 まるてつ', 'お好み焼|まるてつ', 'お好み焼', 'お好み焼・焼そば・たこ焼', 'お好み焼', 'reggae', ORANGE, WHITE, BLACK),
    ('food', '牛丼・定食 どんぶり亭', '牛丼|定食', '牛丼定食', '24時間営業 お持ち帰りできます', '牛丼', 'black', ORANGE, WHITE, RED),
    ('food', 'パンの家 こむぎ', 'パンの家|こむぎ', '焼きたてパン', '毎朝お店で焼いています', '焼きたて', 'pop', CREAM, WOOD, ORANGE),
    ('food', '餃子酒場 福来', '餃子|福来', '餃子酒場', '餃子・紹興酒・一品料理', '餃子', 'reggae', YELLOW, BLACK, RED),
    ('leisure', 'カラオケ うたごえ館', 'カラオケ|うたごえ館', 'カラオケ', '昼から朝まで 全50室', 'カラオケ', 'black', PINK, WHITE, YELLOW),
    ('leisure', 'まんがネット 夜明け', 'まんが|ネット', 'まんがネット', '24時間 個室・シャワー完備', '24時間', 'black', YELLOW, BLACK, RED),
    ('leisure', 'スナック 花', 'スナック|花', 'スナック花', 'カラオケ・ボトルキープ', '営業中', 'serif', PURPLE, WHITE, PINK),
    ('retail', 'くすりの みどり堂', 'くすり|みどり堂', 'くすり', '調剤・化粧品・日用品', '処方せん', 'black', WHITE, GREEN, RED),
    ('retail', 'ドラッグ サンライフ', 'ドラッグ|サンライフ', '薬 化粧品', '医薬品・食品・ベビー用品', '特売日', 'black', RED, WHITE, YELLOW),
    ('retail', 'リサイクル まわる屋', '買取|まわる屋', '高価買取', '金・ブランド・家電 高価買取', '高価買取', 'black', '#e60012', YELLOW, WHITE),
    ('retail', 'ふとんの 西田', 'ふとん|西田', 'ふとん', '羽毛ふとん 打ち直し承ります', '大売出し', 'bold', WHITE, BLUE, RED),
    ('retail', 'メガネの ひとみ', 'メガネ|ひとみ', 'メガネ', '視力検査無料・コンタクト', '半額', 'black', BLUE, WHITE, YELLOW),
    ('retail', 'スーパー やおとく', 'やおとく', 'やおとく', '青果・鮮魚・精肉・惣菜', '大売出し', 'reggae', GREEN, WHITE, YELLOW),
    ('retail', 'サイクルショップ 風', '自転車|風', '自転車', '自転車販売・修理・パンク直し', '修理', 'bold', SKY, WHITE, YELLOW),
    ('retail', '酒のかわぐち', '酒|かわぐち', '酒かわぐち', '地酒・焼酎・ワイン・配達', '地酒', 'brush', '#1d3b2a', WHITE, GOLD),
    ('retail', 'フラワー すみれ', '花|すみれ', '花すみれ', '花束・鉢植え・お供え花', '花', 'pop', '#f7dfe8', '#8b1d55', LEAF),
    ('retail', '紳士服の タカミ', '紳士服|タカミ', '紳士服', 'スーツ・礼服・裾上げ即日', '閉店セール', 'black', NAVY, WHITE, RED),
    ('retail', '本と文具 ふみや', '本と文具|ふみや', '本文具', '雑誌・参考書・事務用品', '新刊', 'bold', WHITE, NAVY, ORANGE),
    ('medical', 'はなみずき歯科', 'はなみずき|歯科', '歯科', '一般・小児・矯正 土曜診療', '診療中', 'bold', WHITE, TEAL, PINK),
    ('medical', '内科・小児科 おおはた医院', 'おおはた|医院', '内科小児科', '内科・小児科・予防接種', '診療中', 'bold', WHITE, BLUE, LEAF),
    ('medical', 'みなみ整骨院', 'みなみ|整骨院', '整骨院', '各種保険取扱・交通事故', '受付中', 'black', GREEN, WHITE, YELLOW),
    ('medical', 'あおば眼科クリニック', 'あおば|眼科', '眼科', '眼科・コンタクト処方', '診療中', 'bold', '#e8f4fb', NAVY, SKY),
    ('medical', '動物病院 ぽっけ', '動物病院|ぽっけ', '動物病院', '犬・猫・小動物 トリミング', '受付中', 'pop', ORANGE, WHITE, CREAM),
    ('school', '進学塾 明朋', '進学塾|明朋', '進学塾明朋', '小学生・中学生・高校受験', '生徒募集', 'black', NAVY, WHITE, YELLOW),
    ('school', '個別指導 まなび舎', '個別指導|まなび舎', '個別指導', '無料体験授業 受付中', '無料体験', 'black', YELLOW, BLUE, RED),
    ('school', '英会話 ブリッジ', '英会話|ブリッジ', '英会話', 'こどもから大人まで', '入会無料', 'black', SKY, WHITE, YELLOW),
    ('service', '美容室 リエル', 'Hair|リエル', '美容室', 'カット・カラー・着付け', '予約優先', 'serif', BLACK, WHITE, GOLD),
    ('service', 'ヘアーサロン 髪切堂', '理容|髪切堂', '理容', '総合調髪・顔そり', '営業中', 'bold', WHITE, NAVY, RED),
    ('service', 'クリーニング 白鳩', 'クリーニング|白鳩', 'クリーニング', '朝お預かり 夕方お渡し', 'Yシャツ', 'black', '#f4f9ff', BLUE, SKY),
    ('service', '住まいの 青空不動産', '青空|不動産', '賃貸不動産', '賃貸・売買・管理・駐車場', '賃貸', 'black', GREEN, WHITE, YELLOW),
    ('service', 'お部屋さがし ルームナビ', 'ルーム|ナビ', 'お部屋さがし', '学生・単身・ファミリー', '賃貸', 'black', ORANGE, WHITE, BLUE),
    ('service', '旅行センター はるか', '旅行|はるか', '旅行', '国内・海外・団体旅行', '旅行', 'bold', BLUE, WHITE, ORANGE),
    ('service', '携帯ショップ つながる', '携帯|つながる', '携帯電話', '機種変更・修理・料金相談', '機種変更', 'black', '#c4122f', WHITE, WHITE),
    ('finance', 'やまなみ信用組合', 'やまなみ|信用組合', 'やまなみ信組', '駅前支店', '年金相談', 'serif', GREEN, WHITE, GOLD),
    ('finance', '東嶺銀行', '東嶺|銀行', '東嶺銀行', '本町支店 ATM 8:00-21:00', 'ATM', 'serif', NAVY, WHITE, RED),
    ('finance', '保険の相談窓口 あんしん', '保険相談|あんしん', '保険相談', '生命保険・火災保険 相談無料', '相談無料', 'bold', PINK, WHITE, YELLOW),
    ('office', '佐伯会計事務所', '佐伯|会計', '会計事務所', '税務・会計・相続', '相談', 'bold', WHITE, BLACK, GREY),
    ('office', '司法書士 森川事務所', '司法書士|森川', '司法書士', '登記・相続・債務整理', '相談', 'serif', WHITE, NAVY, GREY),
    ('office', '共栄システム株式会社', '共栄|システム', '共栄システム', '中部営業所', '求人', 'bold', WHITE, BLUE, SKY),
    ('office', '丸登建設 株式会社', '丸登|建設', '丸登建設', '土木・建築・設計', '求人', 'black', '#e9ecef', '#1b3f7a', ORANGE),
]

ADS = [
    ('東嶺銀行', 'くらしに、近くの安心を。', NAVY, WHITE, RED, 'serif'),
    ('ホテル みなと', '駅前すぐ 全室インターネット', '#0a4c86', WHITE, YELLOW, 'black'),
    ('青空不動産', '売りたい 貸したい ご相談を', GREEN, WHITE, YELLOW, 'black'),
    ('清酒 雪の峰', 'この土地の水、この土地の米。', '#f3efe3', BLACK, RED, 'brush'),
    ('ビジネス専門学校 明朋', '入学相談 随時受付', WHITE, BLUE, ORANGE, 'black'),
    ('味噌 山吹', '創業百年 蔵づくり', '#7a3015', CREAM, GOLD, 'brush'),
    ('カラオケ うたごえ館', '朝まで営業', PINK, WHITE, YELLOW, 'black'),
    ('おおはた総合医院', '人間ドック・健康診断', WHITE, TEAL, LEAF, 'bold'),
    ('結婚式場 花水樹', 'ブライダルフェア開催中', '#f6e6ea', WINE, GOLD, 'serif'),
    ('家具の まるもと', '国道沿い 駐車場200台', YELLOW, RED, BLACK, 'black'),
    ('丸登建設', '街をつくる 人をつくる', '#e9ecef', '#1b3f7a', ORANGE, 'black'),
    ('スーパー銭湯 ゆらら', '天然温泉 朝6時から深夜0時', '#17609c', WHITE, ORANGE, 'reggae'),
    ('屋上広告 募集中', '丸登ビル管理', WHITE, RED, GREY, 'black'),
    ('パチンコ 大当館', '本日開店', RED, YELLOW, WHITE, 'reggae'),
    ('メガネの ひとみ', '視力検査 無料', BLUE, WHITE, YELLOW, 'black'),
    ('さくら予備校', '現役合格をめざす', '#fdfdfd', '#c2185b', NAVY, 'black'),
]

# Square plates below the advertisements. The first ones are plain paint used for posts and board edges.
PAINTS = ['#8d9196', '#3b3e43', '#f0f0ec', '#c9ccce', '#6a4a30', '#b8bcc0', '#1f4d8c', '#a3221f']


def font(style, size):
    path, index = FONTS[style]
    return ImageFont.truetype(path, size, index=index)


def stroke(style, size):
    """The brush face is drawn for paper; signwriters lay it on much thicker."""
    return max(1, round(size * .035)) if style == 'brush' else 0


def contrast(a, b):
    def light(colour):
        r, g, b = (int(colour[i:i + 2], 16) / 255 for i in (1, 3, 5))
        return .2126 * r ** 2.2 + .7152 * g ** 2.2 + .0722 * b ** 2.2 + .05
    return max(light(a), light(b)) / min(light(a), light(b))


def fit(draw, box, text, style, ink, spacing=1.0, align='center'):
    """Draw one line as large as the box allows, optically centred."""
    x, y, w, h = box
    size = 200
    left, top, right, bottom = draw.textbbox((0, 0), text, font=font(style, size))
    size = max(6, int(size * min(w / (right - left), h / (bottom - top) * spacing)))
    face = font(style, size)
    left, top, right, bottom = draw.textbbox((0, 0), text, font=face)
    px = x + (w - (right - left)) / 2 - left if align == 'center' else x - left
    draw.text((px, y + (h - (bottom - top)) / 2 - top), text, font=face, fill=ink, stroke_width=stroke(style, size), stroke_fill=ink)


TURNED = {'ー': 90, '〜': 90, '-': 90}


def vertical(image, box, text, style, ink):
    """Vertical sign text. Long vowel marks are turned as they are on real signs."""
    x, y, w, h = box
    text = text.replace(' ', '・')
    pitch = h / len(text)
    size = int(min(w, pitch * 1.02))
    face = font(style, size)
    for index, char in enumerate(text):
        cell = Image.new('L', (size * 2, size * 2), 0)
        ImageDraw.Draw(cell).text((size, size), char, font=face, fill=255, anchor='mm', stroke_width=stroke(style, size))
        if char in TURNED:
            cell = cell.transpose(Image.Transpose.FLIP_LEFT_RIGHT).rotate(TURNED[char])
        bounds = cell.getbbox()
        if not bounds:
            continue
        small = char in 'ゃゅょっャュョッァィゥェォ'
        cx = x + w / 2 + (size * .12 if small else 0)
        cy = y + pitch * (index + .5) - (size * .10 if small else 0)
        glyph = cell.crop(bounds)
        image.paste(Image.new('RGB', glyph.size, ink),
                    (int(cx - glyph.width / 2), int(cy - glyph.height / 2)), glyph)


def cell(size, ground):
    image = Image.new('RGB', size, ground)
    return image, ImageDraw.Draw(image)


def shop_block(index, spec):
    kind, name, short, tall, tagline, flag, style, ground, ink, accent = spec
    block = Image.new('RGB', (BLOCK_W, BLOCK_H), ground)
    # Projecting sign 1:4.
    image, draw = cell((96, 384), ground)
    if index % 3 == 0:
        draw.rectangle((0, 0, 95, 70), fill=accent)
        mark = WHITE if contrast(accent, WHITE) > contrast(accent, BLACK) * .5 else BLACK
        fit(draw, (8, 12, 80, 46), short.split('|')[-1], style, mark)
        vertical(image, (12, 80, 72, 292), tall, style, ink)
    elif index % 3 == 1:
        draw.rectangle((0, 352, 95, 383), fill=accent)
        vertical(image, (12, 12, 72, 328), tall, style, ink)
    else:
        vertical(image, (12, 14, 72, 356), tall, style, ink)
    block.paste(image, (0, 0))
    # Fascia name 4:1.
    image, draw = cell((416, 104), ground)
    fit(draw, (12, 14, 392, 74), name, style, ink)
    block.paste(image, (96, 0))
    # Tagline 6.5:1.
    image, draw = cell((416, 64), ground)
    fit(draw, (10, 14, 396, 34), tagline, 'bold', accent if kind in ('food', 'leisure') and contrast(accent, ground) > 4 else ink)
    block.paste(image, (96, 104))
    # Square plate for tenant stacks and pole signs.
    image, draw = cell((216, 216), ground)
    lines = short.split('|')
    if len(lines) == 2:
        fit(draw, (14, 24, 188, 62), lines[0], style, ink)
        fit(draw, (14, 100, 188, 66), lines[1], style, ink)
        draw.rectangle((0, 186, 215, 215), fill=accent)
    else:
        fit(draw, (12, 50, 192, 96), lines[0], style, ink)
        draw.rectangle((0, 178, 215, 215), fill=accent)
    block.paste(image, (96, 168))
    # Flag 1:3.
    flag_ground, flag_ink = (ground, ink) if ground not in (WHITE, CREAM, BLACK) else (RED, WHITE)
    image, draw = cell((72, 216), flag_ground)
    vertical(image, (12, 14, 48, 188), flag, style if style != 'serif' else 'black', flag_ink)
    block.paste(image, (312, 168))
    # Pavement stand 2:3.
    image, draw = cell((128, 216), CREAM if ground != CREAM else WHITE)
    draw.rectangle((0, 0, 127, 56), fill=ground if ground not in (WHITE, CREAM) else ink)
    fit(draw, (10, 12, 108, 32), lines[-1], style, ink if ground not in (WHITE, CREAM) else WHITE)
    words = [w for w in tagline.replace(' ', '・').split('・') if w][:3]
    for row, word in enumerate(words):
        fit(draw, (12, 70 + row * 38, 104, 26), word, 'hand', BLACK)
    fit(draw, (14, 190, 100, 16), '営業中', 'bold', RED)
    block.paste(image, (384, 168))
    return block


def ad_block(index, spec):
    name, line, ground, ink, accent, style = spec
    block = Image.new('RGB', (BLOCK_W, BLOCK_H), '#8d9196')
    image, draw = cell((512, 256), ground)
    if index % 2:
        draw.rectangle((0, 186, 511, 255), fill=accent)
        fit(draw, (24, 34, 464, 122), name, style, ink)
        bright = accent in (YELLOW, WHITE, CREAM, GOLD, LEAF)
        fit(draw, (40, 202, 432, 38), line, 'bold', BLACK if bright else WHITE)
    else:
        draw.rectangle((0, 0, 26, 255), fill=accent)
        fit(draw, (48, 40, 440, 110), name, style, ink)
        fit(draw, (48, 178, 440, 40), line, 'bold', ink)
    block.paste(image, (0, 0))
    for slot in range(4):
        block.paste(plate(index * 4 + slot), (slot * 128, 256))
    return block


def plate(number):
    if number < len(PAINTS):
        return Image.new('RGB', (128, 128), PAINTS[number])
    kind = number - len(PAINTS)
    if kind in (0, 1, 2):
        ground, ink = ((YELLOW, BLACK), (BLUE, WHITE), (GREEN, WHITE))[kind]
        image, draw = cell((128, 128), ground)
        fit(draw, (24, 8, 80, 66), 'P', 'black', ink)
        fit(draw, (8, 84, 112, 14), ('60分 200円', '30分 100円', '24時間 800円')[kind], 'black', ink)
        fit(draw, (8, 106, 112, 13), ('最大料金 700円', '夜間最大 400円', '入庫後 当日限り')[kind], 'black', ink)
    elif kind == 3:
        image, draw = cell((128, 128), WHITE)
        fit(draw, (10, 16, 108, 28), '月極', 'black', BLUE)
        fit(draw, (8, 54, 112, 28), '駐車場', 'black', RED)
        fit(draw, (10, 98, 108, 14), '空きあり 青空不動産', 'bold', BLACK)
    elif kind == 4:
        image, draw = cell((128, 128), WHITE)
        fit(draw, (8, 18, 112, 30), 'テナント', 'black', RED)
        fit(draw, (8, 58, 112, 34), '募集中', 'black', RED)
        fit(draw, (10, 104, 108, 12), '青空不動産', 'bold', BLACK)
    elif kind == 5:
        image, draw = cell((128, 128), BLUE)
        fit(draw, (24, 8, 80, 74), 'P', 'black', WHITE)
        fit(draw, (8, 94, 112, 22), 'お客様駐車場', 'black', WHITE)
    else:
        image = Image.new('RGB', (128, 128), PAINTS[kind % len(PAINTS)])
    return image


def main():
    atlas = Image.new('RGB', (BLOCK_W * COLUMNS, BLOCK_H * ROWS), '#8d9196')
    assert len(SHOPS) == 48 and len(ADS) == 16
    for index, spec in enumerate(SHOPS):
        atlas.paste(shop_block(index, spec), (index % COLUMNS * BLOCK_W, index // COLUMNS * BLOCK_H))
    for index, spec in enumerate(ADS):
        slot = len(SHOPS) + index
        atlas.paste(ad_block(index, spec), (slot % COLUMNS * BLOCK_W, slot // COLUMNS * BLOCK_H))
    atlas.save(OUTPUT)
    print(OUTPUT, atlas.size, OUTPUT.stat().st_size)


if __name__ == '__main__':
    main()
