# 看板・道路標識を現実に合わせる（2026-12-28）

## 現実との違いと、直した内容

| 対象 | 直す前 | 現実の基準 | 直した後 |
|---|---|---|---|
| 袖看板 | なし | 歩道上は下端 2.5〜3m 以上、出幅 1〜1.2m 以内（稲沢市・所沢市の許可基準） | 模型ごとに壁の位置を測り、下端 3m 以上・出幅 1.2m 以内で取り付け。テナントビルは階ごとの名札 |
| 屋上広告 | なし | 高さは建物の 2/3 以下（稲沢市） | 一部の陸屋根のビルに骨組み付きで設置 |
| 店名 | 6種類 | 業種ごとに名前・色・書体が違う | 架空の48店と広告16種（`scripts/build_sign_atlas.py` で生成） |
| ポール看板・のぼり旗 | 文字のない色板。ビル街にも立つ | 駐車場のある郊外店のもの | 店名入り。まわりに店が少ない所だけ |
| 小型標識 | 「市町村界」「通りの名称」の見出し、下端約1.8m、路肩や側溝の中に立つ | 見出しはない。歩道のある道は 2.5m | 標識令 101・119-A などの図柄、下端 1.8m／2.5m、縁石・側溝の外 |
| 速度標識 | 生活道路でも区間ごと | 生活道路では入口など一部 | 30km/h 以下の細い道は4本に1本 |
| 標識の色 | 濃い青が水色に見える | 青・緑は濃い色 | sRGB の板面へ描く時に色を線形へ戻す |
| 青い案内標識の行き先 | どの方向にも同じ町の名前。全体で53枚 | 枝ごとに違う地名。幹線の交差点ごと | 幹線網の最短経路で枝ごとに地名を選ぶ（`GuideSign::DestinationRouter`）。全体で414枚 |
| 案内標識の張り出し | 腕が道路と反対側へ伸び、板の下端は約4.3m | 車道の上へ張り出し、下端 5.0m が標準 | 腕を車道側へ。下端 5.0m |
| 左右の地名の位置 | 矢印の外側 | 矢印の上（標識令 108の2-A） | 矢印の上 |
| 高速の出口標識 | 出口番号が上、行き先が下 | 110-A・112-A は行き先が上、番号と「出口 EXIT」が下。113-A は矢印と「出口 EXIT」の下に番号と IC 名 | 標識令の配置 |
| 高速の規制標識 | 本線の継ぎ目や合流に進入禁止・一方通行 | 一般道から逆向きに入り得る所だけ | 自動配置の条件に加えた |

出典: [道路標識設置基準](https://www.mlit.go.jp/road/sign/kijyun/pdf/20150416hyoushikisetti.pdf)、[標識令](https://www.city.otaru.lg.jp/docs/2020120800500/file_contents/hyousiki_kukaku-meirei.pdf)、[稲沢市の許可基準](https://www.city.inazawa.aichi.jp/cmsfiles/contents/0000000/925/kyokakijun.pdf)、[所沢市の突出広告の基準](https://www.city.tokorozawa.saitama.jp/kurashi/jutaku/keikan/okugaikoukokubutu/okugaikoukoku_200904kijun.files/tsukidasi2016.pdf)。

## 確認の仕方

- `StreetDetail.BuildingSigns`：下端・出幅・屋上広告の高さ・面の向き。`StreetDetail.BuildingSignsVisualReview`：見た目。
- `Expressway.CrossesMapWithInterchange`：出口標識の上下、本線に不要な規制標識がないこと。
- `RoadIntegrity.GuideSignsAvoidJunctions`：交差点から30m以上、同じ地名を2つの枝に書かないこと。
- ゲーム内の `dump_edges_near` は、近くの案内標識の位置・向き・文字も出す（`[GuideSignNear]`）。
