# 建物モデル

現在の街並みの大半は、次の「Tripo製モデル」が受け持つ。工場（factory）、公共施設（public）、駐車場、コンビニ、給油所、田舎の家、大型施設は、その下の「リアル調の街並みモデル」のまま使う。

## Tripo製モデル（2026-12-27）

「建物のモデルがチープ」という指摘に対応し、住宅・店舗・事務所を Tripo で生成したモデルに置き換えた。テクスチャのない箱で描いていた狭小住宅・倉庫・工場棟も、同じくモデルにした。同じ形が並ばないよう、店舗16種・事務所12種・マンション8種は、元の模型を組み替えて作り分ける。

| ファイル | 建物 | 描く種別 |
|---|---|---|
| residential_001〜004, 011〜014 | 2階建て・平屋の戸建て8種 | Detached |
| residential_005, 006 | 2階建てアパート | LowApartment |
| residential_007, 008, 015, 016 | 5〜8階のマンション | MidApartment |
| residential_009, 010, 017, 018 | 11〜16階のマンション | HighApartment |
| urban_house_001〜004 | 間口約5.6mの2〜3階建て | UrbanHousePair（1敷地に2戸） |
| shop_001〜008 / 009〜016 | 敷地幅の店舗ビル / 間口約6mの店舗 | Shop |
| office_001〜006 / 007〜012 | 敷地幅の事務所ビル / 間口約6mのビル | Office |
| warehouse_001, factory_hall_001 | 物流倉庫、工場棟 | IndustrialWarehouse, FactoryHall |

- 取り込みは `chore/import_tripo_building.py`（Blender 4.5）。OBJ（ZIP）で書き出した Tripo モデルを、実寸・正面-Z・地表Y=0へそろえる。波打った壁と角を平面に直し、階の輪切りを増減して階数違いを作り、色違いも作る。
- 描画では `buildingModelYaw` が半回転を加える。Siv3D の OBJ 読み込みは Z を反転するため、これがないと正面が道路と反対を向く。模型の左右（`sign_m` の x）も OBJ と逆になる。
- 階数違いは `--shared-texture` で画像を共有する。
- TOML の `own_entrance = true` は、模型に玄関があるという印。汎用の扉・店名板・階段を重ねない。
- TOML の `sign_m` は、模型の無地の看板の位置 [中心 x, y, z, 幅, 高さ]。ゲームが `sign_atlas.png` の店名を重ねる。
- TOML の `sleeve_m`（袖看板を付ける角 [x, 下端, 上端, 壁面 z]）と `roof_sign_m`（屋上広告を置ける平らな屋根 [高さ, z, 幅]）は `chore/measure_sign_mounts.py` が模型から測る。模型を作り直したら、もう一度実行する。
- 店舗・事務所と residential_015〜018 は `chore/compose_buildings.py`（Blender 4.5）が作る。元の模型を1階・基準階・屋上に切り、階数・屋上・1階の用途を組み替え、左右反転や中央を抜いた細い棟、2軒長屋にする。shop_011 だけは元の模型のまま。
- 組み替えた模型は `downtown_atlas_diffuse.png` 1枚を共有する。種類が増えても画像と遠景の描画回数は増えない。
- 店舗・事務所・マンションの外壁と日よけの色は、設置位置で決まる32通りをシェーダー（`buildingVariant`）が塗る。
- 遠景用は `App/assets/lod/`。`build_model_lods.py` に対象パスを渡して中距離用（lod1）を作り、続けて `chore/build_far_facades.py` で最遠景用（lod2）を作る。lod2 は全建物を100〜300面の閉じた外形にし、五面の絵を `far_facades_diffuse.png` 1枚にまとめる。
- 高層オフィス（office_tower）の窓は `chore/repaint_tower_glass.py` が1枚ずつ塗り直した。
- 箱を重ねて作った建物（高層オフィス、市役所、病院、学校、商業施設、コンビニ、給油所、公共施設、工場、農家）は、部材に押し付けられて見えない面を `python chore/remove_hidden_faces.py` で除く。残すと遠目に窓の裏が黒い破線になって透ける。敷地の板張りの絵も同じスクリプトが舗装に描き直す。近景か `build_model_lods.py` のLODを作り直したら、もう一度実行する。
- 名称・看板は架空。実在のブランドは使っていない。

## リアル調の街並みモデル（2026-09-11）

ユーザーの「もっとリアル調で、もっといろいろなモデルを追加して」に対応した第2弾。17種類を新規追加し、第1弾の7種類も実写素材・面取り・局所陰影で改良する。ゲーム内の建物ライブラリは計36種類になる。

## 追加した17種類

| 種別 | ファイル | 内容 |
|---|---|---|
| 戸建て | residential_011 | 2階建ての瓦屋根住宅。屋根の列、庇、雨樋、外構、植栽 |
| 戸建て | residential_012 | 太陽光パネル付き現代住宅。バルコニー、室外機、物干し金具 |
| 戸建て | residential_013 | 木外壁の平屋。切妻屋根、勝手口、窓庇 |
| 戸建て | residential_014 | 市街地のコンパクトな2階建て。レンガ外壁、腰壁バルコニー |
| 低層住宅 | residential_015 | 外階段・共用廊下付き2階建てアパート |
| 低層住宅 | residential_016 | レンガ外壁の3階建て共同住宅 |
| 中層住宅 | residential_017 | 6階建てマンション。各戸バルコニー、間仕切り、共用廊下 |
| 高層住宅 | residential_018 | 12階建て住宅。設備コア、各戸設備、屋上設備 |
| オフィス | office_003 | レンガ外壁の4階建て業務ビル。四面の窓と屋上機械室 |
| オフィス | office_004 | ガラスの連続窓がある4階建てオフィス |
| 店舗 | shop_004 | ラーメン店。暖簾、提灯、木外壁、排気管 |
| 店舗 | shop_005 | ベーカリー。陳列台、パン、庇 |
| 店舗 | shop_006 | 小型スーパー。入口設備、買物カート |
| 工場 | factory_003 | 鋸屋根の工場。高窓、シャッター、採光屋根 |
| 工場 | factory_004 | 整備工場。タンク2基、配管、切妻屋根 |
| 公共施設 | public_003 | 交番。案内板、表示灯、アンテナ |
| 公共施設 | public_004 | 地域の図書室。窓、入口庇、ベンチ |

第1弾の `shop_001/002/003`、`factory_001/002`、`public_001/002` は同じファイル名で素材を更新する。既存の住宅001〜010・office001〜002も選択候補として残す。

## リアル調への変更

- Poly Havenの漆喰・木材・レンガの実写拡散色素材を追加。既存のコンクリート素材も再利用する。漆喰は塗装色を混ぜて汚れの強さを抑える。
- 壁・屋根のUVを建物全体へ引き伸ばさず、メートル単位で反復する。漆喰は0.65m、レンガ等は2mを基準にする。
- 窓枠、庇、バルコニー、外階段、薄い手すり、配管、雨樋、屋根材、室外機、物干し金具をメッシュで構成する。
- 低層モデルの角に12mmの面取りを施す。中高層住宅には一律の面取りを適用せず、幾何量を抑える。
- Blender/Cyclesで拡散色と0.48m範囲の局所AO（接合部の陰影）を焼き込む。直接光や特定時刻の影は焼き込まない。
- 完成モデルは各1マテリアル、1枚の焼き込み画像。通常は1024×1024、中高層住宅とオフィスは2048×2048。Siv3D既存のOBJ描画経路で表示できる。
- 不透明のガラス表現を使用する。室内、透明ガラス、独立した粗さ・法線マップのゲーム側対応は追加していない。

## 配置・ゲーム側

OBJはY上・正面-Z・メートル単位・地表Y=0。BlenderではZ上・正面+Y。モデル本体、庇、設備、外階段を含めて1区画内に収め、既存の用途別幅制限を適用する。

戸建ての描画高さ上限を4mから8.5mに変更し、2階建てが不自然に縮まらないようにした。人口や用途地域などのシミュレーション値は変更しない。

選択候補数は戸建て8、低層住宅4、中層住宅3、高層住宅3、店舗6、オフィス4、工場4、公共施設4。セーブ形式・種類IDは変更せず、既存セーブの見た目にも反映する。候補数変更により、同じセルで選ばれる見た目が以前と変わる場合がある。

診療所・消防団・交番・図書室などは既存の公共施設カテゴリの外観違いであり、医療・消防・警察等の個別シミュレーション機能は追加しない。

## 制作データと再生成

```powershell
# 外部ダウンロードが必要な初回のみ。著者・URL・ハッシュを同時記録。
python scripts/download_realistic_materials.py
# モデル構築ソースJSON、元マテリアル画像を生成。
python scripts/build_realistic_town.py
# Blenderで仕上げ、UV展開、焼き込み、ゲーム用OBJ書き出し、前後レンダー。
& 'D:/Program Files/Blender Foundation/Blender 4.5/blender.exe' --background --python scripts/finish_realistic_town_blender.py
# 書き出されたOBJ/MTL/画像の検証と一覧画像。
python scripts/verify_realistic_town.py
```

Python 3、NumPy、Pillow、Blender 4.5を使用。旧 `generate_detailed_buildings.py` とPowerShellの簡易モデル生成スクリプトは第1弾以前の原型用なので、このパックを再生成する場合は上の手順を使用する。

編集用 `artifacts/realistic_town/realistic_town.blend` は全24モデル、焼き込み画像、撮影用照明・カメラを内蔵する。ギャラリーの配置はオブジェクト移動として保存され、メッシュは原点基準。ゲームへ再書き出す際はギャラリー配置を外し、Y上・正面-Zで書き出す。

`realistic_manifest.json` にゲーム用のパス、寸法、三角形数、テクスチャサイズを記録。`artifacts/realistic_town/contact_front.jpg` / `contact_back.jpg` はモデル単体のBlenderプレビューであり、実ゲーム画面ではない。

素材の出所・ライセンスは [REALISTIC_TOWN_ASSETS.md](../licenses/REALISTIC_TOWN_ASSETS.md) を参照。

## 2026-09-12: 旧モデルの詳細化

residential_001〜010 と office_001〜002 を、このパックの住宅・集合住宅・事務所の寸法バリエーションへ更新。元モデルのUV、ベイク済みPNG、素材の権利表記を引き継ぐ。新規の外部素材は使っていない。生成元とスケールは `scripts/refine_legacy_buildings.py` に記録し、元データは `artifacts/city_realism/legacy_asset_baseline/` に保存。

## 2026-09-28: 経年表現と焼き込み解像度

すべての焼き込みモデル（建物・駅・車両・鉄道・工事車両）を `finish_realistic_town_blender.py` / `finish_construction_models_blender.py` で焼き直した。

- 焼き込みUVを `smart_project` 後に詰め直す。UV使用率は約6%から約60%になり、同じ画像サイズで実質の解像度が約3倍になる。形状・三角形数・画像サイズは変えていない。
- 建物の拡散色に経年表現を焼き込む。外壁の大きな色むら、縦の雨だれ、壁の足元の泥はね、陸屋根と屋根材の染み、角の摩耗、2.2m範囲の広域AO。窓ガラスは空と周囲の映り込み、カーテン・ブラインド・暗い室内を窓ごとに変える。車両・鉄道は汚さない。
- 建物のMTLは `Ks 0.04` / `Ns 12`。以前の `Ks 0.5` は壁全体にプラスチックのような光沢を出していた。車両・鉄道は光沢を残す。
- 既存の `*.toml` は上書きしない（`front_wall_z_m` などの計測値を保持）。
- Cycles が GPU を見つけた場合は GPU で焼く。
- 地図アトラスのままだった市街地ビル（office_005/006、shop_007〜010）と大型施設（office_tower、city_hall、shopping_mall、hospital、school）も同じ工程で焼く。元データは `python scripts/build_downtown_bake_sources.py` で `artifacts/downtown_streets` / `artifacts/downtown_facilities` に書き出し、`-- --work downtown_streets` / `-- --work downtown_facilities` で仕上げる。距離LODは `build_model_lods.py` に対象パスを渡して作り直す。

レンダラーは拡散色テクスチャ1枚とPhong光沢だけに対応しており、法線マップ、PBRの粗さ、反射プローブ、室内の視差表現はない。このため写真と見分けがつかない質感にはならない。上の焼き込みはその制約の範囲での改善である。
