# Tripo で生成した建物

- 生成日: 2026-12-26〜27
- 生成: Tripo Studio（リポジトリ所有者のアカウント）。文章からの3D生成で、参考写真・既存モデルは入力していない。
- 対象: `App/assets/buildings/residential/{residential_001〜006, 011〜014, 007〜010, 015〜018, urban_house_001〜004}`、`App/assets/buildings/commercial/{shop_001〜016, office_001〜012, warehouse_001, factory_hall_001}` と、`App/assets/lod/buildings/` の対応する遠景モデル。
- 加工: `chore/import_tripo_building.py`（寸法合わせ、壁の平面化、階の増減、色の調整、画像の縮小）。
- 組み替え: 店舗・事務所と residential_015〜018 は、上の生成物だけを `chore/compose_buildings.py` で組み替えたもの。新しい生成や外部素材は使っていない。
- 利用条件は、生成したアカウントのプランに適用される Tripo の利用規約に従う。
- 名称・意匠は架空で、実在のブランドは含まない。
