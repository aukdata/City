# 路面表示を実在道路の計測値に合わせる（2026-12-26）

## 変更
- 横断歩道・停止線の位置は `RoadMarkingGenerator::approachAt` が一括で決め、描画・車の停止位置（`SimGraph::Edge::stopLineA/B`）・歩行者の横断位置が同じ値を使う。
- 停止線（信号・一時停止・横断歩道のある端）と、2 車線以上の流入路の進行方向別矢印（最大 2 列）を描く。
- 横断歩道は奥行 4.5 m（片側 3 車線以上は 7 m、短い区間は 3.2 m）。信号交差点では幅 5.5 m を超える幹線にも引く。
- 中央線・車線境界線は停止線で止める。
- 車は前端を停止線の手前に合わせて止まる。停止線のない端は従来と同じ。
- 寸法は `App/assets/generation/roadMarkings.json`。標示は保存しないため、セーブ形式は変わらない。

## 数値の出典
国土地理院の空中写真（地理院タイル）から、銀座・沼津・西尾・多摩などの信号交差点 12 か所を目視で読んだ値の中央値。
矢印の種別は写真で読めないため、ゲームの車線接続から決めている。

## 検証（Linux、Release）
- `CityTests` を全グループ実行。失敗は `StreetDetail.FacadeAttachments`、`Comprehensive.ZoomTerrainShading`（いずれも変更前からの既知の失敗）と `TreeStreaming.LodReuseAndInvalidation`。
- `TreeStreaming.LodReuseAndInvalidation` は 10 秒の待ち時間を超えたことによる失敗。待ち時間を一時的に 60 秒にすると合格した（テストは元のまま）。
- 追加した `ApproachMarkings.*` 4 件は合格。
- シード 42 の同じ視点で変更前後の画像を比較した（画像はリポジトリに含めない）。
- 道路描画の CPU 時間（中央値、ソフトウェア描画の環境）: 視点 1 は 12.5 → 13.2 ms、視点 2 は 9.5 → 10.0 ms、視点 3 は 5.7 → 5.7 ms。
