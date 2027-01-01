# 道路路線（RoadRoute）管理仕様書

## 概要

「国道19号」「中央自動車道」「県道○○号」のような **名称付き道路路線** を扱うためのデータ構造と運用を定義する。
1 つの RoadRoute は複数の `RoadEdge` を順序付きで束ね、ミニマップ表示・情報パネル表示・将来的な経路案内で使用する。

---

## 1. データモデル

### RoadRouteKind

```cpp
enum class RoadRouteKind : uint8
{
    Expressway,       ///< 高速自動車国道 (例: 中央自動車道)
    NationalRoute,    ///< 一般国道 (例: 国道19号)
    PrefectureRoute,  ///< 都道府県道 (例: 県道100号)
    CityRoute,        ///< 市町村道
    Named,            ///< 通称 (例: 青山通り)
};
```

### RoadRoute

```cpp
struct RoadRoute
{
    int              id         = -1;   ///< 割当 ID (ネットワーク内で一意)
    RoadRouteKind    kind       = RoadRouteKind::Named;
    String           name;               ///< 正式名称 ("国道19号" 等)
    int              number     = 0;    ///< 番号 (1〜400, 0=番号なし=通称)
    Array<int>       edgeIds;           ///< 構成エッジ (起点→終点の順)
    ColorF           color{ 0.5 };       ///< ミニマップ・情報パネル表示色
};
```

### 逆引きインデックス

`RoadEdge` に `Array<int> routeIds;` を持たせ、そのエッジが属する路線の ID 列を保持する。

- **永続化しない**（`RoadRoute.edgeIds` が canonical）
- ロード時に `RoadNetwork::rebuildEdgeRouteIndex()` で再構築

---

## 2. 重複所属

1 つの `RoadEdge` が **複数の RoadRoute に所属可能**。日本の重複国道区間（例: 都内の国道1号と国道15号）を再現する。

- `RoadEdge.routeIds.size()` が所属路線数
- 同一 route 内に同じ edge を複数回入れることは禁止

---

## 3. CRUD API

```cpp
class RoadNetwork
{
public:
    int  addRoute(RoadRouteKind kind, String name, Array<int> edgeIds, int number = 0);
    void removeRoute(int routeId);
    RoadRoute*       getRoute(int id);
    const RoadRoute* getRoute(int id) const;
    const Array<RoadRoute>& routes() const;

    /// 逆引きインデックス再構築（ロード時専用）
    void rebuildEdgeRouteIndex();
};
```

`addRoute()` 実行時:
- 新 id を発行 (tombstone 再利用)
- 各 edgeId に `routeIds << newId` を自動追記

`removeRoute()` 実行時:
- 各 edgeId から `routeIds` から id を除去
- route 自体を id=-1 で tombstone 化

---

## 4. 整合性フック

### エッジ削除時 (`removeEdge(edgeId)`)

このエッジを含む各 route について:

| 条件 | 動作 |
|---|---|
| `pos == 0` (起点) | `edgeIds` から先頭除去、route 短縮 |
| `pos == size-1` (終点) | `edgeIds` から末尾除去、route 短縮 |
| `0 < pos < size-1` (中間) | 2 つの route に自動分割 |

**分割ルール**:
- 元 route は `edgeIds[0..pos-1]` に短縮
- 新 route を作成（同じ `kind`, `name`, `number`, `color`、新 id）、`edgeIds = edgeIds[pos+1..end]`
- 分割後にどちらも空になる場合、route ごと削除

### エッジ分割時 (`splitEdgeAt(edgeId, arc) -> newEdgeId`)

各 route の edgeIds 中の `edgeId` を `[edgeId, newEdgeId]` に置換する。方向は元 route の順序を保つ。

### ノード結合時 (`dissolveNode(nodeId) -> newEdgeId`)

2 エッジが 1 エッジにマージされる場合:
- 両エッジが同じ route に属する → その箇所を単一 newEdgeId に置換
- 片方のみが route に属する → その route の edgeId を newEdgeId に置換、もう片方は無視
- 異なる route に属するが重複しない → 両 route が newEdgeId を含むよう更新（重複所属）

---

## 5. 自動命名

`generateAutoRouteName(RoadRouteKind)` で kind に応じたデフォルト名を生成する。

### 新しい地図の国道

[広域道路生成](../src/gen/MapGenerator.cpp)では建設できた都市間の幹線をつなぎ、同じ方向へ進みながら主要都市を多く通る経路を選ぶ。地図の異なる辺の陸地に両端が届けば、地図の種と未使用番号から 1〜99 号を割り当てる。支線・片側で終わった街道と山間国道は 101〜400 号とする。一般の自動命名は従来どおり。

[市街地の生成](../src/gen/DistrictRoads.cpp)では、一・二桁国道が町を出入りする順序を記録し、市内の既存の大通り・集散道路と両側の取付道路を一緒に選ぶ。地域の中心都市では街の規模に応じて四車線を連続させ、小さな町や郊外は原則として対向二車線にする。山間の登坂車線は従来の地形条件に従う。接続できない場合は道路を残し、最長の連続区間だけが元の一・二桁番号を引き継ぐ。

[高速道路の番号](../src/gen/ExpresswayNetwork.cpp)には、4 km 以内で 1 km 以上並行する一・二桁国道のうち並行延長が最長のものを優先する。使用済み番号は除外し、候補がない場合は従来どおり 1.5 km 以内の別の国道、地図の種の順で決める。

IC 取付道路は[外部流入](../src/traffic/OutsideConnections.hpp)に使う道路端への直結を避ける。候補の線形が地図端の出入口に届き得る場合は、交差分割後も端点の接続が 1 本で、その区間が 30 m 以上残ることを確認する。出口案内の国道番号は、料金所側から取付道路をたどり、出入り両方向の車線接続がある最初の国道から取る。立体交差だけの国道は含めない。

### IC の料金所

新設時は[料金所の断面](../src/gen/ExpresswayCrossSection.hpp)で、本線からの出口を左から一般・ETC/一般・ETC専用の3車線、入口を左からETC/一般・ETC専用の2車線とする。前後の拡幅区間でも各ゲートまでの車線を維持し、島をまたぐ車線変更を禁止する。車体の向きと接続曲線は車線中心の移動量に合わせる。一般レーンの料金収受とバー開閉の時系列は扱わない。

[施設の描画](../src/render/RoadRenderer_Expressway.cpp)は車線の位置と方向、供用状態に合わせて、通行可能なゲートのバーを上げる。旧セーブで走行車線のない一般ゲートは赤の閉鎖表示にする。前後の矢印・導流帯とETC専用の着色は路面と継ぎ目の舗装に投影する。

### 番号付き路線 (National/Prefecture/City)

1〜400 の範囲から **kind 内でユニークな番号** をランダムに割り当てる:

```
int pickUnusedNumber(RoadRouteKind kind):
  used = 既存 route の同 kind の number を集合化
  50 回リトライ: Random(1,400) が未使用なら採用
  フォールバック: 1〜400 を線形走査、最小未使用を採用
  満杯時 0 を返す
```

生成名:
- NationalRoute:   `"国道" + N + "号"`
- PrefectureRoute: `"県道" + N + "号"`
- CityRoute:       `"市道" + N + "号"`

### Expressway

`"○○自動車道"` — 起点/終点の地名から合成（v2 で地名連動、v1 は固定文字列）。

### Named

`"通り"` — 固定（v1）。v2 で地名連動。

### 色

kind ごとのデフォルト色:

| kind | 色 |
|---|---|
| Expressway | 緑 `ColorF{ 0.0, 0.6, 0.0 }` |
| NationalRoute | 赤 `ColorF{ 0.8, 0.1, 0.1 }` |
| PrefectureRoute | 青 `ColorF{ 0.1, 0.35, 0.75 }` |
| CityRoute | 黄 `ColorF{ 0.95, 0.7, 0.2 }` |
| Named | 灰 `ColorF{ 0.55 }` |

---

## 6. 永続化

セーブ形式 **v9** で routes を追記。

### フォーマット

ファイル末尾（RoadObject の後）に追記:

```
uint32 routeCount
for each route:
    int32  id
    uint8  kind
    uint16 nameLen + UTF-8 bytes
    int32  number
    uint32 edgeCount
    int32[edgeCount] edgeIds
    float  r, g, b  // color
```

### 互換性

- v7 / v8 セーブも読み込み可（route 数 0 として扱う）
- `readGlobal()` 末尾で `rebuildEdgeRouteIndex()` を呼ぶ

---

## 7. UI

### 道路選択時の情報パネル (v1)

選択中の `RoadEdge` に対し、`edge.routeIds` を辿って所属 route 名を表示:

```
所属路線:
  ■ 国道19号        (赤色スウォッチ + 名称)
  ■ 中央自動車道    (緑色スウォッチ + 名称)
```

### 道路・路線インスペクターの切替

道路の所属路線を開くと道路パネルを閉じ、路線の構成エッジを選ぶと路線パネルを閉じる。両者は同じ右側領域を使うため、同時表示しない。路線IDとエッジIDは従来どおり独立保持し、選択・ハイライトの意味は変えない。無関係なパネルはこの切替の対象外。

路線パネルを閉じるか構成エッジへ切り替えたとき、その路線名の入力欄がフォーカスを持っていれば解除する。閉じたフレームのキーはゲーム操作に伝播させず、次の新しい操作から復帰する。

### ミニマップ表示 (v2 以降)

Route の edgeIds に沿って polyline を描画、色は `route.color`。
ラベルは route の中点付近。本仕様 v1 では扱わない。

---

## 8. 設計上の注意

- `number` の範囲 1〜400 は kind 内でユニーク。日本の国道番号 (1〜507) との厳密一致ではなく、ゲーム設定として扱う。
- 自動生成する `Expressway` の番号は路線名の E に続く数字と合わせる。
- route の方向（起点→終点）は `edgeIds` の順序で表現。個々の edge の A→B 向きとは独立。
- 同じ edge が route 内に複数出現するのは禁止（addRoute で検出、または整合性フックで防ぐ）。
- 将来拡張: route の地域タグ（都道府県ID）、起点終点地名の自動追跡、バイパス/支線の親子関係。

## 2026-09-12 接続点を作る道路分割

`splitEdgeAt` は道路の撤去と区別し、元の路線ID・名称・順序、所属する工事計画を維持する。構成エッジの元の位置を2本の子エッジへ置換する。逆方向に辿る路線では子エッジの並びも反転する。単一エッジの路線が分割中に削除されることを防ぐ。道路計画の保存処理は接続先の分割を含むトランザクションとして実行し、失敗時に元の道路網を保持する。
