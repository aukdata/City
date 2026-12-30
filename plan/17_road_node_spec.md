# 道路ノード接続仕様書

## 概要

道路ノード（RoadNode）は道路エッジの接続点であり、端点・継ぎ目・交差点・分岐合流の4種類がある。ノードの種類に応じて異なるジオメトリを生成し、部品・車線の幅や構成が異なる道路同士を違和感なく接続する。

---

## 1. ノード種別

```cpp
enum class NodeType : uint8 {
    Endpoint,       // 1本: 端点（道路の終端）
    Joint,          // 2本: 継ぎ目（道路の接続点）
    Intersection,   // 3本+: 交差点（フィレット曲線で接続）
    Diverge,        // 3本+: 分岐合流（本線継続 + ランプ剥離）
};
```

### 判定ルール

| 条件 | NodeType |
|---|---|
| 接続 1本 | Endpoint |
| 接続 2本 | Joint |
| 接続 3本+、`isThrough` が2本ある | Diverge |
| 接続 3本+、`isThrough` が2本ない | Intersection |

---

## 2. 遷移モード

2本接続（Joint）時に、部品・幅の違いをどう処理するかを制御する。

```cpp
/// @brief ノードでの遷移方式（Joint 時のみ有効）
enum class NodeTransition : uint8 {
    Blend,    // 部品を滑らかにモーフィング（車線減少・幅変化）
    Abrupt,   // ノード中心で不連続に切替（延伸端・道路種別境界）
};
```

| モード | 用途 | ジオメトリ |
|---|---|---|
| Blend | 4車線→2車線、歩道付き→歩道なし | 遷移ゾーンで部品が滑らかにテーパー |
| Abrupt | 延伸準備構造と既設道路、異なる道路種別の境界 | 各エッジがノード中心まで延長、段差をキャップで閉じる |

Intersection / Diverge ノードでは `transition` は無視される（それぞれ専用ジオメトリを使用）。

---

## 3. データ構造

### 3.1 EdgeAttachment

```cpp
/// @brief エッジのノードへの接続情報
struct EdgeAttachment {
    int   edgeId;
    /// ノード中心からの横方向オフセット [m]
    /// エッジの外向き接線に対して右が正
    float lateralOffset = 0.0f;
    /// Diverge ノード専用: 本線エッジなら true
    bool  isThrough = false;
};
```

### 3.2 RoadNode

```cpp
struct RoadNode {
    int                    id = -1;
    Vec3                   position;
    NodeType               type = NodeType::Endpoint;
    NodeTransition         transition = NodeTransition::Blend;
    Array<EdgeAttachment>  attachments;

    /// @brief 接続エッジID一覧を返すヘルパー（旧 edgeIds 互換）
    Array<int> edgeIds() const {
        Array<int> ids;
        for (const auto& a : attachments) ids << a.edgeId;
        return ids;
    }
};
```

旧 `Array<int> edgeIds` は `attachments` に統合される。

---

## 4. lateralOffset の効果

### 4.1 基本動作

ノードキャップ / 遷移メッシュの生成時に、エッジの接続点を横方向にずらす。

```cpp
// ノード付近でのエッジの左右コーナー算出
Vec3 capCenter = bezier.positionAt(cutoffS);
Vec3 right     = calcRight(bezier.tangentAt(cutoffS));

// 旧: オフセットなし
// leftCorner  = capCenter - right * halfW;
// rightCorner = capCenter + right * halfW;

// 新: lateralOffset を加味
Vec3 shifted    = capCenter + right * attachment.lateralOffset;
Vec3 leftCorner  = shifted - right * halfW;
Vec3 rightCorner = shifted + right * halfW;
```

### 4.2 図解

```
lateralOffset = 0:
  エッジの中心線がノード位置を通る（従来通り）
  ══════╗
       Node
  ══════╝

lateralOffset = +5.0:
  エッジの中心線がノード位置から右に 5m ずれる
                ╔══════
       Node     ║ (+5m)
                ╚══════
```

### 4.3 制約

`lateralOffset` の絶対値はエッジの総幅の半分以下であること。超えるとエッジが重なる。

---

## 5. Endpoint（端点）

### 5.1 概要

接続エッジが1本。道路が終端する。

### 5.2 ジオメトリ

各部品がそれぞれ終端キャップで閉じる。

```
  [Slope][Sidewalk][Curb][Roadbed][Curb][Sidewalk][Slope]|
                                                         |← 端面キャップ
```

- Roadbed: 断面を垂直な面で閉じる
- Sidewalk / Curb: 同上
- Slope: 地形に自然に接続（テーパー）
- cutoff = 0（エッジメッシュはノード位置まで延長）

---

## 6. Joint（継ぎ目）

### 6.1 概要

接続エッジが2本。幅や部品構成が異なる道路を接続する。

### 6.2 Blend モード

遷移ゾーンで部品を滑らかにモーフィングする。

```
Edge A (4車線)          遷移ゾーン           Edge B (2車線)
[Sidewalk][Roadbed 14m][Sidewalk] → [Roadbed 7m]
                        ↕ cutoff    ↕ cutoff
                     ← blendLength →
```

**部品マッチングルール:**

§7.2 の「隣接エッジペア部品マッチング方式」と同じアルゴリズムを使用する（Joint は2本接続の特殊ケース）。

1. 各エッジの部品を中心→外側の順に列挙
2. 同じ `RoadPartType` の部品を順番にペアリング
3. ペアあり: 内側ベジェ〜外側ベジェで帯メッシュを生成
4. ペアなし: 一方の幅を 0 にテーパー

```
Edge A: [Slope, Sidewalk, Curb, Roadbed, Curb, Sidewalk, Slope]
Edge B: [Slope, Roadbed, Slope]

左側マッチング（中心→左端）:
  Roadbed ↔ Roadbed → ペア
  Curb    ↔ (なし)  → テーパーで消滅
  Sidewalk↔ (なし)  → テーパーで消滅
  Slope   ↔ Slope   → ペア
```

**cutoff 計算:**

```cpp
// blendLength = 部品構成の差に応じた遷移距離
float widthDiff = Abs(edgeA.totalPartsWidth() - edgeB.totalPartsWidth());
float blendLength = Max(widthDiff * 2.0f, 10.0f);  // 最低 10m
// 各エッジに blendLength / 2 を cutoff として設定
```

### 6.3 Abrupt モード

各エッジがノード中心まで延長し、不連続に切り替わる。

```
Edge A (既設道路)      Node中心     Edge B (延伸準備 StubEnd)
[Sidewalk][Roadbed]  ---|---  [Roadbed(StubEnd)]
                        |
                   各エッジがここまで延長
```

**ジオメトリ:**

- cutoff ≈ 0.1m（最小限のキャップ厚さ分のみ）
- 各エッジが自分の断面形状をノード中心まで維持
- 幅が異なる場合、広い側の余剰部分を壁面で閉じる:

```
  Edge A (14m)      Edge B (7m)
  ┌────────────┐    ┌──────┐
  │            │    │      │
  │            ├────┤      │
  │            │壁面│      │
  └────────────┘    └──────┘
              ↑
         キャップで段差を埋める
```

---

## 7. Intersection（交差点）/ 共通ノードキャップ描画

### 7.1 概要

接続エッジが3本以上で、`isThrough` が2本揃っていない場合。全エッジが対等に交わる。2本接続（Joint）の場合も同じアルゴリズムの特殊ケースとして処理する。

### 7.2 隣接エッジペア部品マッチング方式

ノードキャップは「隣接エッジペアごとに部品をマッチングし、帯状のフィレット面を生成する」方式で描画する。

#### ステップ1: エッジ情報収集

各接続エッジの cutoff 位置で以下を計算し、角度順にソートする:
- `capTan`: ノード外向きの XZ 正規化接線
- `capCenter`: 切断点の中心座標
- `right`: XZ 直角右ベクトル

#### ステップ2: 隣接ペアごとの部品列挙

角度順で隣接する2本のエッジ (i, i+1) について:

```
エッジ i の「左側部品」= 道路中心 → 左端方向の部品を内側から順に列挙
エッジ i+1 の「右側部品」= 道路中心 → 右端方向の部品を内側から順に列挙

例:
  エッジ i (Arterial) の左側: Roadbed, Curb, Sidewalk, Slope
  エッジ i+1 (LocalRoad) の右側: Roadbed, Slope
```

#### ステップ3: 同種部品のペアリング

左側と右側の部品リストを先頭から順に走査し、同じ `RoadPartType` をペアにする:

```
  Roadbed ↔ Roadbed → ペア（内側ベジェ〜外側ベジェで帯生成）
  Curb    ↔ (なし)  → テーパー（エッジ i 側は本来の幅、i+1 側は幅0）
  Sidewalk↔ (なし)  → テーパー
  Slope   ↔ Slope   → ペア
```

#### ステップ4: 共通輪郭と帯メッシュ生成（2026-09-12）

`JunctionGeometry::build()` が路面・RoadParts・地形切削で共有する輪郭を返す。

- 道路端はエッジと同じ `cutoff - 0.1m` の位置を使い、部品の A/B 端の向きを正規化する。幅は切断位置で補間する。
- 隣接する車道境界の交点を求め、直線の進入部と接線連続の円弧近似ベジェで結ぶ。対向する境界は直線で結び、丁字路の背面が膨らまないようにする。
- 角の半径は歩道等の外側幅を考慮し、外側の帯が反転しない余地を確保する。
- 同種部品を内側から順に対応させ、角の弧長に沿って内外の幅を補間する。部品の OBJ 断面を押し出すため、縁石の立面も維持する。
- 接続先にない部品は幅ゼロへ縮める。縮小先は継続する隣の部品境界とし、側溝に歩道が重ならないようにする。
- 路面は凹輪郭を三角形化する。全端点の凸包で埋める方式は使用しない。
- 折り返し・極端な短辺等で自己交差した輪郭は `Polygon::Correct()` の全領域と進入路支持面を使用して修復する。修復後の車道に入り込む RoadParts は切り取り、欠落数を検査する。
- 鋭角合流で cutoff の先まで隣の車道と重なる場合も、歩道・縁石等を隣接車道の外側に制限する。
- 地表道路は部品の各頂点で地形の高さを取得する。高架はベジェの高さを維持する。エッジと交差点でモデルの高さオフセットを揃える。
- 地形切削も同じ外周を使用する。隣接三角形の結合は和集合が凸の場合だけに限定し、凹角の形は維持する。切削途中で面積ゼロの破片を除去する。
- 交差点の近景・遠景で輪郭を共通にし、LOD 切替による地形との隙間を防ぐ。

`--seed <seed> --capture-roads` は全生成接続のメッシュ欠落を監査し、歩道を持つ幹線の交差点を3か所、近景・上空の6視点で撮影して終了する。

### 7.3 車線区画線の描画

- **Intersection** では、手動設定と優先道路の貫通線を優先する。その他の市街地の近景では、下記の条件で指導線・右折待機位置・導流帯・隅切りの外側線を選択する。
- **Joint**: 車線区画線を描画する（エッジ間で車線をペアリングして接続）
- **Diverge**: 車線区画線を描画する（本線の車線がランプと分岐する様子を表現）

#### 市街交差点の自動標示

`NodeMarkings::streetApplies` は、供用中または既設の幹線・生活道路が3枝以上集まる交差点を対象にする。軌道との混在、高速の分合流、手動設定済みのノードは対象外。高速用の自動端点生成や舗装延長には加えない。近景の区画線とノード標示が有効なとき、`JunctionGuidance::build` が描画用の形状を求める。描画処理は[車線接続の右折曲線](19_vehicle_movement_spec.md)を参照し、保存する線・交通制御は変更しない。

- **直進指導線**　3車線以上の幹線または中央帯付きの幹線を含む交差点で、入口・出口の両方に共有境界がある隣接直進車線を探す。車線幅で2本の接続ベジェを内分し、原則として1軸、往復各1列までとする。交差方向の格子や、合流で消える境界を引かない。
- **右折待機位置**　信号制御下で同じ流入車線の接続が一つの右折先に限られ、対向直進と青になる時間を共有するときに、`RightTurn::waiting` の弧長で接線に直交する横線を置く。入口から4.6 m未満、または中心までの進入距離の45%未満しか進めない場合は見送る。複数の出口に分かれる場合は、車両前端の位置が同じ横線に収まるまで弧長を短くする。対向車線幅を避け、片側に案内破線を添える。1交差点2組まで。専用現示で対向直進と青が重ならない場合は横線を設けない。
- **右折内小回りの中央標示**　直進・右折が四方向にある大きな信号交差点で、全走行経路の車体範囲から形状を決める。標示111の図例⑴に倣い、内側に反った斜線入りのひし形と4本の曲がる矢印を一組として描く。直進・右折の車体、斜め横断、待機線に対する余白がない場合や、導流帯・方向矢印の抑制時は省略する。横断歩道の予告には使わない。
- **導流帯**　中央帯・上下線間の隙間の延長、または左折と直進が大きく離れる領域を候補とする。全車線接続のベジェに沿う大型車の通過範囲を回転分も含めて除き、長さ3.1 m・平均幅1.05 m以上を確保できる場合に限る。輪郭の内側を斜線、広い帯を山形にする。
- **生活道路**　中央線がなく両側に白実線を指定した1～2車線の道路では、外側線の届く端から交差点舗装の隅切り断面列をたどる。無標示の横道側は曲線で打ち切る。農道や無区画の路地に線を足さない。
- **干渉防止**　横断歩道・停止線は手動分も含めて配置範囲を保護する。ノード区画線の抑制・置換は全体に、導流帯と停止線の抑制・置換はそれぞれ導流帯と右折待機位置に反映する。路面標示の三角形はノード舗装面に投影する。

以上の寸法・本数・選定条件はゲーム内の設計値。公的資料と写真の読み分け、実メッシュの比較は[交差点標示の検証記録](../artifacts/junction_guidance/REVIEW.md)にまとめる。

### 7.4 B端・flip の処理

- B端接続エッジは接線を反転（`-tangent`）するため、部品の左右が入れ替わる
- `shouldFlipOffsets` で正規方向を判定し、部品 offset を反転して一貫した左右を保つ

---

## 8. Diverge（分岐合流）

### 8.1 概要

接続エッジが3本以上で、`isThrough == true` のエッジがちょうど2本ある。本線が途切れずに通過し、ランプが側面から剥離/合流する。

```
                    Node
                     |
  ──── Edge A ──────[=]────── Edge B ────   ← 本線（isThrough=true × 2）
                     ╲
                      ╲──── Edge C ────     ← ランプ（isThrough=false）
```

### 8.2 構成ルール

| 要素 | 条件 |
|---|---|
| `isThrough == true` | ちょうど 2本（本線の前後） |
| `isThrough == false` | 1本以上（ランプ） |
| 合計 | 3本以上 |

### 8.3 ジオメトリ（3段階）

#### 段階1: 本線の接続

through エッジ2本を Joint の Blend と同じ方式で接続する。

- 本線の路面は途切れずに通過
- 車線数が変わる場合（加速/減速車線の出現/消滅）はテーパーで遷移
- Blend の部品マッチングルール（§6.2）を適用

#### 段階2: ランプの剥離

各ランプエッジの inner 端が本線の outer 端に沿って走り、`lateralOffset` の距離だけ離れた位置で独立した道路になる。

```
本線                                ランプ
════════╗                          ╔════════
        ║←── ゴア（三角分離帯）──→║
════════╝                          ╚════════
```

#### 段階3: ゴアエリア（ノーズ）

本線とランプの間の三角形状の分離帯。ノード位置がノーズの先端に対応する。

- 手前: ゼブラ（白線の三角）→ 奥: 物理的な分離帯
- ランプが複数ある場合、隣接ランプ間にもゴアを生成

### 8.4 部品の扱い

| 部品 | 本線側 | ランプ側 |
|---|---|---|
| Roadbed | 途切れずに通過 | ノーズ先端から開始 |
| Shoulder | 分岐点で外側路肩がランプ側に分岐 | ノーズ先端から開始 |
| Guardrail | 分岐直前で途切れ、ノーズ先端にクッションドラム配置 | ノーズから先で開始 |
| Sidewalk | 本線に歩道がない場合は N/A | 同左 |
| Slope | 本線側はそのまま | ランプ側はランプ幅に合わせて生成 |

### 8.5 複数ランプのゴア生成ルール

ランプが複数ある場合:

```
1. ランプを lateralOffset でソートする
2. 本線と最も本線寄りのランプの間にゴアを生成
3. 同じ側のランプ同士の間にもゴアを生成

  本線 ═══════╗          ╔═══ ランプA(offset=+8)
              ║ ゴア1    ║
              ╚════╗ゴア2╔╝
                   ╚═════╝  ランプB(offset=+16)
```

左右両側にランプがある場合、各側で独立にゴアを生成する。

---

## 9. cutoff の自動計算

```cpp
void RoadNetwork::updateNodeCutoffs(int nodeId) {
    const RoadNode* node = getNode(nodeId);
    if (!node) return;

    switch (effectiveNodeType(node)) {
    case NodeType::Endpoint:
        // 端点: cutoff = 0（メッシュはノード位置まで延長）
        break;

    case NodeType::Joint:
        if (node->transition == NodeTransition::Blend) {
            // Blend: 遷移ゾーンの長さ分のマージン
            float widthDiff = /* 両エッジの最大部品幅の差 */;
            float blendHalf = Max(widthDiff, 5.0f);
            // 各エッジに blendHalf を cutoff として設定
        } else {
            // Abrupt: 最小限のマージン
            // cutoff ≈ 0.1m
        }
        break;

    case NodeType::Intersection:
        // 従来のフィレット用マージン計算
        // 最大幅のエッジに基づいて cutoff を算出
        // lateralOffset も考慮して幅を算出
        break;

    case NodeType::Diverge:
        // through エッジ: Blend 相当の cutoff
        // ランプエッジ: ノーズ先端からの距離
        break;
    }
}
```

---

## 10. 具体例

### 例1: 4車線→2車線の車線減少（Joint + Blend）

```
Node:
  type = Joint
  transition = Blend
  attachments:
    { edgeId=20 (4車線側), lateralOffset=0.0, isThrough=false }
    { edgeId=21 (2車線側), lateralOffset=0.0, isThrough=false }

ジオメトリ:
  Roadbed: 14m → 7m にテーパー
  Sidewalk/Curb: テーパーで消滅
  遷移ゾーン長: Max(|14-7|*2, 10) = 14m
```

### 例2: 延伸準備区間との接続（Joint + Abrupt）

```
Node:
  type = Joint
  transition = Abrupt
  attachments:
    { edgeId=30 (既設道路, Built),  lateralOffset=0.0, isThrough=false }
    { edgeId=31 (延伸予定, StubEnd), lateralOffset=0.0, isThrough=false }

ジオメトリ:
  既設道路がノード中心まで描画
  StubEnd 側はバリケード/擁壁で閉じる
  開通時に PlannedChange で transition を Blend に変更可能
```

### 例3: T字路（Intersection）

```
Node:
  type = Intersection  (isThrough が2本ない)
  attachments:
    { edgeId=40 (幹線 左),   lateralOffset=0.0, isThrough=false }
    { edgeId=41 (幹線 右),   lateralOffset=0.0, isThrough=false }
    { edgeId=42 (生活道路),  lateralOffset=0.0, isThrough=false }

ジオメトリ:
  Roadbed: フィレット曲線で接続
  幹線側の歩道: 交差点外縁に回り込む
  生活道路側: 歩道なしのため特別処理なし
```

### 例4: IC ランプ分岐（Diverge, 3本）

```
Node:
  type = Diverge
  attachments:
    { edgeId=10 (本線手前, 5車線), lateralOffset=0.0,  isThrough=true  }
    { edgeId=11 (本線奥, 4車線),   lateralOffset=0.0,  isThrough=true  }
    { edgeId=12 (ランプ, 1車線),   lateralOffset=+8.75, isThrough=false }

ジオメトリ:
  本線: 5車線 → 4車線 にテーパー（Blend、減速車線が消滅）
  ランプ: ノーズ先端（幅0）→ 3.5m に徐々に広がる
  ゴア: テーパーで縮小する余剰幅が三角形の分離帯に
```

### 例5: 左右同時分岐（Diverge, 4本）

```
Node:
  type = Diverge
  attachments:
    { edgeId=10, lateralOffset= 0.0, isThrough=true  }  ← 本線手前
    { edgeId=11, lateralOffset= 0.0, isThrough=true  }  ← 本線奥
    { edgeId=12, lateralOffset=+8.0, isThrough=false }  ← ランプ右
    { edgeId=13, lateralOffset=-8.0, isThrough=false }  ← ランプ左

ジオメトリ:
            ╱ ランプ左(offset=-8)
  ═════════╋═════════  本線(through)
            ╲ ランプ右(offset=+8)
  ゴアエリアが左右に1つずつ生成される
```

### 例6: JCT（Diverge, 5本）

```
Node:
  type = Diverge
  attachments:
    { edgeId=20, lateralOffset= 0.0,  isThrough=true  }
    { edgeId=21, lateralOffset= 0.0,  isThrough=true  }
    { edgeId=22, lateralOffset=+8.0,  isThrough=false }  ← ランプA
    { edgeId=23, lateralOffset=+16.0, isThrough=false }  ← ランプB（さらに外側）
    { edgeId=24, lateralOffset=-8.0,  isThrough=false }  ← ランプC

ジオメトリ:
  本線: through 同士を Blend 接続
  右側: ランプA・B が段階的に剥離、ゴア2つ
  左側: ランプC が剥離、ゴア1つ
```

---

## 11. 設計上の制約と注意点

| ルール | 理由 |
|---|---|
| `lateralOffset` の絶対値はエッジの総幅の半分以下 | オフセットが大きすぎるとエッジが重なる |
| Blend は同じ RoadPartType の部品間でのみ機能する | 異種部品のモーフィングは無意味 |
| Intersection ノードでは `transition` は無視される | 常にフィレット曲線ジオメトリを使用 |
| Diverge ノードでは `isThrough == true` がちょうど2本 | 本線が1本の直通路を形成する必要がある |
| Diverge ノードでは `isThrough == false` が1本以上 | ランプがないと Diverge の意味がない |
| Abrupt ノードではフィレット曲線を生成しない | 各エッジが独立にノード中心まで延長 |
| Endpoint では `lateralOffset` は無視される | 接続先がないのでオフセットに意味がない |

---

## 12. 他仕様書との関係

| 仕様書 | 関係 |
|---|---|
| `07_road_lane_spec.md` | Lane のテーパー（offsetA/B）は Blend 遷移ゾーンでの車線幅変化に対応 |
| `16_road_cross_section_spec.md` | RoadPart の配列が遷移/交差点での部品マッチングの基本単位 |
| `02_technical_spec.md` | RoadNode 構造体の正式定義はここ |
| `08_pathfinding_spec.md` | 経路探索グラフはノード種別に依存しない（Lane の接続で判断） |
| `12_visual_spec.md` | ノードキャップ・遷移メッシュ・ゴアエリアの描画 |

### 2026-09-12: 接続数と標示の補正

Intersection / Diverge の基本cutoffは `max(6m, 最大道路幅/2 + 3m)` とする。鋭角では両道路の断面幅と分岐角から必要距離を求め、曲線上の路端位置でも分離を確認する。各辺長の40%以下へ制限する。2本だけ接続するノードは保存された種別がIntersectionでもBlendの区画線を接続する。線の横位置は通常区間と同じ路端インセットを使い、高さは交差点路面の三角形に合わせる。

### 2026-09-12: 鋭角の多差路と短い接続辺

- 鋭角に重なる進入路では、側帯を交差点の路面だけでなく接続道路の車道全体でも切り抜く。区画線も隣接進入路の車道内へ伸びないよう切り抜く。
- 同方向に近い別進入路がある場合は、その重なりに横断歩道を重ねない。
- 短い道路を統合する際は端点移動量をBezier制御点にも加え、進入方向を維持する。長さと接続情報を再計算する。
- 隣接舗装の三角形を16mセルで索引化し、切り抜く元三角形と境界ボックスが重なる候補のみ処理する。実測した一部道路の高負荷へ対応する。

### 2026-09-12: 交点・高さ・道路属性の整合

- 交差判定はBezierを約4m間隔で評価した線分と反復計算で実交点を求める。サンプル点上の交差も検出する。制御点の折れ線が交わるだけでは分割しない。
- 分割はDe Casteljau法で元曲線を保持する。RoadPart、速度、車線、供用状態、路線・計画への所属を保持し、テーパーの端部幅は分割位置で補間する。
- 高架を含む交差で1m以上の高さ差がある場合は立体交差として接続しない。地上道路の高架判定は描画と同じ `World::sampleHeight` を使う。
- 手動計画では中心線の交差と重なる端点について、接続しない路面間の高低差を仮の道路網で検査する。標準は6m以上、下の路面が地盤から天端高5.8m以上低いときは最低土被り1mも確保する。着工後は車道幅と片寄せを含む道路の重なりを調べ、地盤から遠い側への盛土・切土を抑える。
- 地上・高架が混在する交差点は、地上側の路端を実際の地形高さで評価し、高架側の設計高さへ接続する。接続道路に1本でも高架があることだけを理由に、交差点の地形切り抜きを省略しない。

### 2026-09-12: 直角の2道路接続

2本接続のBlendでは、幅差だけでなく曲がり角を考慮する。内側の曲線半径6mと構造幅の半分から必要なcutoffを求め、従来どおり各辺長の40%で制限する。

車線の左右は片方の道路のワールド右ベクトルへの投影で決めない。ノードが各道路の始点／終点のどちらかで断面の向きを揃える。これにより直角の折れ曲がりでも車線順序が潰れず、2車線と4車線の接続は同じ進行方向の車線・テーパーを結ぶ。標示の曲線は長さに応じて12〜64分割し、実路面へ投影する。

## 2026-09-12 継ぎ目の区画線の生成条件

2枝ノードの自動区画線は、両側エッジの実際の区画線がノードの接続口まで存在する場合のみ生成する。生活道路など無標示のエッジ、または手動で標示を抑制したエッジにはノードだけの白線を加えない。対応する左右境界の線種も両側にある場合のみ結び、車線数変更時のテーパーも実在する境界へ接続する。

### 立体線形・橋梁と地下分合流

- 自動探索と手動の経由点指定は同じ区分三次ベジェの道路網を使う。手動では水平接線をそろえ、縦断は経由点の高さを通るように補間するか、水平弧長に沿って一定の勾配を与える。周回数や上下の並びは線形から決まり、経路・費用・保存・復元も通常の道路と共通。
- 支間の計画は連続する高架を一つの橋軸として扱う。河川・水面や深い谷で、幅・勾配・曲がり方・基礎位置が許せば、有効な連続長が88m、220m、620mを超える順にトラス・斜張・吊りの標準寸法を候補とする。橋全体の長さだけでは決まらない。条件に合わなければ通常の桁と橋脚を用いる。橋軸上の支点と寸法から節点を作り、桁、斜材、主索、吊材を結ぶ。同じ配置を工事表示と完成時に使用し、読込時も既存の道路と支点から復元する。
- 高速道路のIC・JCTは接続条件を保ちながら上下両方向の候補を評価する。地形、勾配、構造幅、既設道路との離隔、費用を評価し、成立しない候補を除く。地下の分合流では車線の接続曲線を使って覆工の開口を作り、接続しない対向坑を分離する。
- これらはゲームの道路計画・表示用の幾何条件。実橋の荷重や耐震性を計算する構造解析は行わない。
