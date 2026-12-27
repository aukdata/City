# 都市生成の設定

このフォルダーの JSON が生成値の正本です。変更後にゲームを再起動し、新しい街を生成してください。再ビルドは不要です。実行中の読み直しや既存セーブの移行は行いません。

`GenerationSettings` が初回に読み込み、以後は同じ不変の値を共有します。毎フレーム、建物ごと、地形のサンプルごとにファイルを読みません。必須項目の欠落、未知の項目、型・範囲の誤り、最小値と最大値の逆転は、項目名付きのエラーになります。

| ファイル | 主な調整対象 |
|---|---|
| terrain.json | 山脈・丘の隆起、川の侵食、土砂の堆積、海岸の湾・岬・入り江、平地の起伏 |
| rivers.json | 集水格子、河川の発生量・幅・河床・河岸 |
| placement.json | 集落の立地適性、中心町と農村の距離、往来費用 |
| settlements.json | 成立史の割合、町割の大きさ、土地利用、街の外側の密度減衰 |
| districtRoads.json | 街区、幹線・生活道路・路地の配置 |
| fringe.json | 都市外縁の生活道路、沿道住宅の伸び方 |
| agriculture.json | ほ場の寸法、耕作道、畦、用排水路、進入口 |
| parcels.json | 敷地の道路離隔、街区面積、建物同士の間隔 |
| development.json | 建物の出現割合、敷地、接道、造成、農地の配置 |
| buildings.json | 建物の占有幅・高さ・収容人口、モデルの選択範囲 |
| vegetation.json | 森林密度、標高・傾斜、樹種の分布、樹木の寸法 |
| streetProfiles.json | 道路種別ごとの車線数・幅・速度、歩道・路肩・標示・電柱間隔（山地の県道・市町村道の断面と、道の格のつながりは `src/gen/RoadHierarchy.cpp`） |
| roads.json | 勾配・半径の制限、地上・掘割・高架・トンネルの費用 |
| routing.json | 道路経路の探索・評価の間隔と重み |
| network.json | 地区間道路の探索範囲、接続距離、山道の判定 |
| roadMarkings.json | 横断歩道・停止線・進行方向別矢印の寸法と間隔、車の停止位置（実在道路の計測値） |
| crossings.json | 橋の水面離隔、取り付け、鉄道と道路の離隔、法面 |
| railway.json | 駅の高さ・直線区間、鉄道路線の経路費用・縦断制限 |
| expressway.json | 高速道路の本線断面・勾配・半径、IC・JCT の配置と寸法、料金所、取付道路（JP Bypass 24m）、案内標識・路側設備の間隔 |
| powerLines.json | 送電線の本数・地図外からの引き込み、経路探索の費用、鉄塔の間隔・高さ・離隔、電線のたるみ |
| placeNames.json | 地形別の地名語根の選択重み。語彙本体は既存の地名 TOML |
| pedestrians.json | 住民数、近景・遠景の更新間隔、徒歩探索の予算、駐車在庫、列車定員、描画距離 |
| traffic.json | 車両数、補充速度、建物あたりの交通、時間帯・貨物の割合 |

距離と高さは原則 m、勾配は比率（0.06 = 6%）、速度は km/h、時間は秒です。`Percent` および出現抽選の累積境界は 0–100、それ以外の割合は原則 0–1。名前に `Cells` / `Steps` / `Rows` が付く値は個数です。道路建設費は通貨ではなく相対費用で、標準値は地上1・掘割8・高架64＋高さ[m]×16＋高さの指数罰則・トンネル128＋連続長の指数罰則です。

歩行者は標準10,000人（屋内・乗車中を含む）。500m以内は毎フレーム、遠方の徒歩は4秒ごとに更新します。設定の単位と乗換条件は [歩行者仕様](../../../plan/30_pedestrian_spec.md)を参照してください。

交通の標準上限は12,000台、注視点周辺1,800mには接道建物数に応じて最大2,400台を優先します。全体需要を超えて局所分を別加算する方式ではありません。`maximumVehicles` を上げるだけで必ずその台数が出るわけではなく、人口・用途・時間帯による需要、接道建物、車線の空きが必要です。

`peoplePerCar`・`commercialCars`・`industrialCars` は、昼に同時に走る車の数を実際の人口あたりに合わせた値です。令和3年度の自動車起終点調査（全車 145,095 千トリップ/日、平均 12.65km）から、1 人 1 日あたり約 14.8km。平均速度を 40km/h とすると、1 日平均で約 65 人に 1 台が走っています。時間帯の倍率をならし、昼は約 56 人に 1 台としました。走行距離の約 3 分の 1 を占める貨物車の分は、商業・工業の建物に割り当てています。平均速度と時間帯の倍率は概算です。

建物モデルのファイル、個々のセットバック、信号・道路パーツなどは、それぞれの既存 `assets` 内の OBJ / TOML / JSON を参照します。ハッシュ、配列のインデックス、ベジェ曲線の係数、ワールドのチャンク容量、数値誤差の許容値、メッシュの頂点設計は生成調整値と区別し、コードに残します。

`roadMarkings.json` の標準値は、国土地理院の空中写真（地理院タイル）から読んだ信号交差点 12 か所の中央値を丸めたものです。

許容型と範囲は `schema/*.schema.json` で確認できます。スキーマは `src/gen/GenerationSettings.def` から生成します。開発時は `python scripts/generation_schema.py --check` と `GenerationSettings` テストで設定の整合性を確認してください。

`roads.json` の `tunnelLengthScale` / `tunnelLengthPenalty` は連続トンネル長の指数罰則、`viaductHeightScale` / `viaductHeightPenalty` は高架高さの指数罰則です。尺度はm、罰則0で追加費用を無効にできます。

`agriculture.json` は農道の分岐間隔・延伸・曲がりと地形変化の費用、不整形区画の大きさ、集落からの密度減衰、田舎の家の間隔を管理します。`dispersedHomeRegionRatio` は、農家が `dispersedHomeSpacing` ごとに1軒ずつ散らばる地域（散居）の割合です。砺波平野の実測は約65m間隔です。平野の集落と街道沿いの家並みの間隔・大きさは `AgriculturalLayout.cpp` の定数で決めます。`homeMaximumDistance` は500mを超えられません。農道断面の幅・側溝は `streetProfiles.json` を参照します。

## 現代都市の構造設定

`urbanStructures.json` は地域中心都市の7類型を定義します。`UrbanStructure::load` が全キー、型・範囲、中心数、建物比率の合計などを検証します。設定は起動中に一度だけ読み込みます。`python scripts/generation_schema.py --check` はこのカタログも検証します。

- `weight` は適地での選択重み。`minimumRelief` / `maximumRelief` は近傍の標高差[m]。`shoreRange` が0より大きい型はその距離[m]以内に水際が必要です。
- `extentX/Z` は街域の半幅[m]。`spacingX/Z` は街路間隔[m]。`cubicWeight` は中央の街区を細かくする度合い。地形制約で半幅は縮小されます。
- `collectorEvery` は集散道路の間隔[街区数]。`staggerEvery` は生活道路の丁字接続周期（0は連続格子）。`ringRatio` は外周連絡幹線の位置/半幅（0はなし）。`crossBoulevard` は長軸以外の中央幹線の有無。
- `centers` のx/zは半幅を1とする地区座標、`radius` は短い方の半幅に対する影響半径。`role` は0業務、1商業、2水際交流。`rail` がtrueなら駅候補。`strength` は核の強さで、1が市の中心。0.75未満の核は駅前商店街や生活拠点になり、業務・高層の地区にも市の中心までの商店街にもなりません。実際に線形制約を満たした候補だけ建設されます。
- `greenAreas` は同じ地区座標で表す公園の矩形。x/zが左上、w/hが幅と奥行き。通過道路は保持し、建物を除外します。
- `backgroundIntensity` は核の外に残る市街地密度。`outerOccupancy` は外縁の建物候補採用率。`coreFrontage` / `outerFrontage` は候補間隔[m]です。
- `urbanFabric.json` の `localSetback*` は、中心街の外で建物の前面を道路から離す距離の四分位です。地方の市街地の実測（中央値1.3〜1.6m、上位4分の1は2〜5m）を基にしています。
- `buildings.json` の `pairedRatio_*` は、店・事務所の敷地に間口の狭い2棟を並べる割合です。敷地の大きさと収容人数は変わりません。
- `urbanFabric.json` の中心街設定は、沿道候補間隔・戸建てと低層集合住宅の比率・建物の周囲に残す敷地余白を調整します。
- `coreHighShare` / `coreOfficeShare` / `coreMidShare` は中心部の高層住宅・業務・中層住宅の配分で、残りは店舗。核から遠ざかるほど高層・業務を減らします。`shoppingOfficeRatio` は商業核の業務配分倍率。
- `innerDetachedShare` / `outerDetachedShare` は核周辺と外縁の戸建て率。残りの住宅に対する中層割合が `housingMidShare` です。
- `corePatchSize` / `housingPatchSize` は建物の種類をまとめる区域の大きさ[m]。`mixedPlotShare` はまとまりに従わず1棟ごとに選ぶ敷地の割合です。0にすると同じ種類だけが並び、1にすると1棟ごとに混ざります。
- `oldTownBend` / `suburbBend` は旧市街と郊外の街路を格子からずらす最大量[m]。駅前、中央の大通り、外周、川岸では0になります。
- `coreRadiusRatio` は中心用途の範囲/影響半径。`edgeFadeEnd` / `edgeFadeWidth` は半幅に対する外縁減衰の終端と幅です。

[比較調査](../../../plan/research/2026-09_japanese_city_structures.md)と[仕様](../../../plan/24_japanese_urban_morphology.md)を参照。数値はゲームの調整値で、実在都市の統計値や法的規制値ではありません。

## 工業団地・混在地域・沿道の店

用途の配置は、実在10都市の用途地域と店の分布の計測値を基にしています。

- `settlements.json` の `mainEstate*` / `smallEstate*` は、市街地の縁に置く工業団地の寸法[m]と数です。都市は大1・小`smallEstateCount`、町は小1まで置きます。`estateCoreClearance` は中心街から、`estateSpacing` は団地どうし、`estateAxisClearance` は主軸の通りから空ける距離です。`estateStreetInset` より内側では横道を省き、大きな敷地にまとめます。
- `development.json` の `estateWarehousePercent` は工業団地の区画に大型倉庫を選ぶ割合です。残りは工場棟と駐車場です。
- `districtRoads.json` の `outline*` は、街の外形を地形に合わせる値です。`outlineMaximumGrade` より急な斜面と、水面から `outlineFreeboard` m 未満の低地は市街地にしません。`outlineThinningStart` から `outlineThinningEnd` の勾配では、急なほど市街地を減らします。`outlineIndent` は平地でも縁を欠く深さ、`outlineMaximumBridge` は対岸へ架ける橋の最大の長さ（m）、`outlineOppositeArea` は橋を架ける対岸の最小の広さ（ha）です。平地が `outlineMountainShare` に満たない街では、斜面も平地と同じように使います。
- `farmPocketInner` と `farmPocketOuter` は、市街地の半径の 0.5〜0.75 と、その外側に田畑を残す割合です。`farmPocketSize` は1か所のおよその大きさ（m）です。
- `mixedIndustry*` は住宅地に町工場が混ざる区域です。`Start` / `End` は市街地と同じ面積の円の半径を1とした距離、`InnerShare` はその間、`OuterShare` は外側の区域の割合、`Percent` は区域の中で工場にする割合です。
- `roadsideTradeStart` より外の幹線沿いでは、`shopRowShare` の区域に店を連ね、ほかの場所でも `roadsideShopPercent` / `roadsideParkingPercent` の割合で店と駐車場を置きます。

## 都市の規模

- `placement.json` の `largestCityScale` は最大の都市の大きさ、`citySizeExponent` は順位が下がるほど小さくする強さです。大きさは `largestCityScale × 順位^-citySizeExponent` 倍になります。
- `townSizeVariation` は町の大きさのばらつきです。0.35 なら 0.74〜1.35 倍に散らばります。

## 地形の作り方

`terrain.json` は、山脈を隆起させ、川が削り、削った土砂で低地を埋める計算の値です。谷・尾根・盆地・扇状地・平野は形を直接指定せず、この計算の結果として現れます。

- `upliftRate` は隆起の強さ、`innerUplift` / `hillUplift` / `footUplift` は主山脈を1とした内陸の山・孤立した丘・山すその強さです。`isolatedHills` は丘の数です。
- `erodibility` は川の削りやすさ、`talusSlope` は崩れずに残る斜面の最大勾配です。上げると山は低く谷は深く、下げると山は高くなります。
- `coarseSteps` / `mediumSteps` / `fineSteps` は 256m・128m・64m 間隔での計算回数です。
- `alluvial*` は堆積した土地の勾配です。流域が大きいほど緩く、`alluvialMinimumGrade` から `alluvialMaximumGrade` の間に収まります。
- `riaDepth` は山が迫る海岸で谷を海に沈める深さ[m]、`borderUplift` は川が地図の端に沿って流れるのを防ぐ端の隆起です。

## 都市の拠点施設

`landmarks.json` に高層オフィス、市役所、モール、病院、学校、地下線、ターミナル駅の調整値をまとめます。`footprint_*` / `height_*` はモデルの占有幅・高さ[m]、`*Count*` は都市あたり上限。`mallMinimumRadius` / `mallMaximumRadius` は都市半幅に対する郊外帯、`maximumRelief` は敷地内部の標高差上限[m]です。地下線は `subwayDepth` の土被りと `subwayMaximumDepth` を両方満たす場合に限ります。高層オフィスは上限の数を持たず、採算が合う形と棟数だけ建ちます。1棟の利益は「賃料 − 建設費」で、賃料は `towerRent` ×（中心からの近さ）²×（人口 / `towerRentPopulation`）の `towerRentPopulationPower` 乗を、供給した床が `towerFloorPerPerson`[m²/人]に近づくほど下げた値、建設費は 1 +（高さ / `towerCostHeight`）² です。人口は `townPopulationDensity`[人/km²]で市街地の広さから見積もります。形と高さの一覧は `Building.hpp` の `kOfficeTowerShapes` です。[仕様](../../../plan/32_urban_facilities.md)。

## 駅の高さ

駅の高さに上限はありません。`RailwayAlignment` が高さごとの費用を合計し、駅につながる全路線の縦断の費用も含めて、最も安い高さを選びます。

| 設定 | 意味 |
|---|---|
| stationClimbCost | 乗客が1m上り下りする負担。主要駅は `stationTerminalDemand` 倍 |
| stationHeightCostSquared | 高さの2乗に比例する負担。高くするほど1mあたりが重くなる |
| stationPlatformScale | ホーム部分の広い高架の費用。1線の高架に対する割合を長さに掛ける |
| stationConcourseHeight | レールの下に駅の建物を入れるのに必要な高さ[m] |
| stationOverTrackCost | 下に建物が入らず、線路の上に改札を建てる場合の追加費用 |
| stationApproachLength / stationHeightReach | 駅の前後で高さを調べる長さ、路線の費用を計算し直す範囲[m] |
| maximumGrade | 線路の最大勾配。0.025は普通鉄道の基準（1000分の25） |

## 河川の蛇行

`rivers.json` の集水格子は合流先を決め、完成する河道は格子から移動できます。水位は変形後の流路で再評価します。

| 設定 | 意味 |
|---|---|
| meanderAmplitudeWidths | 蛇行候補の最大移動量/川の全幅。近い河道と集水格子の間隔でも制限する |
| meanderWavelengthWidths | 基準波長/川の全幅。下流へ川幅が変わると波長も連続的に変わる |
| meanderMinimumWavelength | 波長の下限[m] |
| meanderGradeScale | 縦断勾配による蛇行抑制の尺度。最大勾配の制約値ではない |
| meanderSecondaryShare | 異なる尺度の変動の割合。0なら主成分のみ |
| courseBankRiseLimit | 谷底から高い場所を避ける評価尺度と、基準曲線から追加で高い地盤へ出る量の制限[m] |
| courseSearchSamples | 中心から左右それぞれに探索する候補数 |

蛇行は地形に適合する形を作るための近似です。洪水や時間経過による側岸侵食の物理計算ではありません。合流点・河口の共有と下流水位の連続を優先します。
