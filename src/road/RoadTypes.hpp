#pragma once
#include "../time/GameClock.hpp"
#include "RoadEnums.hpp"
#include "RailProfile.hpp"
#include "RoadPartTypes.hpp"
#include "BezierUtil.hpp"
#include <memory>
#include <variant>

// ===== 高架関連定数 =====

/// @brief 路面リフト（地形高さから路面までのオフセット）[m]
constexpr double kRoadSurfaceLift     = 0.006;
/// @brief 路面ライン描画用リフト（路面よりわずかに上）[m]
constexpr double kRoadLineLift        = 0.026;
/// @brief 高架自動判定の閾値（ノードYと地形高の差）[m]
constexpr double kElevationThreshold  = 0.5;

// ===== 列挙型 =====

/// @brief 運用状態: 現在の交通への供用状態（頻繁に変化）
enum class OpState : uint8
{
	Open,        ///< 供用中
	Provisional, ///< 暫定供用
	Closed,      ///< 閉鎖
	Reserved,    ///< 将来供用のため確保
};

/// @brief 向き
enum class LaneDir : uint8
{
	Forward,   ///< A → B
	Backward,  ///< B → A
};

/// @brief 機能種別
enum class LaneType : uint8
{
	Normal,
	Overtaking,
	Acceleration,
	Deceleration,
	TurnLeft,
	TurnRight,
	Bus,
	ParkingBay,
	EmergencyStop,
	KeepOut,        ///< 立入り禁止部分（規制標示101・ゼブラゾーン）
	TrafficIsland,  ///< 導流帯（指示標示208の2・分岐合流鼻の縞模様）
	Rail,           ///< 軌道。自動車は進入できない。
};

/// @brief 同じ路盤に属していても、経路は交通手段ごとに分離する。
enum class TransportMode : uint8 { Road, Rail };

/// @brief 区画線種別
enum class LineType : uint8
{
	None,           ///< 線なし
	SolidWhite,     ///< 白実線（車線変更禁止）
	DashedWhite,    ///< 白破線（車線変更可）
	SolidYellow,    ///< 黄実線（追い越し禁止）
	DoubleYellow,   ///< 黄二重線
	DashedWhiteThick, ///< 白の太い破線（本線と加速・減速車線の境界。幅 45cm・線 3m・間隔 3m）
};

/// @brief ノード種別
enum class NodeType : uint8
{
	Endpoint,      ///< 端点（1本接続）
	Joint,         ///< 継ぎ目（2本接続）
	Intersection,  ///< 交差点（3本以上、isThrough なし）
	Diverge,       ///< 分岐合流（3本以上、isThrough 2本）
};

/// @brief ノードでの遷移方式（Joint 時のみ有効）
/// @details 17_road_node_spec.md 参照
enum class NodeTransition : uint8
{
	Blend,    ///< 部品を滑らかにモーフィング（車線減少・幅変化）
	Abrupt,   ///< ノード中心で不連続に切替（延伸端・道路種別境界）
};

/// @brief エッジ単位の交通規制
enum class TrafficControl : uint8
{
	None,    ///< 規制なし（減速せず通過）
	Yield,   ///< 譲れ（非優先道路側: 交差車両がいれば減速/停止）
	Stop,    ///< 一時停止（必ず一旦停止してから発進）
	Signal,  ///< 信号機制御
};

/// @brief エッジのノードへの接続情報
/// @details 17_road_node_spec.md 参照
struct EdgeAttachment
{
	int   edgeId = -1;
	float lateralOffset = 0.0f;  ///< ノード中心からの横方向オフセット [m]（エッジ外向き接線に対して右が正）
	bool  isThrough = false;     ///< Diverge ノード専用: 本線エッジなら true
	TrafficControl control = TrafficControl::None;  ///< この方向の交通規制
};

/// @brief 道路種別
enum class RoadType : uint8
{
	LocalRoad,    ///< 一般道（市道・町道）
	Arterial,     ///< 幹線道路（国道・県道）
	Expressway,   ///< 高速道路（自動車専用道）
	Highway,      ///< 有料道路
};

/// @brief エッジ状態
enum class EdgeState : uint8
{
	Existing,
	Planned,
	UnderConstruction,
	Open,
	Closed,
};

/// @brief 道路計画の状態
enum class PlanState : uint8
{
	Planning,
	Approved,
	UnderConstruction,
	Complete,
};

// ===== RoadSign（標識） =====

/// @brief 道交法上の標識分類
/// @details 道路標識、区画線及び道路標示に関する命令（昭和35年総理府建設省令3号）に準拠。
enum class RoadSignCategory : uint8
{
	Regulatory,   ///< 規制標識（赤円・逆三角 等／禁止・規制）
	Warning,      ///< 警戒標識（黄ひし形／危険予告）
	Instruction,  ///< 指示標識（青角丸四角／通行方法の指示）
	Guide,        ///< 案内標識（緑/青長方形・おにぎり／方面案内）
	Auxiliary,    ///< 補助標識（白長方形／本標識の補足）
};

/// @brief 道路標識の種別
/// @details 詳細は plan/07_road_lane_spec.md §11、API は RoadSign.hpp 参照。
///   各種別は RoadSign::visualOf(type) で (category, 形状OBJ, テクスチャ) に解決される。
enum class RoadSignType : uint8
{
	None,
	Stop,           ///< 一時停止（規制・逆三角・330）
	Yield,          ///< 徐行（規制・逆三角・329）
	SpeedLimit,               ///< 最高速度（規制・赤円・323）
	NoEntry,                  ///< 車両進入禁止（規制・赤円・303）
	OneWay,                   ///< 一方通行（規制・青矩形・326）
	NationalRoute,            ///< 一般国道標識（案内・おにぎり・118）— route 由来の動的生成
	DirectionalRestriction,   ///< 指定方向外進行禁止（規制・青円・311）
	CurveWarning,              ///< 左右の屈曲あり（警戒・黄菱形・202）
	PrefectureRoute,           ///< 都道府県道番号（六角形・118の2）
	RoadName,                  ///< 道路の通称名（119）
	Municipality,              ///< 市町村境界（101）
	SteepGrade,                ///< 上り・下り急勾配（212の3・212の4）
	NarrowRoad,                ///< 幅員減少（212）
	LaneReduction,             ///< 車線数減少（登坂車線・付加車線の終わり）
	ClimbingLane,              ///< 登坂車線（指示・青地の補助板）
};

/// @brief 道路標示の種類
/// @details 自動生成標示と手動上書き標示の共通分類。
enum class RoadMarkingKind : uint8
{
	LaneLine = 0,
	StopLine = 1,
	Crosswalk = 2,
	DirectionArrow = 3,
	KeepOut = 4,
	ZebraZone = 5,
};

/// @brief 道路標示の適用範囲
enum class RoadMarkingScope : uint8
{
	Edge = 0,
	Node = 1,
};

/// @brief 自動標示への手動上書き方法
enum class RoadMarkingOverrideMode : uint8
{
	Add = 0,
	Replace = 1,
	Suppress = 2,
};

/// @brief ノード内の区画線の端。接続する道路の切り口（cutoff）での横位置。
struct NodeLineEnd
{
	int   edgeId  = -1;
	float lateral = 0.0f; ///< 道路中心からの横位置 [m]（その道路の A→B 向きで右が正。車線の offset と同じ座標）
};

/// @brief ノード内に引く区画線（2 本の道路の切り口を結ぶ曲線）。
struct NodeMarkingLine
{
	NodeLineEnd from, to;
	LineType    type = LineType::SolidWhite;
};

/// @brief 導流帯の塗り方。
enum class NodeZonePattern : uint8
{
	Zebra,   ///< 斜線（ゼブラ）
	Chevron, ///< V 字が連なる形（シェブロン）。V の先は 2 本の線が交わる側（分岐の鼻）を向く
};

/// @brief ノード内の導流帯。2 本の区画線（左右の縁）の間を縞で塗る。
struct NodeMarkingZone
{
	int             leftLine  = -1; ///< 同じ配置配列の区画線の通し番号
	int             rightLine = -1;
	NodeZonePattern pattern   = NodeZonePattern::Chevron;
};

/// @brief 通常の寸法指定と、道路・施設の形状から組み立てる標示を区別する。
enum class MarkingForm : uint8
{
	Standard,
	LaneDropArrow,    ///< 通常車線の減少を予告する傾いた直線矢印（加速車線には置かない）
	StopWithNotice,   ///< 停止線と手前の「止まれ」
	DiagonalCrossing, ///< 横断口を結ぶ斜め横断
	Joint,            ///< 断面の変化に合わせてつなぐ区画線
	Through,          ///< 優先道路の両端をつなぐ区画線
	StreetGuidance,   ///< 旋回軌跡と横断口で決まる交差点内の誘導標示
	RampEnd,          ///< ランプ端の舗装に合わせる外側線
	FacilityStroke,   ///< 施設原点からの縦横距離、長さ、幅、角度で指定する線分
};

/// @brief エッジ始点を基準とする破線。phase は道路列の累積弧長を周期で割った余り [m]。
struct MarkingDash
{
	float stroke=0, gap=0, phase=0;
};

/// @brief 道路・交差点・高速道路施設で共用する標示の配置。
struct RoadMarkingPlacement
{
	int id = -1;
	RoadMarkingKind kind = RoadMarkingKind::LaneLine;
	RoadMarkingScope scope = RoadMarkingScope::Edge;
	RoadMarkingOverrideMode overrideMode = RoadMarkingOverrideMode::Add;
	int edgeId = -1;
	int nodeId = -1;
	int nodeEndId = -1;
	float arcOffset = 0.0f;
	float lateralCenter = 0.0f;
	float width = 0.0f;
	float length = 0.0f;
	float angleOffset = 0.0f;
	bool autoGenerated = true;

	// 自動生成時だけ使う幾何情報。手動標示の保存形式には含めない。
	LineType boundaryType = LineType::None; ///< 共有境界の両側から決めた線種
	float lateralEnd = 0.0f;               ///< 区画線の B 端の横位置 [m]（lateralCenter は A 端）
	bool opposingTraffic = false;          ///< 対向車線を分ける境界か
	int laneIndex = -1;                    ///< 矢印が示す流入車線
	/// @brief 曲線・導流帯は端点と境界参照を保持し、描画時に舗装に合わせる。
	std::variant<MarkingForm,MarkingDash,NodeMarkingLine,NodeMarkingZone> shape = MarkingForm::Standard;
	bool hasForm(MarkingForm form) const
	{
		const auto* value=std::get_if<MarkingForm>(&shape);
		return value && *value==form;
	}
};
/// @brief 道路標識の配置情報（RoadEdge.signs に格納）
struct RoadSignPlacement
{
	RoadSignType type          = RoadSignType::None;
	int          nodeEndId     = -1;     ///< edge.nodeA か edge.nodeB のどちらか
	float        arcOffset     = 0.0f;   ///< nodeEnd 端からの追加弧長 [m]（0=cutoff 位置）
	float        lateralOffset = 0.0f;   ///< 道路中心からの横方向 [m]（負=左 in A→B 方向）
	float        poleHeight    = 2.5f;   ///< ポール高さ [m]
	float        yawOffset     = 0.0f;   ///< 看板の向き調整 [rad]
	int          auxValue      = 0;      ///< SpeedLimit の速度値など
	bool         autoGenerated = true;   ///< 自動生成エントリか手動配置か
};

// ===== GuideSign（案内標識: 方面系） =====

/// @brief 案内標識の種別（方面系）
/// @details 詳細は plan/21_guide_sign_spec.md
enum class GuideSignKind : uint8
{
	DirectionDistance,   ///< 106: 矢印 + (地名, 距離km) × 1〜3
	DirectionArrow,      ///< 108の2: 交差点の方面・方向
	JunctionDistance,    ///< 105: 方向別の地名・距離（既存の保存値 0, 1 を維持）
	Advance,             ///< 108: 交差点までの距離を併記する予告
};

/// @brief 看板要素の種別
enum class SignElementKind : uint8
{
	Text,         ///< テキスト（地名 + ローマ字）
	Arrow,        ///< 矢印（回転角度で方向指定）
	ArrowNoHead,  ///< 矢頭なし矢印シャフト（丁字路の直進軸に使用）
	RouteNumber,  ///< 国道番号アイコン（おにぎり型テクスチャ＋番号）value に番号を格納
	DestName,     ///< 地名＋読み（左寄せ）
	DestDistance, ///< 距離数字のみ表示、地名は参照保持
	Panel,        ///< 角丸の板（地色 fill・縁/文字色 ink・文字 text）。番号枠・路線名・区分線に使う
	Icon,         ///< 休憩施設のマーク。text は parking / fuel / meal / cup / info / auxiliary（減速車線の形）、scale は盤面高さに対する高さ、fill は抜きの色
	PrefectureRouteNumber, ///< 都道府県道番号（六角形）。value に登録番号を格納
};

struct SignElement
{
	SignElementKind kind  = SignElementKind::Text;
	float posX   = 0.5f;  ///< 正規化 X 座標 [0-1]（盤面左端=0, 右端=1）
	float posY   = 0.5f;  ///< 正規化 Y 座標 [0-1]（盤面上端=0, 下端=1）
	// Text 用
	float scale  = 1.0f;  ///< フォントサイズ倍率（1.0 = デフォルト）
	String text;           ///< 表示テキスト（地名等）
	String reading;        ///< ローマ字（空なら非表示）
	// Arrow 用
	float arrowAngle  = 0.0f;  ///< 矢印回転角 [度]（0=↑, 任意角度可）
	float arrowLength = 0.0f;  ///< 矢印全長 [px]（始点から矢頭先端まで）
	float value       = 0.0f;  ///< DestDistance: km 値。Panel: 角の丸み（短辺に対する比）
	// Panel 用（Text・Arrow も ink で色を変えられる）
	float boxW = 0.0f;         ///< 板の幅（盤面幅に対する比）。Text / DestName では正のとき最大幅
	float boxH = 0.0f;         ///< 板の高さ（盤面高さに対する比）。Text では読みの字高の比（0 なら 0.42）
	ColorF ink{ 1, 1, 1, 1 };  ///< 文字・矢印・縁の色
	ColorF fill{ 0, 0, 0, 0 }; ///< Panel の地色（alpha 0 なら塗らず ink の縁だけ）
	float align = 0.5f;        ///< Text の横位置合わせ（0 = posX が左端、0.5 = 中央、1 = 右端）
};

/// @brief 案内標識配置情報（RoadNetwork::m_guideSigns で集中管理、id で紐付け）
struct GuideSignPlacement
{
	int                   id            = -1;    ///< ネットワーク内で一意の ID
	int                   parentEdgeId  = -1;    ///< 親エッジ ID（エッジ削除時に連動）
	GuideSignKind         kind          = GuideSignKind::DirectionDistance;
	int                   nodeEndId     = -1;    ///< 出発側の基準ノード。車両はこの端から反対端へ進む
	float                 arcOffset     = 0.0f;  ///< nodeEnd 端からの内側距離 [m]
	float                 lateralOffset = 0.0f;  ///< 道路中心からの横方向 [m]
	float                 poleHeight    = 3.5f;  ///< ポール高さ [m]（現在は guide_pole.json の値で上書き、UI 非編集）
	bool                  autoGenerated = true;  ///< 自動推論 / 手動上書き
	int                   sourceNodeId  = -1;    ///< 自動生成の起点交差点ノードID（手動配置は -1）

	// ── 自由度フィールド（上書き。0/空 = 自動計算 / デフォルト使用）──
	float                 widthOverride  = 0.0f; ///< 板幅 [m]（0=自動）
	float                 heightOverride = 0.0f; ///< 板高 [m]（0=自動）
	ColorF                bgColor       { 21.0 / 255.0, 87.0 / 255.0, 161.0 / 255.0, 1.0 }; ///< 背景色。デフォルトは national_route.png 背景と同じ青。alpha=0 なら描画時にデフォルト青にフォールバック
	bool                  showReading   = true;  ///< 下段にローマ字を表示するか
	/// @brief 門型の支柱で車道の上に掲げる（高速道路の予告・分岐の標識）。lateralOffset は板の中心。
	bool                  overhead      = false;
	float                 gantryLeft    = 0.0f;  ///< 門型の左の柱の横位置 [m]（overhead で左右とも 0 なら柱を描かず、隣の板の門型に掛ける）
	float                 gantryRight   = 0.0f;  ///< 門型の右の柱の横位置 [m]
	float                 lift          = 0.0f;  ///< 板を標準の高さから上へずらす量 [m]（JCT の名称板、縦に並べる距離標識）
	/// @brief 同じ位置の片持ち標識の柱に掛け、自分の柱を持たない板。lateralOffset は板の中心。
	bool                  bracket       = false;

	/// @brief 看板要素（自由配置）。InferAutoForEdge も含めて常にここから描画する。
	Array<SignElement>    elements;
};

// ===== RoadRoute（道路路線） =====

/// @brief 道路路線の種別
/// @details 詳細は plan/22_road_route_spec.md 参照
enum class RoadRouteKind : uint8
{
	Expressway,       ///< 高速自動車国道 (例: 中央自動車道)
	NationalRoute,    ///< 一般国道 (例: 国道19号)
	PrefectureRoute,  ///< 都道府県道 (例: 県道100号)
	CityRoute,        ///< 市町村道
	Named,            ///< 通称 (例: 青山通り)
};

/// @brief 道路路線データ
/// @details 複数の RoadEdge を順序付きで束ねる。1 エッジが複数 route に所属可。
struct RoadRoute
{
	int              id         = -1;
	RoadRouteKind    kind       = RoadRouteKind::Named;
	String           name;                 ///< 正式名称 ("国道19号" 等)
	int              number     = 0;       ///< 番号 (1〜400, 0=無番号)
	Array<int>       edgeIds;               ///< 構成エッジ (起点→終点)
	ColorF           color{ 0.5 };          ///< 表示色
};

// ===== Lane =====

/// @brief 車線データ
struct Lane
{
	// --- 幾何（A端・B端で異なる位置 → テーパー車線対応） ---
	float   offsetA_L = 0.0f;              ///< A端: 道路中心からの左端 [m]
	float   offsetA_R = 0.0f;              ///< A端: 道路中心からの右端 [m]
	float   offsetB_L = 0.0f;              ///< B端: 道路中心からの左端 [m]
	float   offsetB_R = 0.0f;              ///< B端: 道路中心からの右端 [m]

	// --- 運用 ---
	LaneDir   dir = LaneDir::Forward;      ///< 走行方向
	OpState   op  = OpState::Open;         ///< 供用状態

	// --- 車線変更 ---
	bool      canChangeLaneLeft  = false;  ///< 左隣の車線への変更が可能か
	bool      canChangeLaneRight = false;  ///< 右隣の車線への変更が可能か

	// --- 区画線 ---
	LineType  lineLeft  = LineType::None;  ///< 左側の区画線種別
	LineType  lineRight = LineType::None;  ///< 右側の区画線種別

	// --- ゲームプレイ ---
	float     nominalWidth = 3.5f;         ///< 公称幅 [m]（容量計算・UI表示用）
	LaneType  type = LaneType::Normal;     ///< 機能種別

	bool bidirectional = false; ///< 単線・留置線だけ両方向を許可する。
	SleeperMaterial sleeper = SleeperMaterial::Concrete; ///< 軌道の枕木材質
	RailCondition railCondition = RailCondition::Standard; ///< 軌道の外観。閉塞・通行状態とは独立。
	int reservedBy = -1; ///< 軌道の列車予約。実行時のみ保持し、保存しない。

	/// @brief 路盤の材質と独立して走行資格を判定する。
	[[nodiscard]] bool allows(TransportMode mode) const { return (type == LaneType::Rail) == (mode == TransportMode::Rail); }

	/// @brief A端・B端の中心オフセットを弧長割合 ft で補間した値を返す
	/// @param ft  0.0 = A端, 1.0 = B端（bez.totalLength > 0 なら arc / totalLength）
	/// @return 道路中心からの横方向オフセット [m]（右が正）
	float centerAt(float ft) const
	{
		const float cA = (offsetA_L + offsetA_R) * 0.5f;
		const float cB = (offsetB_L + offsetB_R) * 0.5f;
		return cA + (cB - cA) * ft;
	}
};


// ===== TempOp =====

/// @brief TempOp による個別車線の運用上書き
struct LaneOpOverride
{
	int     laneIndex;
	LaneDir newDir;
	OpState newOp;
};

/// @brief 一時的な運用変更の種別
enum class TempOpKind : uint8
{
	Construction,   ///< 工事（CrossingClose > Construction > Event の優先度）
	CrossingClose,  ///< 踏切閉鎖
	Event,          ///< 祭り・交通規制など
};

/// @brief 一時的な運用変更
struct TempOp
{
	TempOpKind            kind;
	Array<LaneOpOverride> overrides;
	GameTime              start = 0.0;
	GameTime              end   = 0.0;
	String                reason;
};

// ===== PlannedChange =====

/// @brief 将来の計画的変化における部品の変更仕様
struct PartChange
{
	int                  partIndex;
	Optional<BuildState> newBuild;
};

/// @brief 将来の計画的変化における車線の変更仕様
struct LaneChange
{
	int                  laneIndex;
	Optional<LaneDir>    newDir;
	Optional<OpState>    newOp;
};

/// @brief PlannedChange の発動トリガー
enum class Trigger : uint8
{
	OnConstruction,
	OnOpen,
};

/// @brief 将来の計画的変化
struct PlannedChange
{
	int                planId;
	Trigger            trigger;
	Array<PartChange>  partChanges;
	Array<LaneChange>  laneChanges;
};

// ===== RoadEdge =====

/// @brief 道路エッジ（ベジェ曲線の道路区間）
struct RoadEdge
{
	int       id       = -1;
	int       nodeA    = -1;
	int       nodeB    = -1;
	Vec3      ctrlA;                          ///< ベジェ制御点A
	Vec3      ctrlB;                          ///< ベジェ制御点B
	RoadType  roadType  = RoadType::LocalRoad;
	float     speedLimit = 60.0f;            ///< 制限速度 [km/h]
	float     length     = 0.0f;            ///< 弧長 [m]
	int       planId     = -1;              ///< 所属 RoadPlan（-1 = 既存道路）
	bool electrified = true; ///< 軌道の電化状態。
	bool depotTrack = false; ///< 車庫への引込線・留置線。
	int occupiedBy = -1; ///< 単線の占有表示。複線は各 Lane::reservedBy を使う。
	[[nodiscard]] bool isValid() const { return id >= 0; }
	[[nodiscard]] bool hasRailLanes() const { return lanes.any([](const Lane& lane) { return lane.type == LaneType::Rail; }); }
	[[nodiscard]] bool hasRoadLanes() const { return lanes.any([](const Lane& lane) { return lane.allows(TransportMode::Road); }); }

	/// @brief nodeA 端でのカットオフ量 [m]（描画メッシュをノード手前で切る距離）
	/// @note RoadNetwork::updateNodeCutoffs() で自動計算される。0 = カットなし（端点）
	float     cutoffA   = 0.0f;
	/// @brief nodeB 端でのカットオフ量 [m]
	float     cutoffB   = 0.0f;

	/// @brief 物理構造（道路部品の配列、左端から右端の順）
	Array<RoadPart>      parts;

	Array<Lane>          lanes;
	Array<TempOp>        tempOps;
	Array<PlannedChange> planned;
	Array<Array<int>>    laneVehicles;      ///< 車線ごとの vehicleId リスト
	/// @brief 生成・道路編集で確定した縦断標示。破線の続く道路・車線増減のある道路だけ保持する。
	std::shared_ptr<const Array<RoadMarkingPlacement>> laneMarkings;
	Array<RoadSignPlacement> signs;         ///< 標識配置（plan/07_road_lane_spec.md §11）
	/// @note 案内標識（GuideSignPlacement）は RoadNetwork::m_guideSigns で集中管理し、
	///   parentEdgeId で紐付ける（plan/21_guide_sign_spec.md）

	/// @brief このエッジが所属する RoadRoute の ID 列（逆引きキャッシュ）
	/// @details 永続化しない。ロード時に RoadNetwork::rebuildEdgeRouteIndex() で再構築される。
	///   canonical は RoadRoute::edgeIds。plan/22_road_route_spec.md §1 参照。
	Array<int>           routeIds;

	EdgeState edgeState             = EdgeState::Open;
	double    constructionStartTime = 0.0;  ///< UnderConstruction になった時刻 [ゲーム秒]
	float     congestion = 0.0f;

	bool      farmAccess = false; ///< 車で通行できる農道。農地の接道と生成で共有する。
	bool      leveeRoad = false; ///< 川沿いの堤防上を走る生成道路。
	bool      designGrade = false; ///< 地上区間も整地前に決めた設計縦断を保持する
	[[nodiscard]] bool usesDesignHeight() const { return useElevation || designGrade; }

	/// @brief 工費・工期を見積もる換算延長 [m]。トンネルと高架の係数を共用する。
	[[nodiscard]] double constructionEquivalentLength() const
	{
		constexpr float kTunnelFactor = 6.0f;
		constexpr float kElevatedFactor = 3.0f;
		return length * (tunnel ? kTunnelFactor : useElevation ? kElevatedFactor : 1.0f);
	}
	bool      tunnel = false; ///< 地中区間を含む設計縦断
	bool      useElevation = false;  ///< true: ベジェ Y を路面高さとして使用（高架・トンネル）

	// 経路探索サポート（Phase 2 で使用）
	int borderNodeA = -1;
	int borderNodeB = -1;

	/// @brief TempOp を適用した有効な車線状態を返す
	/// @param i     車線インデックス
	/// @param now   現在のゲーム時刻
	Lane effectiveLane(int i, GameTime now) const
	{
		Lane L = lanes[i];
		// 優先度順にソート: CrossingClose < Construction < Event（値が小さいほど優先）
		auto ops = tempOps;
		ops.sort_by([](const TempOp& a, const TempOp& b)
		{
			// CrossingClose=1 > Construction=0 > Event=2
			// 優先度: CrossingClose > Construction > Event
			const auto priority = [](TempOpKind k) -> int
			{
				switch (k)
				{
				case TempOpKind::CrossingClose: return 0;
				case TempOpKind::Construction:  return 1;
				case TempOpKind::Event:         return 2;
				}
				return 3;
			};
			return priority(a.kind) < priority(b.kind);
		});
		for (const auto& op : ops)
		{
			if (op.start <= now && now <= op.end)
			{
				for (const auto& ov : op.overrides)
				{
					if (ov.laneIndex == i)
					{
						L.dir = ov.newDir;
						L.op  = ov.newOp;
					}
				}
			}
		}
		return L;
	}

	/// @brief 車と列車が共用する方向・開閉・路盤の判定。予約は運行側で別に調べる。
	[[nodiscard]] bool laneOpenFor(int index, LaneDir dir, GameTime now, TransportMode mode) const
	{
		if (edgeState != EdgeState::Open && edgeState != EdgeState::Existing) { return false; }
		if (index < 0 || index >= static_cast<int>(lanes.size())) { return false; }
		const Lane lane = tempOps.isEmpty() ? lanes[index] : effectiveLane(index, now);
		return lane.allows(mode) && isRoadbedBuilt() && (lane.op == OpState::Open || lane.op == OpState::Provisional)
			&& (lane.dir == dir || lane.bidirectional);
	}

	/// @brief 指定方向の走行可能な車線インデックス一覧を返す
	Array<int> openLanes(LaneDir dir, GameTime now, TransportMode mode = TransportMode::Road) const
	{
		Array<int> result;
		if (edgeState != EdgeState::Open && edgeState != EdgeState::Existing) { return result; }
		for (int i = 0; i < static_cast<int>(lanes.size()); ++i)
		{
			if (laneOpenFor(i, dir, now, mode)) { result << i; }
		}
		return result;
	}

	/// @brief 道路の構造幅を返す [m]（沿道反復オブジェクトは含めない）
	float totalWidth() const
	{
		float minOff = 1e9f, maxOff = -1e9f;
		for (const auto& p : parts)
		{
			if (p.placement != RoadPartPlacement::Strip || p.envelopeRole != RoadPartEnvelopeRole::Structural)
			{
				continue;
			}
			minOff = Min(minOff, p.offsetL());
			maxOff = Max(maxOff, p.offsetR());
		}
		return (minOff < maxOff) ? (maxOff - minOff) : 0.0f;
	}

	/// @brief 弧長割合 ft（0 = A 端、1 = B 端）での構造の左端・右端 [m]（右が正）。
	/// @details 端で車線を横へ寄せた区間（ランプの端など）や片側に中央分離帯を持つ車道では、構造の中心が道路中心からずれる。
	///   橋脚・桁はこの範囲の中心に置く。
	std::pair<float, float> structuralSpanAt(float ft) const
	{
		float minOff = 1e9f, maxOff = -1e9f;
		for (const auto& p : parts)
		{
			if (p.placement != RoadPartPlacement::Strip || p.envelopeRole != RoadPartEnvelopeRole::Structural) { continue; }
			minOff = Min(minOff, p.offsetA_L + (p.offsetB_L - p.offsetA_L) * ft);
			maxOff = Max(maxOff, p.offsetA_R + (p.offsetB_R - p.offsetA_R) * ft);
		}
		if (minOff >= maxOff) { const float half = totalWidth() * .5f; return { -half, half }; }
		return { minOff, maxOff };
	}

	/// @brief 路盤パーツが建設済みかどうか
	[[nodiscard]]
	bool isRoadbedBuilt() const
	{
		for (const auto& part : parts)
		{
			if (part.type == RoadPartType::Roadbed && part.build == BuildState::Built)
				return true;
		}
		return false;
	}
};

/// @brief 車線が走行可能か（新シグネチャ: RoadEdge + 車線インデックス）
/// @details 路盤パーツの BuildState + 車線の OpState で判定
inline bool isPassable(const RoadEdge& edge, int laneIndex, TransportMode mode = TransportMode::Road)
{
	if (laneIndex < 0 || laneIndex >= static_cast<int>(edge.lanes.size()))
		return false;
	const auto& lane = edge.lanes[laneIndex];
	return lane.allows(mode) && (edge.edgeState == EdgeState::Open || edge.edgeState == EdgeState::Existing) && edge.isRoadbedBuilt()
		&& (lane.op == OpState::Open || lane.op == OpState::Provisional);
}

// ===== LaneConnection =====

/// @brief 交差点内の車線接続（旋回パス）
/// @details 19_vehicle_movement_spec.md 参照
struct LaneConnection
{
	int         id            = -1;
	int         fromEdgeId    = -1;
	int         fromLaneIndex = 0;
	int         toEdgeId      = -1;
	int         toLaneIndex   = 0;
	CubicBezier path;              ///< 交差点内の旋回ベジェ曲線
};

// ===== 信号配置 =====

/// @brief 信号フェーズ（永続化用）
struct SignalPhaseDef
{
	float      duration = 30.0f;   ///< フェーズ持続時間 [ゲーム秒]
	Array<int> greenConnectionIds; ///< このフェーズで青になる LaneConnection の ID リスト
};

/// @brief 全車停止中に許可する横断。通常制御では既存の車両現示に従う。
enum class PedestrianControl : uint8
{
	Concurrent, Exclusive, DiagonalA, DiagonalB, BothDiagonals
};

/// @brief ノードに設置された信号機の配置情報
struct SignalPlacement
{
	String signalDefId;          ///< SignalRegistry の定義 ID
	float yawOffset = 0.0f;      ///< Y 軸回転オフセット [rad]
	/// @brief ユーザー定義の信号フェーズ（空なら自動生成）
	Array<SignalPhaseDef> phases;
	PedestrianControl pedestrianControl = PedestrianControl::Concurrent; ///< 車両の全赤フェーズから独立した歩行者制御。
};

// ===== ノード内の区画線（交差点・分合流部） =====

// ===== RoadNode =====

/// @brief 道路ノード（端点・継ぎ目・交差点・分岐合流）
/// @details 17_road_node_spec.md 参照
struct RoadNode
{
	int                    id = -1;
	Vec3                   position;
	NodeType               type       = NodeType::Endpoint;
	NodeTransition         transition = NodeTransition::Blend;
	Array<EdgeAttachment>  attachments;
	Array<LaneConnection>  laneConnections;  ///< 交差点の車線接続リスト
	int                    nextConnectionId = 0;

	/// @brief 信号機の配置情報（none = 信号なし）
	Optional<SignalPlacement> signalPlacement;

	/// @brief 自動では未確保。手動設定だけを共有し、編集時は配列ごと差し替える。空配列は明示的な無標示。
	std::shared_ptr<const Array<RoadMarkingPlacement>> customMarkings;

	/// @brief 接続エッジ ID 一覧を返す（旧 edgeIds 互換）
	[[nodiscard]] Array<int> edgeIds() const
	{
		Array<int> ids;
		ids.reserve(attachments.size());
		for (const auto& a : attachments) ids << a.edgeId;
		return ids;
	}

	/// @brief エッジを追加する
	void addEdge(int edgeId)
	{
		attachments << EdgeAttachment{ edgeId };
	}

	/// @brief エッジを削除する
	void removeEdge(int edgeId)
	{
		attachments.remove_if([edgeId](const EdgeAttachment& a) { return a.edgeId == edgeId; });
	}

	/// @brief 指定エッジの接続情報を取得する（なければ nullptr）
	[[nodiscard]] EdgeAttachment* getAttachment(int edgeId)
	{
		for (auto& a : attachments)
			if (a.edgeId == edgeId) return &a;
		return nullptr;
	}
	[[nodiscard]] const EdgeAttachment* getAttachment(int edgeId) const
	{
		for (const auto& a : attachments)
			if (a.edgeId == edgeId) return &a;
		return nullptr;
	}
};

// ===== RoadPlan =====

/// @brief 道路計画
struct RoadPlan
{
	int        id = -1;
	String     name;
	String     routeName;
	int        routeId = -1;
	String     originName;
	String     destName;
	RoadType   roadType  = RoadType::LocalRoad;
	Array<int> edgeIds;
	Array<Vec3> viaPoints;
	float      totalCost   = 0.0f;
	float      totalLength = 0.0f;         ///< 総延長 [km]
	PlanState  state = PlanState::Planning;

	Optional<GameTime> constructionStart;
	double     constructionDuration = 0.0;  ///< 工期 [ゲーム秒]
	Optional<GameTime> completionDate;
};
