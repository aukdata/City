#pragma once
#include "RoadTypes.hpp"

class RoadNetwork;

/// @brief 案内標識のレイアウト定数（auto-layout + WYSIWYG 変換で共有）
/// @details 板寸法、行配置、交差点図、編集プレビューで共有する。
namespace GuideSignLayout
{
	// DirectionDistance（106: 左↑ + 右に地名 km）
	namespace DirectionDistance
	{
		constexpr float ArrowColRatio   = 0.22f;   ///< 矢印カラム幅比（盤面幅に対して）
		constexpr float RowHeightM      = 0.70f;   ///< ゲーム上の1行高さ [m]
		constexpr float PaddingM        = 0.15f;   ///< 上下パディング [m]
	}
	// DirectionArrow（108: 十字）
	namespace DirectionArrow
	{
		constexpr float ArrowTopY       = 0.255f;  ///< 直進矢印の先端 Y 比
		constexpr float ArrowBotY       = 0.93f;   ///< 矢印末端 Y 比
		constexpr float UpTextCy        = 0.12f;   ///< 上部地名 Y 比
		constexpr float UpTextH         = 0.13f;   ///< 上部地名高さ比
		constexpr float  SideTextDy         = 0.205f; ///< 左右の地名の Y オフセット（アーム中心から上へ）
		constexpr float  RouteIconScale     = 0.135f; ///< 路線番号アイコンの Y 比スケール
	}
}

/// @brief 案内標識（一般道 105 / 106 / 108 / 108の2、高速道路の自由配置板面）
/// @details plan/21_guide_sign_spec.md 参照。
///   RoadSign（規制標識）とは別系統で、板サイズ可変・複数エントリを扱う。
namespace GuideSign
{
	// ===== 色定数 =====

	/// @brief 案内標識の既定背景色（国道おにぎりアイコン背景と同一の青 RGB(21,87,161)）
	/// @details App/assets/signs/guide/national_route.png の主要ピクセル色と揃えてある。
	///   色を変更するときは PNG 側も同時に更新すること。
	inline constexpr ColorF kDefaultBgColor{ 21.0 / 255.0, 87.0 / 255.0, 161.0 / 255.0, 1.0 };

	/// @brief bgColor.a がこの値を超えれば個別指定色、それ以下なら kDefaultBgColor
	inline constexpr double kBgColorAlphaEps = 0.001;

	/// @brief 個別指定色（g.bgColor）がある場合はそれ、無ければ kDefaultBgColor を返す
	inline ColorF resolveBgColor(const ColorF& specified)
	{
		return (specified.a > kBgColorAlphaEps) ? specified : kDefaultBgColor;
	}

	// ===== 寸法定数 =====

	constexpr double kTexturePxPerM = 180.0;  ///< 板面テクスチャの解像度 [px/m]（Arrow の arrowLength はこの px 単位）

	constexpr float  kPoleHeight_m     = 3.5f;   ///< ポール高さ既定値 [m]
	constexpr float  kSideMargin_m     = 0.6f;   ///< 縁石・側溝の外から柱までの距離 [m]
	constexpr double kBoardCharWidth_m = 0.45;   ///< 文字幅推定 [m/文字]
	constexpr double kBoardMinWidth_m  = 2.0;    ///< 看板最小幅 [m]

	// 自動配置パラメータ（106）
	constexpr float  kAutoPlaceArcOffset_m   = 150.0f;  ///< 交差点中心から進んだ距離の目標 [m]
	constexpr float  kOpposingGap_m          = 25.0f;   ///< 向かい合う 106 と 108の2 を道なりにずらす距離 [m]
	constexpr float  kNearestDestination_m   = 500.0f;  ///< 交差点からの最短案内距離 [m]
	constexpr double kArrowSpacing_m         = 150.0;   ///< 同じ向きの交差点案内の最小間隔 [m]
	constexpr double kDistanceSpacing_m      = 2500.0;  ///< 同じ向きの 106 の最小間隔 [m]

	// 交差点中心までのベジェ弧長。上限は国交省の設置目安、狙い値はゲーム用。
	constexpr float kJunctionDistanceLimit_m = 30.0f;
	constexpr float kArrowLimit_m = 150.0f;
	constexpr float kAdvanceLimit_m = 300.0f;
	constexpr float kAdvanceOffset_m = 250.0f;
	constexpr float  kArrowPlaceArcOffset_m  = 100.0f;  ///< 交差点手前距離 [m]
	constexpr int    kArrowMinAttachments    = 3;       ///< 交差点とみなす接続数

	// ===== 矢印形状定数 [px] =====
	constexpr double kArrowShaftWidth  = 180.0 * 0.18;   ///< シャフト幅
	constexpr double kArrowHeadWidth   = 180.0 * 0.36;   ///< 矢頭底辺幅
	constexpr double kArrowHeadHeight  = 180.0 * 0.23;   ///< 矢頭高さ

	// ===== API =====

	/// @brief 板メッシュの寸法（m 単位）
	struct BoardSize { double width; double height; };

	/// @brief 上書き指定を加味した板寸法を返す（elements の内容から推定）
	BoardSize computeBoardSizeFor(const GuideSignPlacement& g);

	/// @brief 道路に取り付ける板の寸法。自動配置の標識は、片側1車線の道では文字の小さい板（0.7倍）にする。
	BoardSize mountedBoardSize(const GuideSignPlacement& g, const RoadEdge& edge);

	/// @brief プロシージャル平面四角形のメッシュ（看板本体）
	/// @details ローカル座標: 原点=板中心、X 右・Y 上・Z 前面法線(+Z)。
	///   UV: 左上=(0,0), 右下=(1,1)。
	MeshData CreateBoardMesh(double width, double height);

	/// @brief 案内標識用ポール（2 本柱フレーム構造）を OBJ から読み込む
	/// @details 単位高さ 1.0 で設計されており、実行時に Scale(1, poleHeight, 1) で伸縮する
	///   形状詳細は chore/generate_guide_pole_obj.py と assets/signs/guide/guide_pole.obj 参照
	MeshData CreatePoleMesh(int lod = 0);

	/// @brief ポール OBJ に対応するメタデータ（assets/signs/guide/guide_pole.json）
	/// @details OBJ は実寸 [m] で設計され、スケールされない。
	///   board は看板中心のポール基底からの相対 3D オフセット。
	///
	///   座標系（ポールローカル）:
	///     X: 道路に対して横方向（車線と直交）
	///     Y: 垂直（上向き）。ポール接地 = 0
	///     Z: 道路の長手方向（driver の進行方向と逆＝手前に伸ばす軸）
	struct PoleMetadata
	{
		float offsetX = 0.0f;    ///< 看板中心の横オフセット [m]
		float offsetY = 3.3f;    ///< 看板中心の高さ [m]（接地基準）
		float offsetZ = 0.06f;   ///< 看板中心の長手方向オフセット [m]
	};

	/// @brief ポールメタデータを JSON からロードする（シングルトンキャッシュ）
	const PoleMetadata& poleMetadata();

	/// @brief 片持ち標識の、柱から板の中心までの横の距離 [m]。幅の広い板も柱に重ねない。
	double cantileverCentre(const PoleMetadata& pole, double boardWidth);

	/// @brief poleMetadata() のキャッシュを破棄（次回呼び出し時に JSON から再ロード）
	void reloadPoleMetadata();

	/// @brief 地名と距離の 1 行（km <= 0 の行は距離を表示しない）
	struct DistanceRow { String name; String reading; float km = 0; };

	/// @brief 方面及び距離（106）と同じ板面配置で行を並べる。高速道路の予告・出口標識に使う。
	Array<SignElement> BuildDistanceBoard(const Array<DistanceRow>& rows);

	/// @brief 案内標識テクスチャのピクセルサイズを決める（m 単位 → px）
	Size guideSignTexSize(double widthM, double heightM);

	/// @brief 案内標識の内容を 2D キャンバスに描画する（合成）
	/// @details 呼び出し前に ScopedRenderTarget2D 等でターゲットを設定すること。
	/// @param linearTarget 描画先が sRGB 形式で、渡した色が線形値として扱われる場合は true。
	///   板・枠・文字・国道の盾の色を線形へ戻し、実物の濃い色で見えるようにする。
	void renderContents(const GuideSignPlacement& g, const Size& texSize,
	                    const Font& fontJa, const Font& fontNum, bool linearTarget = false);

	/// @brief 交差点・既設物の占有範囲。105 の対象交差点に限り実際の切り口まで保護範囲を縮める。
	class AutoPlacementClearance
	{
	public:
		static constexpr double kJunctionClearance = 30.0;
		static constexpr double kPostRadius = 2.0;  ///< 柱と基礎の余裕 [m]
		explicit AutoPlacementClearance(const RoadNetwork& network, int ignoreManualId = -1);
		[[nodiscard]] bool allows(const Vec3& position, double furnitureRadius = 0.0,
			Optional<int> junction105 = none) const;
	private:
		struct Zone { Circle area; Optional<int> junction; double protectedRadius; };
		static constexpr double kCellSize = 128.0;
		HashTable<Point, Array<Zone>> m_cells;
		void reserve(const Vec3& center, double radius, Optional<int> junction = none);
	};

	/// @brief 幹線道路（国道・県道）の網で、地名ごとの最短経路の距離を持つ。
	/// @details 交差点のある枝が、その地名への最短経路に当たるかを判定する。どの枝にも同じ地名を出さず、
	///   遠くの市町まで案内できるようにする。案内する範囲は地名の階層で決める（都市は 100km、町は 20km、集落は 7km）。
	class DestinationRouter
	{
	public:
		struct Ahead { int destination = -1; float distance = 0; };  ///< namedDestinations の添字と道のり [m]
		explicit DestinationRouter(const RoadNetwork& network);
		/// @brief nodeId から edgeId へ進むのが最短になる地名を、近い順に返す。
		[[nodiscard]] Array<Ahead> ahead(const RoadEdge& edge, int nodeId) const;
		[[nodiscard]] static bool isTrunk(const RoadEdge& edge);
	private:
		struct Step { int edge; float distance; };
		Array<HashTable<int, Step>> m_distances;  ///< 地名ごとの、節点からの最短の流出路と道のり [m]
	};

	/// @brief 接続する主要交差点の案内標識を作る。source 指定時はその節点だけを調べる。
	Array<GuideSignPlacement> InferAutoForEdge(const RoadEdge& edge, const RoadNetwork& network, const AutoPlacementClearance* clearance = nullptr,
		const DestinationRouter* router = nullptr, Optional<int> source = none);
}
