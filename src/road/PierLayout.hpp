#pragma once
#include "BridgeLayout.hpp"

class World;

/// @brief 高架の橋脚を、下の道路と線路を避けて配置する。
/// @details 実際の高架橋では、下の道路の建築限界の中に柱も基礎も置かず、歩道の下までにとどめる
///   （東北地方整備局 設計施工マニュアル 橋梁編 1-20）。細い道をまたぐ所は支間を少し伸ばして柱をずらし、
///   道路の真上を並んで走る所は、車道の両脇に柱を立てて梁を渡す門型にする。
///   どちらにするかは禁止条件で決めず、支間・梁の長さ・柱の位置の費用の合計が最小になる組合せを選ぶ。
namespace PierLayout
{
	/// @brief 下の路面から上梁の下面までに確保する高さ [m]。
	inline constexpr double kPortalClearance = 4.7;
	inline constexpr double kMinimumBeamDepth = .90; ///< 桁と一体の横梁に使える最小のせい [m]

	/// @brief 柱間に応じた上梁の標準のせい [m]。
	[[nodiscard]] inline double beamDepth(double width, double scale)
	{
		return Clamp(width / 9, kMinimumBeamDepth, 2.2 * scale);
	}

	/// @brief 描画と着工時に共用する上梁・橋台の範囲。左右は床版中心基準、上下は標高 [m]。
	struct Cap
	{
		double left, right, halfLength, bottom, top;
	};

	/// @brief 単柱の張出し部。梁端の下道に掛かる分は桁と一体にする。
	[[nodiscard]] inline Cap singleCap(double width, double ground, double seat, double minimum)
	{
		const double half = Max(1.8, (width - 1.) * .5);
		const double depth = Min(.95, Max(.5, seat - ground) * .2);
		const double bottom = Min(seat, Max(seat - depth, minimum));
		return { -half, half, 1., bottom, Max(seat, bottom + Min(depth, kMinimumBeamDepth)) };
	}

	/// @brief 門型の上梁。張出しと下道の建築限界を反映する。
	[[nodiscard]] inline Cap portalCap(double seatHalf, double left, double right, double scale,
		double ground, double height, double seat, double minimum)
	{
		const double extra = .8 * scale + .2;
		const double limit = Max(minimum, ground + Max(kPortalClearance, height));
		const double bottom = Min(seat, Max(seat - beamDepth(right - left, scale), limit));
		return { Min(left - extra, -seatHalf), Max(right + extra, seatHalf), .85 * scale + .1,
			bottom, Max(seat, bottom + kMinimumBeamDepth) };
	}

	/// @brief 橋端の沓座。下道が近いときは主桁側へ持ち上げる。
	[[nodiscard]] inline Cap abutmentCap(double width, double seat, double minimum)
	{
		const double half = Max(.5, (width - 1.) * .5);
		const double bottom = Min(seat, Max(seat - BridgeLayout::kAbutmentDepth, minimum));
		return { -half, half, .775, bottom, bottom + BridgeLayout::kAbutmentDepth };
	}

	/// @brief 地面に立つ柱 1 本。
	struct Column
	{
		Vec3 position;       ///< 柱の中心（高さは路面）
		double footingHalf;  ///< 基礎の半幅 [m]
	};

	/// @brief 配置の結果の集計。
	struct Summary
	{
		int edges = 0;           ///< 橋脚を置いた区間の数
		int longBridges = 0;     ///< 長径間を割り付けた橋の数
		int piers = 0;           ///< 橋脚の数
		int portals = 0;         ///< うち門型の数
		int onRoadRegular = 0;   ///< 等間隔に置いた場合に、柱が車道か線路に立つ橋脚の数
		int onRoad = 0;          ///< 配置後に、柱が車道か線路に立つ橋脚の数
		double longestSpan = 0;  ///< エッジ境界をまたぐ橋も含む最大の支間 [m]
	};

	/// @brief 床版の中心。端で車線を寄せた区間では道路の中心からずれる。
	[[nodiscard]] Vec3 deckCentre(const RoadEdge& edge, const CubicBezier& curve, float arc);

	[[nodiscard]] inline bool isPortal(const RoadObject& pier) { return pier.columnRight - pier.columnLeft > .1f; }

	/// @brief 橋脚の柱の位置。単柱なら 1 本、門型なら 2 本。
	[[nodiscard]] Array<Column> columnsOf(const RoadEdge& edge, const CubicBezier& curve, const RoadObject& pier);

	/// @brief 指定した高架の橋脚を置き直す。長径間は同じ計画の連続高架まで含める。橋脚以外の設備は残す。
	Summary place(RoadNetwork& network, const World& world, const Array<int>& edgeIds);

	/// @brief すべての高架の橋脚を置き直す。道路と線路がそろってから呼ぶ。
	Summary placeAll(RoadNetwork& network, const World& world);
}
