#pragma once
#include "SettlementPlan.hpp"
#include <functional>

/// @brief 地形に合わせた街の外形。平地に沿って広がり、急な斜面と水面を避け、広い川は橋で対岸へ渡る。
namespace TownOutline
{
	/// @brief 地区座標での地形。
	struct Terrain
	{
		std::function<double(Vec2)> height;
		std::function<double(Vec2)> water;
		std::function<bool(Vec2)> inWorld = [](Vec2) { return true; };
		Array<Line> approaches; ///< 市街地を通る既存の街道。地区座標での折れ線の各区間。
	};
	struct Result
	{
		UrbanMorphology::Footprint footprint;
		Array<Line> bridges;
		bool coreFits = false; ///< 中心街と駅のまわりが造成できるか。
		double builtShare = 0; ///< 町割の矩形のうち市街地にできる割合。
	};
	/// @brief 川と斜面を避けた外形を求める。計画は変更しない。
	Result build(const UrbanMorphology::Plan& plan, const Terrain& terrain);
	/// @brief 外形の内側の郊外に田畑を残す。工業地・中心街・橋のたもとは避ける。
	void leaveFarmland(UrbanMorphology::Plan& plan);
}
