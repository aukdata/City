#pragma once
#include <Siv3D.hpp>
#include "../gen/TerrainType.hpp"
#include <functional>
#include <memory>

/// @brief 地殻の隆起・河川の侵食・土砂の堆積から広域の地形を作る。
/// @remark 山は雁行する山塊の隆起を川が刻んだ形、平野と盆地は低い所を土砂が埋めた形になる。
namespace TerrainErosion
{
	/// @brief 地図全体の配置。座標は地図の角を原点とする m。
	struct Region
	{
		uint64 seed = 0;
		double width = 0, depth = 0;
		Vec2 inlandAxis{ 1, 0 }; ///< 海から内陸へ向く単位ベクトル。
		double mainAxis = 0; ///< 湾の奥と本流が並ぶ、海岸沿いの座標（m、地図中央が0）。
		std::function<double(Vec2)> inland; ///< 海岸線から陸側への距離（m）。海では負。
	};

	/// @brief 山塊。楕円に近い範囲を隆起させる。
	struct Range
	{
		Vec2 center, direction;
		double length = 0, width = 0; ///< 中心から端までの長さ（m）。
		double uplift = 0; ///< 最も高い山塊を1とした隆起の速さ。
		double skew = 0; ///< 片側だけ急な、傾いた山塊にする量。
	};

	/// @brief 計算に使う点の並び。広域地形の格子と同じ間隔で返す。
	struct Result
	{
		Array<Headwater> headwaters; ///< 谷を削った流域から選んだ源流。
		Grid<float> height; ///< 標高（m）。海は0。
		Grid<float> relief; ///< 周囲との高低差（m）。山地で大きく、平野では0に近い。
		int uplifted = 0, eroded = 0, deposited = 0; ///< 格子点の数。
		double upliftMetres = 0, erosionMetres = 0, depositionMetres = 0; ///< 格子点ごとの厚さの合計。
	};

	/// @brief 内陸の盆地の中心。
	Vec2 basinCenter(const Region& region);
	/// @brief 主山脈、内陸の山地、両脇で海へ迫る山地、平野に残る独立した山。
	Array<Range> layoutRanges(const Region& region);
	/// @brief 地形を計算する。同じ配置と設定で続けて呼ぶと、前回の結果を返す。
	std::shared_ptr<const Result> evolve(const Region& region, Size samples);
}
