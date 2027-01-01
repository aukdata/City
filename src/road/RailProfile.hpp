#pragma once
#include <Siv3D.hpp>

/// @brief 路盤に実際に並べる軌道車線の数。
enum class RailTracks : uint8 { Single = 1, Double = 2, Quadruple = 4 };

/// @brief 道床の選択。敷設後は共通の路盤部品が保持する。
enum class RailBed : uint8 { Ballast, Slab, Pavement };

/// @brief 旧断面の未指定値は PC 枕木、通常の使用状態。
enum class SleeperMaterial : uint8 { Concrete, Timber };
enum class RailCondition : uint8 { Standard, New, Weathered };

/// @brief 敷設時に断面へ展開する設定。敷設済みの形状や運用は RoadEdge を参照する。
struct RailProfile
{
	RailTracks tracks = RailTracks::Double;
	RailBed bed = RailBed::Ballast;
	SleeperMaterial sleeper = SleeperMaterial::Concrete;
	RailCondition condition = RailCondition::Standard;
	bool island = false; ///< 地上駅の中央ホーム用に上下線を離す。
};
