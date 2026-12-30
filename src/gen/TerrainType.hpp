#pragma once

/// @brief 保存した水量と再生成した地形・河道の対応を保つための地形生成方式。
enum class TerrainVersion : uint8
{
	Original = 1, ///< 版番号を記録していない既存の街。
	RiverTerraces = 2, ///< 細い源流、河岸段丘、侵食地形に沿った起伏。
	MountainStreams = 3, ///< 地形の侵食計算で得た谷頭から沢を流す。
	CoastalShelf = 4, ///< 外海に面した浅瀬と砂浜を連続させる。
};

/// @brief 山地の谷頭と、そこへ流れ込む斜面の面積。
struct Headwater
{
	Vec2 position;
	double area; ///< 集水面積 [m²]。
};

/// @brief バイオーム種別（表示・分類用）
enum class BiomeType : uint8
{
	// 地形生成の連続値から分類された結果を、描画や生成ルール側で共通利用する。
	Ocean,         ///< 海
	Lake,          ///< 湖
	CoastalPlain,  ///< 海岸平野
	CoastalHill,   ///< 海岸丘陵
	Plain,         ///< 平野
	Basin,         ///< 窪地
	Hill,          ///< 丘陵
	Foothill,      ///< 山麓
	Plateau,       ///< 高原
	Mountain,      ///< 山地
	MountainRange, ///< 山脈
};

/// @brief 旧 TerrainType の互換エイリアス（段階的移行用）
using TerrainType = BiomeType;
