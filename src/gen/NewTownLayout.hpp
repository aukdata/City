#pragma once
#include "MapGenerator.hpp"

/// @brief 計画住宅地の完成した街路を、車道と緑道へ分ける。幹線接続の処理後に実行する。
namespace NewTownLayout
{
/// @brief 緑道に転用する街路の列。校地をまとめる段階でも園路を分断しないよう参照する。
[[nodiscard]] inline bool greenCorridor(size_t index, size_t count)
{
	const size_t first = count < 8 ? 1 : (count < 16 ? 3 : 2);
	return index >= first && index + 1 < count && index != count / 2 && (index - first) % 4 == 0;
}

/// @param world 指定時は、歩行者網から孤立した緑道の断片を撤去する。
void finish(MapGenerator::Settlement& settlement, RoadNetwork& network, const World* world = nullptr);
}
