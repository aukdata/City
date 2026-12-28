#pragma once
#include "../road/RoadNetwork.hpp"

/// @brief chunks/{cx}_{cy}/roads.bin の読み書きユーティリティ
/// @details リトルエンディアン固定バイナリ（14_save_spec.md §6 参照）
class RoadBinary
{
public:
	static constexpr uint32 kMagic   = 0x004E4452u;  ///< "RDN\0"（リトルエンディアン）
	static constexpr uint16 kVersion = 23; ///< 現行フォーマット版（22: ノード内の区画線・導流帯、23: 橋脚の柱の位置）

	/// @brief roads.bin を書き出す
	/// @param path     出力ファイルパス
	/// @param cx, cy   チャンク座標
	/// @param nodes    保存するノード列（tombstone id < 0 は自動除外）
	/// @param edges    保存するエッジ列（tombstone id < 0 は自動除外）
	/// @return 成功なら true
	static bool write(const FilePath& path, int32 cx, int32 cy,
	                  const Array<RoadNode>& nodes,
	                  const Array<RoadEdge>& edges);

	/// @brief roads.bin を読み込み、ノード・エッジを追記する
	/// @note ノード種別と attachment を復元する。失敗時は出力配列を変更しない。
	/// @return 成功なら true
	static bool read(const FilePath& path,
	                 Array<RoadNode>& outNodes,
	                 Array<RoadEdge>& outEdges);

	/// @brief RoadNetwork 全体を単一ファイルに書き出す
	/// @details v20+ requires the global identity trailer; standalone read/write remain base-record APIs.
	/// @param error Optional precise failure reason; cleared on success.
	static bool writeGlobal(const FilePath& path, const RoadNetwork& network, String* error = nullptr);

	/// @brief 単一ファイルから RoadNetwork を復元する。失敗時は呼出側の網を変更しない。
	/// @param preserveSnapshot Keep persisted cutoff/type/sign state; rebuild only derived connection paths.
	/// @note v20+ restores exact movement IDs and authored signal programs in both modes.
	static bool readGlobal(const FilePath& path, RoadNetwork& network, bool preserveSnapshot = false);
};
