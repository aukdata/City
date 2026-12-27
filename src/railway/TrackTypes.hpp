#pragma once
#include "Train.hpp"
#include "../road/RoadTypes.hpp"

/// @brief 線路ノード種別
enum class TrackNodeType : uint8
{
	Joint,    ///< 接続点
	Station,  ///< 駅
	Signal,   ///< 信号所
	Buffer,   ///< 車止め（端点）
};

/// @brief 駅施設の構成。地下でも駅ノードは実際のホーム標高を保持する。
/// Portal は地図端の外部接続。地図外の路線と直通する列車の発着点で、駅舎・ホーム・乗降はない。
enum class StationKind : uint8 { Local, Terminal, Underground, Portal };

/// @brief 地表で確保した駅前広場。寸法・徒歩接続を描画と保存で共有する。
struct StationForecourt
{
	Vec3 origin; ///< 駅舎階段の下端。横方向と奥行き方向は駅フレームに従う。
	Vec2 size; ///< 広場の幅・奥行き [m]。
	Vec3 streetAccess; ///< 接道する歩道の地表位置。
};

/// @brief 高架下の駅ビル。改札・コンコース・店を線路の下に収める。位置は駅フレームの座標 [m]。
struct StationConcourse
{
	double left = 0, right = 0; ///< 建物の両側の壁。
	Array<Vec2> spans; ///< 下を通る道路を避けた、線路方向の始点と終点。
	Array<Vec2> yards; ///< 建物のない高架下。舗装して駐輪場・駐車場に使う。
};

/// @brief 線路ノード（交差点・駅・端点）
struct TrackNode
{
	int           id       = -1;
	Vec3          position;
	TrackNodeType type     = TrackNodeType::Joint;
	Array<int>    edgeIds;          ///< 接続する TrackEdge id リスト
	String        name;             ///< 駅名（type==Station の場合）

	StationKind stationKind = StationKind::Local;
	Optional<Vec3> entrance; ///< 地上の徒歩入口。ホームとの上下移動を徒歩リンクで接続する。
	Optional<StationConcourse> concourse; ///< ホームが十分高い駅の、線路の下の駅ビル。
	Optional<StationForecourt> forecourt; ///< 地形・道路と干渉しない駅前広場。旧セーブでは未設定。

	/// @brief 有効なノードか
	bool isValid() const { return id >= 0; }
	/// @brief 地図外と直通する列車の発着点（駅施設を持たない）か
	bool isPortal() const { return type == TrackNodeType::Station && stationKind == StationKind::Portal; }
	/// @brief 乗客が乗り降りする実在の駅か
	bool isPassengerStation() const { return type == TrackNodeType::Station && stationKind != StationKind::Portal; }
};

/// @brief 共通路盤と軌道車線を持つエッジ。形状の正本は RoadNetwork。
// 形状・路盤・車線を鉄道側へ複製しない。RoadNetwork の同じエッジを参照する。
using TrackEdge = RoadEdge;

/// @brief 駅に接続する2本の留置線。独立した車両在庫管理は持たない。
struct RailDepot
{
	int stationNodeId = -1;
	int throatNodeId = -1;
	Array<int> sidingNodes;
	String name;
};

/// @brief 運行ダイヤ
struct TrainSchedule
{
	int           id       = -1;
	String        name;
	bool          enabled = true;
	int           firstDepartureMinute = 8 * 60; ///< ゲーム内の始発時刻（0〜1439分）
	int           lastDepartureMinute = 23 * 60; ///< 終発。始発より前なら翌日。
	Array<StopEntry> stops;   ///< 停車駅リスト（順序通り）
	float         headwaySec = 600.0f;  ///< 運行間隔 [ゲーム秒]
	TrainType     type = TrainType::Local;
	bool          reverseNext = false; ///< 次便は停車駅列の逆順を走る
	bool          outside = false;     ///< 地図外と直通する路線。運行間隔を街の人口（需要）から決める
	GameTime      lastSpawnAt = -9999.0;  ///< 最後にスポーンした時刻（初回即時スポーンのため大負数）
};
