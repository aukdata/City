#pragma once
#include <Siv3D.hpp>
#include <variant>
#include <memory>
#include "../traffic/Vehicle.hpp"
#include "../debug/PerfStats.hpp"

struct SimGraph;   // 前方宣言

// RouteWaypoint は Vehicle.hpp で定義済み

// ═══════════════════════════════════════════════════════════════════
// Main から SimThread へ経路探索、道路網の差し替え、車線の混雑情報を送る。
// ═══════════════════════════════════════════════════════════════════

struct RouteRequest
{
	int vehicleId  = -1;
	int startEdge  = -1;
	int startLane  = 0;
	int goalEdge   = -1;
	int goalLane = -1; ///< -1 は車線を指定しないデバッグ・バス用。
};

enum class NetworkChangeKind : uint8
{
	GenericEdit,
	MovedIntersectionNode,
};

struct NetworkChangeContext
{
	NetworkChangeKind kind = NetworkChangeKind::GenericEdit;
	Array<int> dirtyNodeIds;
	int movedNodeId = -1;
	Optional<Vec3> oldNodePos;
};

struct NetworkUpdate
{
	std::shared_ptr<const SimGraph> graph;
	NetworkChangeKind kind = NetworkChangeKind::GenericEdit;
	Array<int> dirtyNodeIds;
};

/// @brief 停止車列による通過時間の増分。解消した車線は 0 秒を送る。
struct QueueUpdate
{
	struct LaneWait { int edge, lane; float seconds; };
	Array<LaneWait> lanes;
};

using SimRequest = std::variant<RouteRequest, NetworkUpdate, QueueUpdate>;

// ═══════════════════════════════════════════════════════════════════
// Sim から Main へ返す応答も、探索結果と計測結果の 2 種類へ揃える。
// ═══════════════════════════════════════════════════════════════════

struct RouteResponse
{
	int vehicleId = -1;
	Array<RouteWaypoint> waypoints;
	bool found = false;
};

struct PerfUpdate
{
	SimTickStats stats;
};

using SimResponse = std::variant<RouteResponse, PerfUpdate>;
