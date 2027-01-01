#include "../gen/GenerationSettings.hpp"
#include "VehicleManager.hpp"
#include "CrossingTraffic.hpp"
#include "../road/RightTurn.hpp"
#include "../road/JunctionCrossings.hpp"
#include "../debug/DebugLog.hpp"
#include "TrafficSpawn.hpp"
#include "VehiclePose.hpp"
#include <cmath>
#include <chrono>
#include "../sim/ParallelJobs.hpp"

using namespace TrafficCommon;
using namespace TrafficConfig;

// 匿名名前空間内ヘルパーの前方宣言（定義は本ファイル下方）
namespace
{
	int findPlannedConnectionId(const Vehicle& v, const SimGraph::Node& node);

	/// @brief 先行車の後端から先で進路が交わるかを判定する。離れた対向直進や並列の左折は同時に通す。
	bool pathsConflict(const LaneConnection& incoming, const LaneConnection& occupied, float tail)
	{
		if (incoming.toEdgeId == occupied.toEdgeId && incoming.toLaneIndex == occupied.toLaneIndex) { return true; }
		constexpr int kMaxSteps = 24;
		const auto steps = [=](float length) { return Clamp(static_cast<int>(Ceil(length / 1.5f)), 1, kMaxSteps); };
		const int count = steps(incoming.path.totalLength);
		const int remaining = steps(occupied.path.totalLength - tail);
		std::array<Vec3, kMaxSteps + 1> path;
		for (int i = 0; i <= count; ++i)
		{
			path[i] = incoming.path.positionAt(incoming.path.totalLength * i / count);
		}
		for (int j = 0; j <= remaining; ++j)
		{
			const auto point = occupied.path.positionAt(tail + (occupied.path.totalLength - tail) * j / remaining);
			for (int i = 0; i <= count; ++i)
			{
				if (point.distanceFromSq(path[i]) < Square(2.15)) { return true; }
			}
		}
		return false;
	}

	/// @brief 右折車の進入道路へ抜ける、反対側からの直進だけを先に通す。
	bool opposes(const SimGraph& graph, const LaneConnection& right, const LaneConnection& through)
	{
		return through.toEdgeId == right.fromEdgeId && through.fromEdgeId != right.fromEdgeId
			&& classifyTurn(graph, through) == TurnType::Straight;
	}

	/// @brief 進入から停止まで、車体の前端・後端を結ぶ軸線が対向車の走行帯にかからないか調べる。
	float safeTurnStop(const RoadNode& node, const LaneConnection& turn, const SimGraph& graph, float length, float margin)
	{
		const auto wait = RightTurn::waiting(node, turn);
		if (!wait || wait->frontArc < length + margin) { return -1.f; }
		const float arc = wait->frontArc - length * .5f - margin;
		// 両車の最大幅 2.5 m に、1 m 間隔で軌跡を標本化する分の余裕を加える。
		constexpr double kSeparation = 2.65;
		const int steps = Max(1, static_cast<int>(Ceil(arc)));
		Array<Line> bodies;
		bodies.reserve(steps + 1);
		for (int i = 0; i <= steps; ++i)
		{
			const float at = arc * i / steps;
			const Vec2 center = turn.path.positionAt(at).xz();
			const Vec2 half = turn.path.tangentAt(at).xz().normalized() * (length * .5);
			bodies.emplace_back(center - half, center + half);
		}
		for (const auto& other : node.laneConnections)
		{
			if (!opposes(graph, turn, other)) { continue; }
			const int samples = Max(1, static_cast<int>(Ceil(other.path.totalLength)));
			for (int i = 0; i <= samples; ++i)
			{
				const Vec2 point = other.path.positionAt(other.path.totalLength * i / samples).xz();
				for (const auto& body : bodies)
				{
					if (body.closest(point).distanceFromSq(point) < Square(kSeparation)) { return -1.f; }
				}
			}
		}
		return arc;
	}

	constexpr float kJointLateralAcceleration = 2.5f; ///< 継ぎ目の曲がりで許す横加速度 [m/s²]
	constexpr float kOverspeedDeceleration    = 2.0f; ///< 制限速度が下がったときの減速度 [m/s²]

}

/// @brief 道路の継ぎ目（交差点ではない節点）を通る接続の巡航速度 [m/s]。
/// @details 自動車専用道だけの節点（本線の継ぎ目・分合流）が対象。一般道の節点は従来どおり交差点として扱う
///   （一般道まで広げると、曲がりの多い街路で車が次々に詰まり、トリップが終わらなくなった）。
///   前後の制限速度の平均で走り、接続の曲がりがきついときだけ横加速度で抑える。交差点は none。
Optional<float> VehicleManager::jointCruiseSpeed(VehicleType type, const RoadNode& node, const LaneConnection& connection,
	const SimGraph& simGraph, const RoadNetwork& network, float multiplier)
{
	const bool expresswayOnly = node.attachments.size() >= 2 && node.attachments.all([&](const EdgeAttachment& attachment)
	{
		const auto* edge = network.getEdge(attachment.edgeId);
		return edge && edge->roadType == RoadType::Expressway;
	});
	if (!expresswayOnly) { return none; }
	const auto* from = simGraph.getEdge(connection.fromEdgeId);
	const auto* to = simGraph.getEdge(connection.toEdgeId);
	if (!from || !to) { return none; }
	float speed = getDefaultIDMParams(type, (from->speedLimit + to->speedLimit) * .5f * multiplier).v0;
	// 曲がりは接続の始点と終点の向きの差（正味の旋回角）を長さで割って求める。
	// 継ぎ目の接続は数 m〜十数 m と短く、車線の横ずれ（変速車線の始終点・すり付け）による S 字を
	// 区間ごとの接線の差で測ると半径数 m の急カーブに見え、100km/h の本線で約 10km/h まで落ちていた。
	// 横ずれは車線変更と同じく速度を落とさずに移るものとし、向きが実際に変わる分だけ横加速度で抑える。
	const auto& path = connection.path;
	if (path.totalLength > 1)
	{
		const Vec3 start = path.tangentAt(0), end = path.tangentAt(path.totalLength);
		const Vec2 a{ start.x, start.z }, b{ end.x, end.z };
		if (a.lengthSq() > 1e-9 && b.lengthSq() > 1e-9)
		{
			const double turning = Abs(Atan2(a.x * b.y - a.y * b.x, a.dot(b))) / path.totalLength;
			if (turning > 1e-6) { speed = Min(speed, static_cast<float>(Sqrt(kJointLateralAcceleration / turning))); }
		}
	}
	return Max(speed, 3.0f);
}

// ===== 初期化 =====

/// @brief 接続ごとに直近の車種の停止可能位置を保持する。収まらない場合も含めて再利用する。
Optional<float> VehicleManager::waitingCenter(const RoadNode& node, const LaneConnection& turn, const SimGraph& graph, const Vehicle& car)
{
	const float length = static_cast<float>(car.contactSize().y);
	const float margin = GenerationSettings::get().roadMarkings_vehicleStopMargin;
	auto& stop = m_turnStops[LaneVehicleIndex::key(node.id, turn.id)];
	if (stop.length != length || stop.margin != margin)
	{
		stop = {length, margin, safeTurnStop(node, turn, graph, length, margin)};
	}
	if (stop.arc < 0) { return none; }
	return stop.arc;
}

/// @brief 停車中に道路や信号を再構築した場合は、保持していた弧長を現在の接続から求め直す。
void VehicleManager::refreshTurnHolds(const SimGraph& graph, const RoadNetwork& roads)
{
	m_turnStops.clear();
	for (auto& car : m_vehicles)
	{
		if (car.location != VehicleLocation::OnConnection || (car.rightTurnWaitArc < 0 && car.speed > kStopArrivalThreshold)) { continue; }
		const auto* node = roads.getNode(car.connectionNodeId);
		car.rightTurnWaitArc = -1.f;
		if (!node || !getTrafficLight(node->id)) { continue; }
		for (const auto& turn : node->laneConnections)
		{
			if (turn.id != car.connectionId || turn.fromEdgeId != car.currentEdge) { continue; }
			if (const auto target = waitingCenter(*node, turn, graph, car); target && car.arcPos <= *target)
			{
				car.rightTurnWaitArc = *target;
			}
			break;
		}
	}
}

void VehicleManager::init(const SimGraph& simGraph, const RoadNetwork& network, const World* world)
{
	m_world = world;
	m_passengerArrivals.clear();
	m_busyParking.clear();
	m_lotExits.clear(); m_origins=nullptr;
	m_busReturns.clear(); m_busMerges.clear(); m_busArrivals.clear();
	m_pedestrianCrossings.clear();
	m_crossingSections.clear();
	m_queues.clear(); m_queueTimer=0;
	m_waitingPassengerCount=0;
	m_spawnCredit = GenerationSettings::get().traffic_burst;
	if (m_world) { m_buildingAccess.rebuild(*m_world, network, simGraph); }
	buildTrafficLights(simGraph, &network);
	refreshTurnHolds(simGraph, network);
	m_lightsDirty = false;
}

void VehicleManager::onNetworkChanged(const SimGraph& simGraph, const RoadNetwork& network,
                                      const NetworkChangeContext& context)
{
	if (context.kind == NetworkChangeKind::MovedIntersectionNode)
	{
		for (const int nodeId : context.dirtyNodeIds)
			rebuildTrafficLightForNode(nodeId, simGraph, network);
	}
	else
	{
		buildTrafficLights(simGraph, &network);
	}
	if (m_world) { m_buildingAccess.rebuild(*m_world, network, simGraph); }
	refreshTurnHolds(simGraph, network);
	m_spawnRefresh = 0;
	m_lightsDirty = false;
}

// ===== スポーン =====

bool VehicleManager::blocksDeparture(const SimGraph::Edge& edge, int lane, float arc, VehicleType type) const
{
	for (const int node : { edge.nodeA, edge.nodeB })
	{
		const auto* light = getTrafficLight(node);
		if (!light || !light->vehiclesStopped()) { continue; }
		for (const auto& arm : light->crossings().arms)
		{
			if (arm.edgeId == edge.id && arm.occupied(arc, static_cast<float>(TrafficSpawn::vehicleLength(type)),
				isForwardLane(edge, lane))) { return true; }
		}
	}
	return false;
}

void VehicleManager::spawnRandom(const SimGraph& simGraph, VehicleType type)
{
	const auto candidates = simGraph.edgeIds();
	if (candidates.isEmpty()) { return; }
	for (int attempt = 0; attempt < 16; ++attempt)
	{
		const int id = candidates[Random(0, static_cast<int>(candidates.size())-1)];
		if (tryAutomaticSpawn(id, simGraph, type, nullptr)) { return; }
	}
}

void VehicleManager::spawnOnEdge(int edgeId, const SimGraph& simGraph, VehicleType type, int goalEdgeId)
{
	const auto* edge = simGraph.getEdge(edgeId);
	if (!edge) { return; }

	// デバッグスポーンでも破綻しないよう、閉鎖車線を避けて走行可能車線を選ぶ。
	int laneIdx = -1;
	for (int i = 0; i < static_cast<int>(edge->lanes.size()); ++i)
	{
		if (edge->lanes[i].allows(TransportMode::Road) && (edge->lanes[i].op == OpState::Open || edge->lanes[i].op == OpState::Provisional))
		{
			laneIdx = i;
			break;
		}
	}
	if (laneIdx < 0) { return; }

	Vehicle v;
	v.id          = m_nextId++;
	v.currentEdge = edgeId;
	v.currentLane = laneIdx;
	v.speed       = kSpawnSpeed;
	v.type        = type;
	v.mode        = VehicleMode::Active;
	v.goalEdgeId  = goalEdgeId;
	v.departedAt  = m_lastGameNow;
	v.arcPos      = static_cast<float>(Random(0.0, static_cast<double>(edge->length) * kSpawnPosRatioGoal));

	if (blocksDeparture(*edge, laneIdx, v.arcPos, type)) { return; }
	m_vehicleIndices[v.id] = m_vehicles.size();
	m_vehicles << std::move(v);
}

bool VehicleManager::reserveBusMerge(int id,const BuildingAccessPoint& exit,const SimGraph& graph)
{
	const auto* edge=graph.getEdge(exit.edgeId);
	if (!edge || !TrafficSpawn::laneOpen(*edge,exit.lane) || vehicleCount()>=GenerationSettings::get().traffic_maximumVehicles) { return false; }
	if (blocksDeparture(*edge, exit.lane, exit.arc, VehicleType::Bus)) { return false; }
	const auto pair=m_laneTraffic.neighbors(exit.edgeId,exit.lane,exit.arc,isForwardLane(*edge,exit.lane),id);
	const double half=TrafficSpawn::vehicleLength(VehicleType::Bus)*.5;
	if (pair.front && Abs(pair.front->arc-exit.arc)<half+pair.front->length*.5+4.) { return false; }
	if (pair.rear && Abs(pair.rear->arc-exit.arc)<half+pair.rear->length*.5+3.+pair.rear->speed*1.6) { return false; }
	m_busMerges[id]=exit;
	return true;
}

bool VehicleManager::dispatchStationBus(int id,int line,const StationTrip& trip,const SimGraph& graph,const RoadNetwork& roads)
{
	if (!boardPassenger(-1,trip.exit,trip.stop,graph,roads,id,VehicleType::Bus)) { return false; }
	auto& bus=m_vehicles.back();
	bus.busRouteId=line;
	m_busMerges.erase(id);
	bus.routeWaypoints=trip.outward;
	m_busReturns[id]=trip;
	return true;
}

Array<VehicleManager::BusArrival> VehicleManager::drainBusArrivals()
{
	auto arrivals=std::move(m_busArrivals);
	m_busArrivals.clear();
	return arrivals;
}

int VehicleManager::spawnBus(const Array<int>& stopEdgeIds, int routeId,
	const SimGraph& simGraph)
{
	if (stopEdgeIds.size() < 2) return -1;
	const int originEdgeId = stopEdgeIds.front();
	const int destinationEdgeId = stopEdgeIds[1];
	const int expectedId = m_nextId;
	spawnOnEdge(originEdgeId, simGraph, VehicleType::Bus, destinationEdgeId);
	if (m_nextId == expectedId) return -1;
	Vehicle& bus = m_vehicles.back();
	bus.busRouteId = routeId;
	bus.busNextStopIdx = 1;
	bus.busStopEdgeIds = stopEdgeIds;
	return bus.id;
}

VehicleType VehicleManager::selectDemandVehicleType() const
{
	if (!m_trafficDemandConfigured) return VehicleType::PassengerCar;
	const double roll = Random(0.0, 1.0);
	if (roll < m_trafficDemand.largeTruckShare) return VehicleType::LargeTruck;
	if (roll < m_trafficDemand.largeTruckShare + m_trafficDemand.smallTruckShare)
		return VehicleType::SmallTruck;
	return (Random(0, 1) == 0) ? VehicleType::PassengerCar : VehicleType::KeiCar;
}

void VehicleManager::recordCompletedTrip(const Vehicle& vehicle, GameTime gameNow)
{
	// 地図外との往来は街の通勤時間に含めない。
	if (vehicle.outsideTrip != 0
		|| vehicle.type == VehicleType::Bus
		|| vehicle.type == VehicleType::SmallTruck
		|| vehicle.type == VehicleType::LargeTruck
		|| vehicle.type == VehicleType::Emergency)
	{
		return;
	}
	const double elapsed = Max(0.0, gameNow - vehicle.departedAt);
	const double calendarMinutes = elapsed * GameClock::kCalendarMinutesPerSecond;
	if (calendarMinutes <= 0.0) return;
	m_completedTripMinutes << calendarMinutes;
	while (m_completedTripMinutes.size() > 200)
	{
		m_completedTripMinutes.erase(m_completedTripMinutes.begin());
	}
}

void VehicleManager::setGoalAndReroute(int vehicleId, int goalEdgeId, const SimGraph& simGraph)
{
	for (auto& v : m_vehicles)
	{
		if (v.id != vehicleId) continue;
		v.goalEdgeId = goalEdgeId;
		v.goalLane = -1; v.goalArc = -1; v.destinationBuilding = -1;
		v.routeWaypoints.clear();
		v.routeIdx = 0;
		v.routeRequested = false;
		requestRoute(v, simGraph);
		break;
	}
}

// ===== RouteResponse 適用 =====

void VehicleManager::applyRouteResponse(const RouteResponse& resp)
{
	const auto found = m_vehicleIndices.find(resp.vehicleId);
	if (found == m_vehicleIndices.end()) { return; }
	{
		auto& v = m_vehicles[found->second];
		v.routeRequested = false;
		if (resp.found)
		{
			// 経路探索成功時は経路全体を差し替え、失敗状態もここで解消する。
			v.routeWaypoints = resp.waypoints;
			v.routeIdx = 0;
			v.routeFailCount = 0;
		}
		else
		{
			// 乗客がいる車は目的地を勝手に変えず降車へ戻す。通常交通は最大5回まで再試行する。
			++v.routeFailCount;
			++m_populationStats.routeFailures;
			if (v.passengerId >= 0 || m_busReturns.contains(v.id) || v.routeFailCount >= 5)
			{
				v.currentEdge = -1;
			}
			else { v.goalEdgeId = -1; v.goalArc = -1; v.goalLane = -1; }
		}

	}
}

// ===== リクエスト収集 =====

Array<SimRequest> VehicleManager::collectRequests()
{
	Array<SimRequest> result = std::move(m_pendingRequests);
	m_pendingRequests.clear();
	return result;
}

// ===== メインフレーム更新 =====

namespace
{
	int findRouteTargetLane(const Vehicle& v, const SimGraph& simGraph, int projected=-1);
}

void VehicleManager::update(double dt, GameTime gameNow,
                            const SimGraph& simGraph,
                            const RoadNetwork& network,
                            const HashSet<int>& visibleEdges)
{
	using Clock = std::chrono::steady_clock;
	auto toMs = [](auto d) { return std::chrono::duration<double, std::milli>(d).count(); };
	m_stats = {};
	m_lastGameNow = gameNow;
	if (m_trafficDemandConfigured)
	{
		m_targetVehicleCount = Clamp(static_cast<int>(Math::Round(
			m_trafficDemand.targetVehicleCount * m_eventDemandMultiplier)), 0, Max(0, GenerationSettings::get().traffic_maximumVehicles - m_waitingPassengerCount));
	}

	const auto t0 = Clock::now();

	// フレーム冒頭で台数補充と信号キャッシュ更新を済ませ、以降の車両更新は
	// 同じネットワーク状態を前提に進める。
	m_laneTraffic.rebuild(m_vehicles);
	for (const auto& [id,span] : m_lotExits)
	{
		for (const auto& car : span) { m_laneTraffic.reserve(car,car.currentLane); }
	}
	// ロータリーから進入中のバスは描画を広場側に残し、公道側では合流先を塞ぐ。
	for (const auto& [id,exit] : m_busMerges)
	{
		Vehicle bus;
		bus.id=id; bus.type=VehicleType::Bus; bus.currentEdge=exit.edgeId; bus.arcPos=exit.arc;
		m_laneTraffic.reserve(bus,exit.lane);
	}
	reportQueues(dt,network);
	replenishTraffic(dt, simGraph, network, visibleEdges);

	if (m_lightsDirty)
	{
		buildTrafficLights(simGraph, &network);
		refreshTurnHolds(simGraph, network);
		m_lightsDirty = false;
	}
	updateTrafficLights(gameNow, simGraph);

	const auto t1 = Clock::now();
	m_stats.signal = toMs(t1 - t0);

	double idmTotal = 0, lcTotal = 0;

	// 経路上の次の車線は各車だけで決まり、ほかの車の移動に左右されない。先に並列で求める。
	constexpr size_t kTargetBatch = 512;
	m_routeTargetLanes.assign(m_vehicles.size(), -1);
	ParallelJobs::run(static_cast<int>((m_vehicles.size() + kTargetBatch - 1) / kTargetBatch), [&](int batch)
	{
		const size_t end = Min(m_vehicles.size(), (batch + 1) * kTargetBatch);
		for (size_t i = batch * kTargetBatch; i < end; ++i)
		{
			if (m_vehicles[i].location == VehicleLocation::OnLane) { m_routeTargetLanes[i] = findRouteTargetLane(m_vehicles[i], simGraph); }
		}
	});

	// 計測そのものの負担を減らすため、内訳は一部の車だけを測って全体に換算する。
	constexpr size_t kTimingStride = 16;
	size_t vehicleIndex = 0;
	for (auto& v : m_vehicles)
	{
		const size_t index = vehicleIndex++;
		const bool timed = index % kTimingStride == 0;
		// 描画範囲外も同じ追従・交差点更新を続け、車列を維持する。
		if (v.currentEdge == -1 && v.location != VehicleLocation::OnConnection) continue;
		if (v.location == VehicleLocation::OnLane || v.location == VehicleLocation::ChangingLane)
		{
			if (!simGraph.getEdge(v.currentEdge)) { v.currentEdge = -1; continue; }
		}

		// Visibility controls rendering only. Signals and queues continue offscreen.
		v.mode = visibleEdges.contains(v.currentEdge) || v.location == VehicleLocation::OnConnection
			? VehicleMode::Active : VehicleMode::Dormant;
		const auto laneStart = timed ? Clock::now() : Clock::time_point{};
		if (v.location == VehicleLocation::OnLane) { tryLaneChange(v, simGraph, network, m_routeTargetLanes[index]); }
		if (timed) { lcTotal += toMs(Clock::now() - laneStart) * kTimingStride; }
		if (v.location == VehicleLocation::ChangingLane)
		{
			v.laneChangeBlend += static_cast<float>(dt)*laneChangeRate(v.speed,v.laneChangeDuration);
			if (v.laneChangeBlend >= 1)
			{
				v.currentLane = v.laneTo; v.location = VehicleLocation::OnLane;
				v.laneChangeBlend = 0; v.laneFrom = -1; v.laneTo = -1;
			}
		}
		const auto moveStart = timed ? Clock::now() : Clock::time_point{};
		// 住民を乗せた車は経路回答を待ってから発車し、未確定の交差点へ流さない。
		if (!(v.routeRequested && v.routeWaypoints.isEmpty() && (v.passengerId >= 0 || m_busReturns.contains(v.id)))) { updateActiveVehicle(v, dt, simGraph, network); }
		if (timed) { idmTotal += toMs(Clock::now() - moveStart) * kTimingStride; }

		// 目的地エッジを実際に走り切った車両だけを完了履歴へ記録する。
		if (v.tripCompleted)
		{
			++m_populationStats.completed;
			recordCompletedTrip(v, gameNow);
			v.currentEdge = -1;
		}
		else if (v.routeWaypoints.isEmpty() && !v.routeRequested && v.location!=VehicleLocation::OnConnection
			&& v.state == VehicleState::Moving)
		{
			requestRoute(v, simGraph);
		}
		else if (v.routeIdx < static_cast<int>(v.routeWaypoints.size())
			&& !v.routeRequested
			&& !simGraph.getEdge(v.routeWaypoints[v.routeIdx].edgeId))
		{
			v.routeWaypoints.clear();
			v.routeIdx = 0;
			requestRoute(v, simGraph);
		}
	}

	m_stats.idm = idmTotal;
	m_stats.laneChange = lcTotal;

	for (const auto& vehicle : m_vehicles)
	{
		if (vehicle.currentEdge<0 && vehicle.type==VehicleType::Bus && m_busReturns.erase(vehicle.id))
		{
			m_busArrivals << BusArrival{vehicle.id,vehicle.tripCompleted && vehicle.busNextStopIdx==1};
		}
		if (vehicle.currentEdge < 0 && vehicle.passengerId >= 0)
		{
			m_passengerArrivals << PassengerArrival{vehicle.passengerId,vehicle.destinationBuilding,vehicle.position,vehicle.tripCompleted};
		}
	}
	const size_t beforeRemoval = m_vehicles.size();
	for (const auto& vehicle : m_vehicles) { if (vehicle.currentEdge == -1) { m_vehicleIndices.erase(vehicle.id); } }
	m_vehicles.remove_if([](const Vehicle& v) { return v.currentEdge == -1; });
	if (m_vehicles.size() != beforeRemoval)
	{
		// Compaction changes array positions only after a vehicle actually leaves.
		for (size_t i = 0; i < m_vehicles.size(); ++i) { m_vehicleIndices.at(m_vehicles[i].id) = i; }
	}

	const auto t2 = Clock::now();
	m_stats.other = toMs(t2 - t0) - m_stats.total();
	if (m_stats.other < 0) m_stats.other = 0;
}

// ===== Active 車両更新 =====

void VehicleManager::updateActiveVehicle(Vehicle& v, double dt,
                                         const SimGraph& simGraph, const RoadNetwork& network)
{
	// 停車待ち状態はここで完結させ、通常走行へ戻った車両だけを区間更新へ進める。
	if (v.state == VehicleState::WaitingBusStop)
	{
		v.busWaitRemaining -= static_cast<float>(dt);
		if (v.busWaitRemaining <= 0.0f)
		{
			v.busWaitRemaining = 0.0f;
			if (auto it=m_busReturns.find(v.id); it!=m_busReturns.end()) { it->second.atStop=false; }
			v.state = VehicleState::Moving;
			// 到着処理で設定済みの次の停留所へ進む。ここでは停留所番号を再度進めない。
		}
		return;
	}
	if (v.state == VehicleState::WaitingStopSign)
	{
		v.stopSignWait -= static_cast<float>(dt);
		if (v.stopSignWait <= 0.0f)
		{
			v.stopSignWait = 0.0f;
			v.stoppedAtSign = true;
			v.state = VehicleState::Moving;
		}
		return;
	}
	advanceOnSegment(v, dt, simGraph, network);
}

/// @brief 退出先の横断と斜め横断を保護する。横断口が不明なら交差点全体で待つ。
bool VehicleManager::pedestriansAtExit(int node, int edge) const
{
	return m_pedestrianCrossings.contains(node) && (m_crossingSections.empty()
		|| m_crossingSections.contains(crossingKey(node, -1))
		|| m_crossingSections.contains(crossingKey(node, edge)));
}

/// @brief 対向直進が交錯部を抜けるまで、または接近中の直進車との間隔が開くまで待つ。
bool VehicleManager::oncomingStraight(const RoadNode& node, const LaneConnection& turn, const Vehicle& car,
	const SimGraph& graph, const RoadNetwork& roads) const
{
	const auto* junction = graph.getNode(node.id);
	const auto* light = getTrafficLight(node.id);
	if (!junction || !light) { return false; }
	const float length = static_cast<float>(car.contactSize().y);
	const float travelled = car.location == VehicleLocation::OnConnection ? car.arcPos : 0.f;
	// 待機位置からの再発進には加速時間も必要。車体後端が抜けるまでの余裕を車長・残りの経路で見積もる。
	const float approachTime = Clamp((turn.path.totalLength - travelled + length) / 8.f + (car.speed < 2.f ? 1.f : 0.f), 3.f, 7.f);
	for (const auto& other : node.laneConnections)
	{
		if (!opposes(graph, turn, other)) { continue; }
		const auto inside = m_laneTraffic.neighbors(node.id, other.id, 0, true, car.id, true).front;
		if (inside && pathsConflict(turn, other, Max(0.f, inside->arc - inside->length * .5f))) { return true; }

		const auto* edge = roads.getEdge(other.fromEdgeId);
		const auto* approach = graph.getEdge(other.fromEdgeId);
		if (!edge || !approach) { continue; }
		const bool atA = edge->nodeA == node.id;
		const float mouth = atA ? edge->cutoffA : approach->length - edge->cutoffB;
		const auto first = m_laneTraffic.neighbors(edge->id, other.fromLaneIndex, atA ? 0.f : approach->length, atA, car.id).front;
		if (!first) { continue; }
		const float distance = (first->arc - mouth) * (atA ? 1.f : -1.f) - first->length * .5f;
		const float stop = (atA ? approach->stopLineA : approach->stopLineB).value_or(0.f);
		if (!light->isGreen(other.id) && distance >= stop) { continue; }
		const auto found = m_vehicleIndices.find(first->id);
		if (found == m_vehicleIndices.end()) { continue; }
		const auto& approaching = m_vehicles[found->second];
		if (approaching.location == VehicleLocation::OnConnection || approaching.currentEdge != edge->id) { continue; }
		// 同じ青で停止線から発進する車も見る。制限速度に達した後は等速とする。
		const auto params = getDefaultIDMParams(approaching.type, approach->speedLimit);
		const float accelerating = Clamp((params.v0 - first->speed) / params.aMax, 0.f, approachTime);
		const float reach = first->speed * approachTime + params.aMax * accelerating * (approachTime - accelerating * .5f);
		if (distance > reach) { continue; }
		const int next = findPlannedConnectionId(approaching, *junction);
		if (next < 0 || next == other.id) { return true; }
	}
	return false;
}

/// @brief 待機中の右折車は対向直進に限り先を譲る。交錯部へ発進した後は残りの経路を予約する。
bool VehicleManager::canEnter(const RoadNode& node, const LaneConnection& turn, const Vehicle& car,
	const SimGraph& graph, const RoadNetwork& roads, float& waitArc)
{
	waitArc = -1.f;
	if (!m_laneTraffic.connectionEntryClear(node.id, turn.id, car.type)) { return false; }
	if (getTrafficLight(node.id) && classifyTurn(graph, turn) == TurnType::Right)
	{
		if (pedestriansAtExit(node.id, turn.toEdgeId)) { return false; }
		// 手前での予測後にも、新たな渋滞で車体後端が出口の横断歩道に残らないかを確認する。
		const auto* exit = graph.getEdge(turn.toEdgeId);
		const auto* road = roads.getEdge(turn.toEdgeId);
		if (!exit || !road) { return false; }
		const bool forward = isForwardLane(*exit, turn.toLaneIndex);
		const float start = forward ? road->cutoffA : exit->length - road->cutoffB;
		const auto ahead = m_laneTraffic.neighbors(exit->id, turn.toLaneIndex, start, forward, car.id).front;
		if (ahead)
		{
			const float free = Abs(ahead->arc - start) - ahead->length * .5f;
			const float crossing = (forward ? exit->stopLineA : exit->stopLineB).value_or(0.f);
			if (free + ahead->speed * 2.f < crossing + car.contactSize().y + 2.) { return false; }
		}
		if (oncomingStraight(node, turn, car, graph, roads))
		{
			const auto center = waitingCenter(node, turn, graph, car);
			if (!center) { return false; }
			waitArc = *center;
		}
	}
	for (const auto& other : node.laneConnections)
	{
		const auto occupant = m_laneTraffic.neighbors(node.id, other.id, 0, true, car.id, true).front;
		if (!occupant) { continue; }
		const auto found = m_vehicleIndices.find(occupant->id);
		const bool waiting = found != m_vehicleIndices.end() && m_vehicles[found->second].rightTurnWaitArc >= 0;
		if (other.fromEdgeId == turn.fromEdgeId && other.fromLaneIndex == turn.fromLaneIndex && (waiting || waitArc >= 0)) { return false; }
		if (other.id == turn.id || (waiting && opposes(graph, other, turn)) || (waitArc >= 0 && opposes(graph, turn, other))) { continue; }
		if (pathsConflict(turn, other, Max(0.f, occupant->arc - occupant->length * .5f))) { return false; }
	}
	return true;
}

/// @brief OnConnection 状態の車両を進める
void VehicleManager::advanceOnConnection(Vehicle& v, double dt,
                                         const SimGraph& simGraph, const RoadNetwork& network)
{
	const RoadNode* node = network.getNode(v.connectionNodeId);
	if (!node) { v.location = VehicleLocation::OnLane; v.rightTurnWaitArc = -1.f; return; }

	const LaneConnection* conn = nullptr;
	for (const auto& c : node->laneConnections)
		if (c.id == v.connectionId) { conn = &c; break; }
	if (!conn) { v.location = VehicleLocation::OnLane; v.rightTurnWaitArc = -1.f; return; }

	// 交差点内部では LaneConnection の軌跡に沿って進め、終端で次エッジへ着地させる。
	// 交差点途中で接触回避のため停止した車も再発進できる。
	constexpr float kConnectionRecoverySpeed=8.0f;
	const auto* fromEdge=simGraph.getEdge(conn->fromEdgeId);
	const auto* toEdge=simGraph.getEdge(conn->toEdgeId);
	const float speedLimit=Min(fromEdge ? fromEdge->speedLimit : 30.0f,toEdge ? toEdge->speedLimit : 30.0f);
	const IDMParams recovery=getDefaultIDMParams(v.type,speedLimit);
	// 道路の継ぎ目は前後の制限速度の平均で通り抜ける。交差点の中だけ徐行する。
	const auto cruise=jointCruiseSpeed(v.type,*node,*conn,simGraph,network,static_cast<float>(m_globalSpeedMultiplier));
	const float targetSpeed=cruise ? *cruise : Min(kConnectionRecoverySpeed,recovery.v0);
	const auto pair = m_laneTraffic.neighbors(v.connectionNodeId, v.connectionId, v.arcPos, true, v.id, true);
	const float length = static_cast<float>(TrafficSpawn::vehicleLength(v.type));
	float gap = pair.front ? Max(0.0f, pair.front->arc - v.arcPos - (length + pair.front->length) * .5f) : 1e9f;
	float leaderSpeed = pair.front ? pair.front->speed : targetSpeed;
	if (toEdge)
	{
		const bool forward = isForwardLane(*toEdge, conn->toLaneIndex);
		const auto* road = network.getEdge(toEdge->id);
		const float entry = road ? (forward ? road->cutoffA : toEdge->length - road->cutoffB) : (forward ? 0.0f : toEdge->length);
		const auto ahead = m_laneTraffic.neighbors(toEdge->id, conn->toLaneIndex, entry, forward, v.id);
		if (ahead.front)
		{
			const float remaining = conn->path.totalLength - v.arcPos + Abs(ahead.front->arc - entry)
				- (length + ahead.front->length) * .5f;
			if (remaining < gap) { gap = Max(0.0f, remaining); leaderSpeed = ahead.front->speed; }
		}
	}
	// 右折を始めた後から横断が始まったときも、退出側の横断口に前端を入れない。
	if (pedestriansAtExit(node->id, conn->toEdgeId))
	{
		gap = Min(gap, Max(0.f, conn->path.totalLength - v.arcPos - length * .5f));
		leaderSpeed = 0.f;
	}
	IDMParams params = recovery; params.v0 = targetSpeed;
	if (v.rightTurnWaitArc >= 0)
	{
		// 停止線を通過した後は対向車・退出側の横断者・滞留車が抜け次第、赤でも退出を完了する。
		const auto* road = network.getEdge(conn->toEdgeId);
		const float crossing = road && toEdge ? (road->nodeA == node->id ? toEdge->stopLineA : toEdge->stopLineB).value_or(0.f) : 0.f;
		if (gap < conn->path.totalLength - v.arcPos + length * .5f + params.s0 + crossing
			|| oncomingStraight(*node, *conn, v, simGraph, network))
		{
			gap = Min(gap, Max(0.f, v.rightTurnWaitArc - v.arcPos) + params.s0);
			leaderSpeed = 0.f;
		}
		else { v.rightTurnWaitArc = -1.f; }
	}
	if (cruise && v.speed > targetSpeed)
	{
		// 継ぎ目で制限が下がるときも急に速度を落とさず、普通のブレーキで近づける。
		IDMParams interaction = params; interaction.v0 = v.speed;
		const float accel = Min(-kOverspeedDeceleration, idmFollowingAcceleration(v.speed, interaction, gap, leaderSpeed));
		v.speed = Max(0.0f, v.speed + static_cast<float>(dt) * accel);
	}
	else { v.speed = Clamp(v.speed + static_cast<float>(dt) * idmFollowingAcceleration(v.speed, params, gap, leaderSpeed), 0.0f, targetSpeed); }
	if (dt > 0) { v.speed = Min(v.speed, Max(0.0f, gap - .15f) / static_cast<float>(dt)); }
	avoidDrivenVehicle(v,dt,network);
	if (v.rightTurnWaitArc >= 0 && dt > 0)
	{
		v.speed = Min(v.speed, Max(0.f, v.rightTurnWaitArc - v.arcPos) / static_cast<float>(dt));
	}
	v.arcPos += v.speed * static_cast<float>(dt);

	if (v.arcPos >= conn->path.totalLength)
	{
		v.currentEdge = conn->toEdgeId;
		v.stoppedAtSign = false;
		v.currentLane = conn->toLaneIndex;
		v.location = VehicleLocation::OnLane;

		const auto* nextEdge = simGraph.getEdge(v.currentEdge);
		if (nextEdge)
		{
			const bool fwd = isForwardLane(*nextEdge, v.currentLane);
			if (v.originBuilding>=0 && v.routeIdx==4 && v.routeWaypoints.size()>=4
				&& simGraph.restAisles.contains(v.routeWaypoints.front().edgeId) && nextEdge->roadType==RoadType::Expressway)
			{
				DBG_LOG(U"[RestVisit] merged car={} bay={} edge={} lane={} speed={:.1f} time={:.1f}"_fmt(
					v.id,v.originBuilding,v.currentEdge,v.currentLane,v.speed,m_lastGameNow));
			}
			const RoadEdge* re = network.getEdge(v.currentEdge);
			const bool isNodeA = re && (re->nodeA == v.connectionNodeId);
			const float cutoff = re ? (isNodeA ? re->cutoffA : re->cutoffB) : 0.0f;
			v.arcPos = fwd
				? (isNodeA ? cutoff : nextEdge->length)
				: (isNodeA ? 0.0f : (nextEdge->length - cutoff));
		}
		else
		{
			v.arcPos = 0.0f;
		}
		v.connectionId = -1;
		v.connectionNodeId = -1;
		m_laneTraffic.reserve(v, v.currentLane);
	}
}

/// @brief 進入元と退出先の横断歩道で歩行者に譲る。進路が未確定なら全方向の横断を待つ。
bool VehicleManager::crossesPedestrians(const Vehicle& v,int nodeId,const SimGraph& graph) const
{
	if (!m_pedestrianCrossings.contains(nodeId)) { return false; }
	if (m_crossingSections.empty() || m_crossingSections.contains(crossingKey(nodeId, -1))
		|| m_crossingSections.contains(crossingKey(nodeId,v.currentEdge))) { return true; }
	const auto* node=graph.getNode(nodeId);
	if (!node) { return true; }
	const int turn=findPlannedConnectionId(v,*node);
	for (const auto& connection : node->laneConnections)
	{
		if (connection.id==turn) { return m_crossingSections.contains(crossingKey(nodeId,connection.toEdgeId)); }
	}
	return true;
}

/// @brief OnLane 状態の車両を IDM + 交通制御で進める
void VehicleManager::advanceOnLane(Vehicle& v, double dt,
                                   const SimGraph& simGraph, const RoadNetwork& network)
{
	const auto* edge = simGraph.getEdge(v.currentEdge);
	if (!edge) return;

	// 通常走行ではまず IDM で基本加速度を決め、その後で信号や停止規制を重ねて
	// 交差点手前の減速や停止状態への遷移を制御する。
	const bool fwdLane = isForwardLane(*edge, v.currentLane);
	const IDMParams params = getDefaultIDMParams(v.type,
		static_cast<float>(edge->speedLimit * m_globalSpeedMultiplier));
	auto neighbors = m_laneTraffic.neighbors(v.currentEdge, v.currentLane, v.arcPos, fwdLane, v.id);
	// 横移動が終わるまでは両方の車線の先行車に追従する。
	if (v.location == VehicleLocation::ChangingLane)
	{
		const auto target = m_laneTraffic.neighbors(v.currentEdge, v.laneTo, v.arcPos, fwdLane, v.id);
		if (target.front && (!neighbors.front || Abs(target.front->arc - v.arcPos) - target.front->length * .5f
			< Abs(neighbors.front->arc - v.arcPos) - neighbors.front->length * .5f))
		{
			neighbors.front = target.front;
		}
	}
	float gap = neighbors.front ? Max(0.0f, Abs(neighbors.front->arc - v.arcPos)
		- (neighbors.front->length + static_cast<float>(TrafficSpawn::vehicleLength(v.type))) * .5f) : 1e9f;
	float accel = idmFollowingAcceleration(v.speed, params, gap, neighbors.front ? neighbors.front->speed : params.v0);
	if (v.speed > params.v0)
	{
		// 制限速度の低い区間へ入った直後は、前の車との間合いの分だけ見て普通のブレーキで落とす。
		IDMParams interaction = params; interaction.v0 = v.speed;
		accel = Min(-kOverspeedDeceleration, idmFollowingAcceleration(v.speed, interaction, gap, neighbors.front ? neighbors.front->speed : v.speed));
	}

	// Approach the destination curb as a stationary virtual leader, stopping at the access point.
	if (v.goalArc >= 0 && v.currentEdge == v.goalEdgeId && v.currentLane == v.goalLane)
	{
		const float remaining = (v.goalArc - v.arcPos) * (fwdLane ? 1.0f : -1.0f);
		if (remaining >= 0) { accel = Min(accel, idmFollowingAcceleration(v.speed, params, remaining + params.s0, 0)); }
	}

	// 出口ノードの交通規制チェック
	const int exitNId = fwdLane ? edge->nodeB : edge->nodeA;
	const TrafficControl ctrl = getEdgeControl(exitNId, v.currentEdge, simGraph);

	const RoadEdge* reStop = network.getEdge(v.currentEdge);
	const float stopCutoff = reStop
		? (fwdLane ? reStop->cutoffB : reStop->cutoffA)
		: 0.0f;
	const float distToMouth = fwdLane
		? (edge->length - stopCutoff - v.arcPos)
		: (v.arcPos - stopCutoff);
	// 停止線がある端では車の前端を停止線の手前に合わせる。IDM は s0 手前で止まるので、その分を足して渡す。
	const auto& stopLine = fwdLane ? edge->stopLineB : edge->stopLineA;
	const float stopLength = static_cast<float>(ctrl == TrafficControl::Signal ? v.contactSize().y : TrafficSpawn::vehicleLength(v.type));
	const float distToStop = stopLine
		? distToMouth - *stopLine - GenerationSettings::get().roadMarkings_vehicleStopMargin
			- stopLength * .5f + params.s0
		: distToMouth - kStopLineOffset;

	// 継ぎ目の先で制限が下がる（本線からランプへ等）ときは、継ぎ目までに平均速度へ落としておく。
	if (distToStop < 200 && v.speed > 1 && v.goalEdgeId != v.currentEdge)
	{
		const auto* node = network.getNode(exitNId);
		const auto* simNode = simGraph.getNode(exitNId);
		const int planned = simNode ? findPlannedConnectionId(v, *simNode) : -1;
		if (node && planned >= 0)
		{
			for (const auto& connection : node->laneConnections)
			{
				if (connection.id != planned) { continue; }
				const auto cruise = jointCruiseSpeed(v.type, *node, connection, simGraph, network, static_cast<float>(m_globalSpeedMultiplier));
				if (cruise && v.speed > *cruise)
				{
					const float distance = Max(1.0f, distToMouth);
					accel = Min(accel, -(v.speed * v.speed - *cruise * *cruise) / (2 * distance));
				}
				break;
			}
		}
	}
	const bool crossing = distToStop > 0 && crossesPedestrians(v,exitNId,simGraph);
	if (crossing)
	{
		// 横断中は停止線に仮想の先行車を置き、車両の通常の制動処理で待つ。
		accel = Min(accel, idmFollowingAcceleration(v.speed, params, stopLine ? distToStop : distToStop + params.s0, 0));
	}
	bool blocked = false;
	Optional<float> signalLimit;
	// 進入先が詰まっているときは交差点手前で待つ。動いている車は到着までに進む距離も見込む。
	if (!neighbors.front && distToMouth < 45 && v.goalEdgeId != v.currentEdge)
	{
		const auto* node = network.getNode(exitNId);
		const auto* simNode = simGraph.getNode(exitNId);
		const int planned = simNode ? findPlannedConnectionId(v, *simNode) : -1;
		if (node && planned >= 0)
		{
			for (const auto& connection : node->laneConnections)
			{
				if (connection.id != planned) { continue; }
				const auto* next = simGraph.getEdge(connection.toEdgeId);
				const auto* road = network.getEdge(connection.toEdgeId);
				if (!next || !road) { break; }
				const bool forward = isForwardLane(*next, connection.toLaneIndex);
				const float entry = forward ? road->cutoffA : next->length - road->cutoffB;
				const auto queue = m_laneTraffic.neighbors(next->id, connection.toLaneIndex, entry, forward, v.id);
				const float length = static_cast<float>(TrafficSpawn::vehicleLength(v.type));
				const float arrival = Clamp((distToMouth + connection.path.totalLength) / Max(v.speed, 5.f), 0.f, 2.f);
				const bool full = queue.front && Abs(queue.front->arc - entry) + queue.front->speed * arrival
					< length + queue.front->length * .5f + params.s0;
				const bool right = ctrl == TrafficControl::Signal && classifyTurn(simGraph, connection) == TurnType::Right;
				float waitArc = -1.f;
				if (full || ((right || distToMouth < 12) && !canEnter(*node, connection, v, simGraph, network, waitArc)))
				{
					blocked = true;
					if (right && stopLine)
					{
						signalLimit = JunctionCrossings::stopLimit(distToMouth, *stopLine, stopLength,
							GenerationSettings::get().roadMarkings_vehicleStopMargin);
					}
					if (const auto braking = stopLineAccel(v.speed, distToStop, 50, params)) { accel = Min(accel, *braking); }
					gap = Min(gap, Max(0.f, distToMouth - length * .5f));
				}
				break;
			}
		}
	}

	switch (ctrl)
	{
	case TrafficControl::None:
		break;

	case TrafficControl::Signal:
	{
		const TrafficLight* tl = getTrafficLight(exitNId);
		const auto* exitNode = simGraph.getNode(exitNId);
		if (tl && exitNode)
		{
			// これから使う LaneConnection を先読みして判定。
			// 経路あり: findPlannedConnectionId が一意に特定。
			// 経路なし or 一致なし: 現在車線から出る candidate のうち一つでも青なら進入 OK（案 β）。
			const int planned = findPlannedConnectionId(v, *exitNode);

			bool anyMatch = false;
			bool anyGreen = false;
			if (planned >= 0)
			{
				anyMatch = true;
				anyGreen = tl->isGreen(planned);
			}
			else
			{
				for (const auto& conn : exitNode->laneConnections)
				{
					if (conn.fromEdgeId == v.currentEdge && conn.fromLaneIndex == v.currentLane)
					{
						anyMatch = true;
						if (tl->isGreen(conn.id)) { anyGreen = true; break; }
					}
				}
			}

			if (stopLine && ((anyMatch && !anyGreen) || tl->vehiclesStopped() || (tl->crossings().separated() && !anyGreen)))
			{
				signalLimit = JunctionCrossings::stopLimit(distToMouth, *stopLine, stopLength,
					GenerationSettings::get().roadMarkings_vehicleStopMargin);
				if (!signalLimit) { break; }
			}
			if ((anyMatch && !anyGreen) || signalLimit)
			{
				if (const auto a = stopLineAccel(v.speed, distToStop, kSignalStopDist, params))
					accel = Min(accel, *a);
			}
		}
		break;
	}

	case TrafficControl::Stop:
		// IDM の仮想先行車から s0 離れた点が停止位置。車種によって s0 は異なる。
		if (v.stoppedAtSign)
		{
			if (v.speed < kStopArrivalThreshold)
			{
				// 横断待ちで止まっていた本線車も再発進する。短い切れ目に釣られて停止線を越えない。
				constexpr float kRecheckSeconds = .55f;
				if (crossing || blocked || hasConflictingTraffic(v,exitNId,simGraph,network))
				{
					v.stopSignWait = kRecheckSeconds;
				}
				else { v.stopSignWait = Max(0.f, v.stopSignWait - static_cast<float>(dt)); }
				if (v.stopSignWait > 0.f)
				{
					v.speed = 0;
					return;
				}
			}
			break;
		}
		if (const auto a = stopLineAccel(v.speed, distToStop, kStopSignDist + params.s0, params))
			accel = Min(accel, *a);
		if (distToStop <= params.s0 + .35f && v.speed < kStopArrivalThreshold)
		{
			v.speed = 0.0f;
			v.state = VehicleState::WaitingStopSign;
			v.stopSignWait = kStopSignWait;
			return;
		}
		break;

	case TrafficControl::Yield:
		if (distToStop > 0.0f && distToStop < kYieldDist
			&& hasConflictingTraffic(v, exitNId, simGraph, network))
		{
			if (const auto a = stopLineAccel(v.speed, distToStop, kYieldDist, params))
				accel = Min(accel, *a);
		}
		break;
	}

	Optional<float> gateLimit;
	for (const auto& gate : network.levelCrossings)
	{
		if (const auto limit = gate.stop(v.currentEdge,v.arcPos,fwdLane,stopLength*.5f))
		{
			gateLimit = Min(gateLimit.value_or(Math::InfF),*limit);
			accel = Min(accel,idmFollowingAcceleration(v.speed,params,*limit+params.s0,0));
		}
	}
	v.speed = static_cast<float>(Clamp(
		static_cast<double>(v.speed) + accel * dt,
		0.0, static_cast<double>(Max(params.v0, v.speed))));

	avoidDrivenVehicle(v,dt,network);
	float advance = Min(v.speed * static_cast<float>(dt), Max(0.0f, gap - .15f));
	if (signalLimit) { advance = Min(advance, *signalLimit); }
	if (gateLimit) { advance = Min(advance,*gateLimit); }
	if (dt > 0) { v.speed = Min(v.speed, advance / static_cast<float>(dt)); }
	if (v.goalArc >= 0 && v.currentEdge == v.goalEdgeId && v.currentLane == v.goalLane)
	{
		const float remaining = (v.goalArc - v.arcPos) * (fwdLane ? 1.0f : -1.0f);
		if (remaining >= -.5f && remaining <= advance + .5f)
		{
			v.arcPos = v.goalArc;
			v.speed = 0;
			if (v.type==VehicleType::Bus && v.busNextStopIdx==0 && m_busReturns.contains(v.id))
			{
				auto& route=m_busReturns.at(v.id);
				route.atStop=true;
				const auto& station=route.entry;
				DBG_LOG(U"[StationBus] curb line={} bus={} edge={} arc={:.1f} time={:.1f}"_fmt(
					v.busRouteId,v.id,v.currentEdge,v.arcPos,m_lastGameNow));
				v.goalEdgeId=station.edgeId;
				v.goalLane=station.lane;
				v.goalArc=station.arc;
				v.busNextStopIdx=1;
				v.state=VehicleState::WaitingBusStop;
				v.busWaitRemaining=8.f;
				v.routeWaypoints=route.inward;
				v.routeIdx=0;
				v.routeRequested=false;
				return;
			}
			v.tripCompleted = !(v.passengerId>=0 && m_busyParking.contains(v.destinationBuilding));
			return;
		}
	}
	if (fwdLane)
		v.arcPos += advance;
	else
		v.arcPos -= advance;

	// エッジ端ではなく cutoff に達した時点で、この区間の走行は終了とみなす。
	const RoadEdge* re = network.getEdge(v.currentEdge);
	const float exitCutoff = re
		? (fwdLane ? re->cutoffB : re->cutoffA)
		: 0.0f;
	const bool reachedEnd = fwdLane
		? (v.arcPos >= edge->length - exitCutoff)
		: (v.arcPos <= exitCutoff);

	if (reachedEnd)
	{
		v.arcPos = fwdLane ? edge->length - exitCutoff : exitCutoff;
		transitToNextWaypoint(v, simGraph, network);
	}
}

void VehicleManager::advanceOnSegment(Vehicle& v, double dt,
                                      const SimGraph& simGraph, const RoadNetwork& network)
{
	if (v.location == VehicleLocation::OnConnection)
		advanceOnConnection(v, dt, simGraph, network);
	else
		advanceOnLane(v, dt, simGraph, network);
}

namespace
{
	/// @brief 車両を Connection に遷移させる
	/// @details 交差点では少し速度を落とす。道路の継ぎ目（joint）はそのままの速度で入る。
	void enterConnection(Vehicle& v, int exitNodeId, int connectionId, bool joint)
	{
		v.location         = VehicleLocation::OnConnection;
		v.connectionNodeId = exitNodeId;
		v.connectionId     = connectionId;
		v.arcPos           = 0.0f;
		if (!joint) { v.speed *= kConnectionSpeedFactor; }
	}

	/// @brief 車両を指定エッジに直接遷移させる（Connection なし）
	bool enterEdgeDirect(LaneVehicleIndex& traffic, Vehicle& v, int edgeId, int laneIndex,
	                     float arcPos, float estimatedTime)
	{
		// 接続曲線がない区間でも、同じフレームに合流する車同士の車長と車間を確保する。
		const auto pair = traffic.neighbors(edgeId, laneIndex, arcPos, true, v.id);
		for (const auto& other : { pair.front, pair.rear })
		{
			if (other && Abs(other->arc - arcPos) < (TrafficSpawn::vehicleLength(v.type) + other->length) * .5 + .5)
			{
				v.speed = 0;
				return false;
			}
		}
		v.currentEdge      = edgeId;
		v.stoppedAtSign    = false;
		v.currentLane      = laneIndex;
		v.arcPos           = arcPos;
		v.dormantTotalTime = estimatedTime;
		v.location         = VehicleLocation::OnLane;
		v.speed           *= kDirectTransitFactor;
		traffic.reserve(v, laneIndex);
		return true;
	}

	/// @brief routeWaypoints から「現在エッジと異なる最初のウェイポイント」を返す
	const RouteWaypoint* findNextDifferentWaypoint(const Vehicle& v)
	{
		for (int i = v.routeIdx; i < static_cast<int>(v.routeWaypoints.size()); ++i)
		{
			if (v.routeWaypoints[i].edgeId != v.currentEdge)
				return &v.routeWaypoints[i];
		}
		return nullptr;
	}

	/// @brief 経路の次ウェイポイントが要求する車線（targetLane）を返す
	/// @details 詳細は plan/19_vehicle_movement_spec.md §7 参照。
	/// @return 必要な fromLaneIndex (-1 = 経路駆動車線変更不要 / 必要情報なし)
	int findRouteTargetLane(const Vehicle& v, const SimGraph& simGraph, int projected)
	{
		const RouteWaypoint* wp = findNextDifferentWaypoint(v);
		if (!wp) return -1;

		const auto* edge = simGraph.getEdge(v.currentEdge);
		if (!edge) return -1;

		const int exitNId = isForwardLane(*edge, v.currentLane) ? edge->nodeB : edge->nodeA;
		const auto* node = simGraph.getNode(exitNId);
		if (!node) return -1;

		// 次区間が短いときは、さらに先の分岐や右左折に入れる車線から逆にたどる。
		// 並行車線のまま継ぎ目を越せる場合は経路探索が偶然選んだ車線に寄せない。
		const float horizon=Max(75.f,Max(v.speed,edge->speedLimit/3.6f)*10);
		float length=0;
		const auto* last=wp;
		while (last+1<v.routeWaypoints.data()+v.routeWaypoints.size() && last-wp<5)
		{
			const auto* next=simGraph.getEdge(last->edgeId);
			if (!next || (length+=next->length)>horizon) { break; }
			++last;
		}
		int target=last->edgeId==v.goalEdgeId ? v.goalLane : -1;
		for (const auto* step=last;;--step)
		{
			const auto* source=step==wp ? edge : simGraph.getEdge((step-1)->edgeId);
			if (!source) { return -1; }
			const int lane=step==wp ? (projected>=0 ? projected : v.currentLane) : (step-1)->laneIndex;
			const auto* joint=step==wp ? node : simGraph.getNode(isForwardLane(*source,lane) ? source->nodeB : source->nodeA);
			if (!joint) { return -1; }
			int best=-1,score=INT_MAX;
			for (const auto& c : joint->laneConnections)
			{
				if (c.fromEdgeId!=source->id || c.toEdgeId!=step->edgeId || !TrafficSpawn::laneOpen(*source,c.fromLaneIndex)) { continue; }
				const int cost=(target>=0 ? 16*Abs(target-c.toLaneIndex) : 0)+Abs(c.fromLaneIndex-lane);
				if (cost<score) { best=c.fromLaneIndex; score=cost; }
			}
			if (step==wp) { return best; }
			if (best==lane && target<0)
			{
				// この先も並行して進める限り、探索時の仮の車線番号を戻り先にしない。
				const auto choices=std::count_if(joint->laneConnections.begin(),joint->laneConnections.end(),[&](const auto& c)
				{
					return c.fromEdgeId==source->id && c.toEdgeId==step->edgeId && c.fromLaneIndex!=lane;
				});
				if (choices) { continue; }
			}
			target=best;
		}
	}

	/// @brief 希望車線を逃しても、現車線から物理的につながる経路しか選ばない。
	const LaneConnection* connectedTurn(const Vehicle& v,const SimGraph::Node& node,const RouteWaypoint& wp)
	{
		const LaneConnection* alternate=nullptr;
		for (const auto& c : node.laneConnections)
		{
			if (c.fromEdgeId!=v.currentEdge || c.fromLaneIndex!=v.currentLane || c.toEdgeId!=wp.edgeId) { continue; }
			if (c.toLaneIndex==wp.laneIndex) { return &c; }
			if (!alternate || Abs(c.toLaneIndex-wp.laneIndex)<Abs(alternate->toLaneIndex-wp.laneIndex)) { alternate=&c; }
		}
		return alternate;
	}

	/// @brief 信号判定用に、車両がこの先使う LaneConnection を経路から特定する
	/// @details 詳細は plan/19_vehicle_movement_spec.md §6 参照。
	/// @return 経路一致した LaneConnection ID (-1 = 経路なし、または現在車線から行けない)
	int findPlannedConnectionId(const Vehicle& v, const SimGraph::Node& node)
	{
		const RouteWaypoint* wp = findNextDifferentWaypoint(v);
		if (!wp) return -1;

		const auto* turn=connectedTurn(v,node,*wp);
		return turn ? turn->id : -1;
	}

	/// @brief 出口ノード ID を求める
	int getExitNodeId(const Vehicle& v, const SimGraph::Edge& edge)
	{
		return isForwardLane(edge, v.currentLane) ? edge.nodeB : edge.nodeA;
	}
}

bool VehicleManager::transitToNextWaypoint(Vehicle& v, const SimGraph& simGraph, const RoadNetwork& network)
{
	// 経路列を前から消化し、交差点接続が定義されている時は Connection を優先し、
	// そうでなければウェイポイント上のエッジへ直接遷移する。
	while (v.routeIdx < static_cast<int>(v.routeWaypoints.size()))
	{
		const auto& wp = v.routeWaypoints[v.routeIdx++];
		if (wp.edgeId == v.currentEdge) continue;

		const auto* edge = simGraph.getEdge(v.currentEdge);
		if (edge)
		{
			const int exitNId = getExitNodeId(v, *edge);
			const RoadNode* node = network.getNode(exitNId);
			const auto* joint=simGraph.getNode(exitNId);
			if (node && joint && !joint->laneConnections.isEmpty())
			{
				const auto* turn=connectedTurn(v,*joint,wp);
				if (!turn)
				{
					// 出口を逃した車は現車線の進路を保ち、交差点を出てから目的地へ再探索。
					// 横の車線へ直接飛ぶことも、分岐の先端で急停止して待ち続けることもしない。
					for (const auto& c : joint->laneConnections)
					{
						const auto* next=simGraph.getEdge(c.toEdgeId);
						if (const auto* light=getTrafficLight(exitNId); light && !light->isGreen(c.id)) { continue; }
						if (c.fromEdgeId!=v.currentEdge || c.fromLaneIndex!=v.currentLane || !next
							|| simGraph.restEntrances.contains(c.toEdgeId) || !TrafficSpawn::laneOpen(*next,c.toLaneIndex)) { continue; }
						turn=&c;
						if (classifyTurn(simGraph,c)==TurnType::Straight) { break; }
					}
				}
				if (!turn) { --v.routeIdx; v.speed=0; return false; }
				float waitArc;
				if (!canEnter(*node,*turn,v,simGraph,network,waitArc)) { --v.routeIdx; v.speed=0; return false; }
				if (turn->toEdgeId!=wp.edgeId) { v.routeWaypoints.clear(); v.routeIdx=0; }
				v.rightTurnWaitArc=waitArc;
				enterConnection(v,exitNId,turn->id,jointCruiseSpeed(v.type,*node,*turn,simGraph,network,1).has_value());
				m_laneTraffic.reserveConnection(v);
				return true;
			}
		}

		if (enterEdgeDirect(m_laneTraffic, v, wp.edgeId, wp.laneIndex, wp.entryArcPos, wp.estimatedTimeSec)) { return true; }
		--v.routeIdx;
		return false;
	}

	if (!v.routeWaypoints.isEmpty())
	{
		if (v.type == VehicleType::Bus && v.busStopEdgeIds.size() >= 2)
		{
			v.busNextStopIdx = (v.busNextStopIdx + 1)
				% static_cast<int>(v.busStopEdgeIds.size());
			v.goalEdgeId = v.busStopEdgeIds[v.busNextStopIdx];
			v.routeWaypoints.clear();
			v.routeIdx = 0;
			v.routeRequested = false;
			v.state = VehicleState::WaitingBusStop;
			v.busWaitRemaining = 15.0f;
			v.speed = 0.0f;
			return false;
		}

		if (v.goalArc >= 0)
		{
			v.routeWaypoints.clear(); v.routeIdx = 0; v.routeRequested = false;
			v.goalEdgeId = -1; v.goalArc = -1; v.goalLane = -1;
			return false;
		}
		v.tripCompleted = true;
		return false;
	}

	return fallbackRandomTransit(v, simGraph, network);
}

bool VehicleManager::fallbackRandomTransit(Vehicle& v,
                                           const SimGraph& simGraph, const RoadNetwork& network)
{
	const auto* edge = simGraph.getEdge(v.currentEdge);
	if (!edge) { v.currentEdge = -1; return false; }

	const int exitNId = getExitNodeId(v, *edge);
	const RoadNode* node = network.getNode(exitNId);
	if (!node) { v.currentEdge = -1; return false; }

	// LaneConnection から候補を探す
	Array<const LaneConnection*> candidates;
	for (const auto& conn : node->laneConnections)
	{
		if (conn.fromEdgeId == v.currentEdge && conn.fromLaneIndex == v.currentLane && !simGraph.restEntrances.contains(conn.toEdgeId))
			candidates << &conn;
	}

	// 経路が切れても、まずは既存の LaneConnection を使ってネットワーク上に留める。
	// それも無理な簡易ノードだけ、接続エッジへの直接遷移で交通流を維持する。
	if (!candidates.isEmpty())
	{
		// 経路未定の車も、同じ車線の直進だけが青のときに赤の右折へ進ませない。
		// 停止線を越えて全赤に変わった場合は、交差点内に残さず退出させる。
		if (const auto* light = getTrafficLight(node->id))
		{
			const auto green = [&](const LaneConnection* c) { return light->isGreen(c->id); };
			if (candidates.any(green)) { candidates.remove_if([&](const auto* c) { return !green(c); }); }
		}
		const auto* conn = candidates[Random(0, static_cast<int>(candidates.size()) - 1)];
		float waitArc;
		if (!canEnter(*node, *conn, v, simGraph, network, waitArc)) { v.speed = 0; return false; }
		v.rightTurnWaitArc = waitArc;
		enterConnection(v, exitNId, conn->id, jointCruiseSpeed(v.type, *node, *conn, simGraph, network, 1).has_value()); m_laneTraffic.reserveConnection(v);
		return true;
	}

	const auto* exitNode = simGraph.getNode(exitNId);
	if (!exitNode) { v.currentEdge = -1; return false; }

	Array<int> edgeCandidates;
	for (const int eid : exitNode->edgeIds)
		if (eid != v.currentEdge && !simGraph.restEntrances.contains(eid)) edgeCandidates << eid;

	if (edgeCandidates.isEmpty()) { v.currentEdge = -1; return false; }

	const int nextEdge = edgeCandidates[Random(0, static_cast<int>(edgeCandidates.size()) - 1)];
	const auto* nextE = simGraph.getEdge(nextEdge);

	if (nextE)
	{
		const bool enterAtA = (nextE->nodeA == exitNId);
		const LaneDir needDir = enterAtA ? LaneDir::Forward : LaneDir::Backward;
		int lane = 0;
		for (int i = 0; i < static_cast<int>(nextE->lanes.size()); ++i)
		{
			if (nextE->lanes[i].dir == needDir &&
				(nextE->lanes[i].allows(TransportMode::Road) && (nextE->lanes[i].op == OpState::Open || nextE->lanes[i].op == OpState::Provisional)))
			{ lane = i; break; }
		}
		const float arcPos = enterAtA ? 0.0f : nextE->length;
		const float estTime = nextE->length / Max(1.0f, nextE->speedLimit / kKmhToMps);
		return enterEdgeDirect(m_laneTraffic, v, nextEdge, lane, arcPos, estTime);
	}
	return enterEdgeDirect(m_laneTraffic, v, nextEdge, 0, 0.0f, kDefaultDormantTime);
}

// ===== 車線変更 =====

void VehicleManager::tryLaneChange(Vehicle& v, const SimGraph& simGraph, const RoadNetwork& roads, int routedLane)
{
	if (v.currentEdge == -1) return;
	const auto* edge = simGraph.getEdge(v.currentEdge);
	if (!edge) return;

	const bool fwdLane = isForwardLane(*edge, v.currentLane);
	const IDMParams baseParams = getDefaultIDMParams(v.type, edge->speedLimit);

	// 車線変更の期限は中心点ではなく、交差点の接続曲線が始まる切り口。
	const auto* road = roads.getEdge(v.currentEdge);
	const float cutoff = road ? (fwdLane ? road->cutoffB : road->cutoffA) : 0.f;
	const float distToExit = Max(0.f, (fwdLane ? edge->length - v.arcPos : v.arcPos) - cutoff);

	const bool goal=v.goalArc>=0 && v.currentEdge==v.goalEdgeId;
	const int wanted=goal ? v.goalLane : routedLane;
	const float room=goal ? Min(distToExit,(v.goalArc-v.arcPos)*(fwdLane?1.f:-1.f)) : distToExit;
	if (v.speed<1.f || room<20.f || v.state!=VehicleState::Moving) { return; }
	const float duration=laneChangeDuration(v.speed);
	// 加速中でも切り口より前で横移動が終わる長さを確保。低速では進んだ距離で補間する。
	const float fastest=Max(v.speed,Min(baseParams.v0,v.speed+baseParams.aMax*duration));
	const float distance=Max(16.f,duration*fastest);
	if (room<distance+5.f) { return; }
	const auto current=m_laneTraffic.neighbors(v.currentEdge,v.currentLane,v.arcPos,fwdLane,v.id);
	const float length=static_cast<float>(TrafficSpawn::vehicleLength(v.type));
	const auto gap=[&](const LaneVehicleIndex::Occupant& other)
	{
		return Abs(other.arc-v.arcPos)-(other.length+length)*.5f;
	};
	const auto begin=[&](int target)
	{
		if (!TrafficSpawn::laneOpen(*edge,target) || isForwardLane(*edge,target)!=fwdLane) { return false; }
		// 料金所とその前後のように、車線間に島がある断面では、空きがあっても隣へ移れない。
		if (road && InRange(target,0,static_cast<int>(road->lanes.size())-1)
			&& InRange(v.currentLane,0,static_cast<int>(road->lanes.size())-1))
		{
			const auto& leftLane=road->lanes[Min(v.currentLane,target)];
			const auto& rightLane=road->lanes[Max(v.currentLane,target)];
			if (Max(rightLane.offsetA_L-leftLane.offsetA_R,rightLane.offsetB_L-leftLane.offsetB_R)>.5f) { return false; }
		}
		if (wanted==v.currentLane && findRouteTargetLane(v,simGraph,target)!=target) { return false; }
		const auto pair=m_laneTraffic.neighbors(v.currentEdge,target,v.arcPos,fwdLane,v.id);
		// 双方のバンパー間で判定する。接近している間に縮む距離と、速度差を解消する制動距離を確保。
		const auto safe=[&](float actual,float follower,float leader)
		{
			const float closing=Max(0.f,follower-leader);
			const float reserve=baseParams.s0+baseParams.T*follower;
			return actual >= reserve+Max(duration*closing,closing*closing/(2*baseParams.b));
		};
		if (pair.front && !safe(gap(*pair.front),v.speed,pair.front->speed)) { return false; }
		const float slow=current.front ? Min(current.front->speed,v.speed) : v.speed;
		if (pair.rear && !safe(gap(*pair.rear),pair.rear->speed,slow)) { return false; }
		v.laneChangeDuration=duration;
		v.location=VehicleLocation::ChangingLane;
		v.laneFrom=v.currentLane; v.laneTo=target; v.laneChangeBlend=0;
		m_laneTraffic.reserve(v,target);
		return true;
	};
	if (wanted>=0 && wanted!=v.currentLane)
	{
		begin(v.currentLane+(wanted>v.currentLane ? 1 : -1));
		return;
	}
	if (goal || room<distance+kLaneChangeMinExitDist) { return; }
	const int left=fwdLane ? -1 : 1;
	// 戻った先で直ちに同じ車を追い越すことのないよう、先行車の速度も見る。
	const auto slower=[&](const LaneVehicleIndex::Neighbors& lane)
	{
		return lane.front && lane.front->speed+2.f<baseParams.v0
			&& gap(*lane.front)<baseParams.s0+baseParams.T*v.speed+duration*Max(1.f,v.speed-lane.front->speed);
	};
	const int keep=v.currentLane+left;
	if (TrafficSpawn::laneOpen(*edge,keep) && !slower(m_laneTraffic.neighbors(v.currentEdge,keep,v.arcPos,fwdLane,v.id))
		&& begin(keep)) { return; }
	if (slower(current) && RandomBool(kLaneChangeProbability)) { begin(v.currentLane-left); }
}

// ===== 信号機 =====

void VehicleManager::buildTrafficLights(const SimGraph& simGraph, const RoadNetwork* network)
{
	m_trafficLights.clear();
	for (const auto& [nid, node] : simGraph.nodes)
	{
		// 信号制御対象のノードだけを拾い、phase は明示定義を最優先、
		// 無ければ道路側の既定定義で補う。
		Array<int> signalEdges;
		for (const int eid : node.edgeIds)
		{
			const auto it = node.edgeControl.find(eid);
			if (it != node.edgeControl.end() && it->second == TrafficControl::Signal)
			{
				if (simGraph.getEdge(eid)) signalEdges << eid;
			}
		}
		if (static_cast<int>(signalEdges.size()) < kMinEdgesForSignal) continue;

		Array<SignalPhase> phases;
		const RoadNode* rn = network ? network->getNode(nid) : nullptr;
		if (rn && rn->signalPlacement && !rn->signalPlacement->phases.isEmpty())
		{
			phases = convertPhaseDefs(rn->signalPlacement->phases);
		}
		else if (rn && network)
		{
			phases = convertPhaseDefs(network->buildDefaultSignalPhases(nid));
		}
		else
		{
			phases = buildAllGreenPhase(node.laneConnections);
		}
		m_trafficLights.emplace(node.id, TrafficLight{ node.id, std::move(phases),
			rn ? JunctionCrossings::build(*network, *rn) : JunctionCrossings::Plan{} });
	}
}

void VehicleManager::rebuildTrafficLightForNode(int nodeId, const SimGraph& simGraph, const RoadNetwork& network)
{
	m_trafficLights.erase(nodeId);

	const SimGraph::Node* node = simGraph.getNode(nodeId);
	if (!node) return;

	Array<int> signalEdges;
	for (const int eid : node->edgeIds)
	{
		const auto it = node->edgeControl.find(eid);
		if (it != node->edgeControl.end() && it->second == TrafficControl::Signal)
		{
			if (simGraph.getEdge(eid)) signalEdges << eid;
		}
	}
	if (static_cast<int>(signalEdges.size()) < kMinEdgesForSignal) return;

	Array<SignalPhase> phases;
	const RoadNode* roadNode = network.getNode(nodeId);
	if (roadNode && roadNode->signalPlacement && !roadNode->signalPlacement->phases.isEmpty())
	{
		phases = convertPhaseDefs(roadNode->signalPlacement->phases);
	}
	else
	{
		phases = convertPhaseDefs(network.buildDefaultSignalPhases(nodeId));
	}

	m_trafficLights.emplace(nodeId, TrafficLight{ nodeId, std::move(phases),
		roadNode ? JunctionCrossings::build(network, *roadNode) : JunctionCrossings::Plan{} });
}

void VehicleManager::updateTrafficLights(GameTime gameNow, const SimGraph& graph)
{
	for (auto& [nid, tl] : m_trafficLights)
	{
		if (!tl.crossings().separated())
		{
			tl.update(gameNow);
			continue;
		}
		const bool occupied = JunctionCrossings::occupied(nid, tl.crossings(), m_laneTraffic, graph, m_drivenVehicle);
		tl.update(gameNow, occupied, m_pedestrianCrossings.contains(nid));
	}
}

const TrafficLight* VehicleManager::getTrafficLight(int nodeId) const
{
	const auto it = m_trafficLights.find(nodeId);
	return (it != m_trafficLights.end()) ? &it->second : nullptr;
}

// ===== 交通規制ヘルパー =====

TrafficControl VehicleManager::getEdgeControl(int nodeId, int edgeId, const SimGraph& simGraph) const
{
	const auto* node = simGraph.getNode(nodeId);
	if (!node) return TrafficControl::None;

	const auto it = node->edgeControl.find(edgeId);
	if (it != node->edgeControl.end())
		return it->second;

	return TrafficControl::None;
}

/// @brief 一時停止や譲れの後に、交差・合流する本線車との間に発進の余裕があるかを調べる。
bool VehicleManager::hasConflictingTraffic(const Vehicle& v, int nodeId,
                                           const SimGraph& simGraph, const RoadNetwork& network) const
{
	const auto* node = simGraph.getNode(nodeId);
	if (!node) return false;

	const auto plannedTurn = [&](const Vehicle& car) -> const LaneConnection*
	{
		const int id = car.location == VehicleLocation::OnConnection ? car.connectionId : findPlannedConnectionId(car, *node);
		for (const auto& turn : node->laneConnections) { if (turn.id == id) { return &turn; } }
		return nullptr;
	};
	const auto* incoming = plannedTurn(v);
	for (const int nearbyEdge : node->edgeIds)
	{
		if (nearbyEdge == v.currentEdge) { continue; }
		const auto* approach = simGraph.getEdge(nearbyEdge);
		if (!approach) { continue; }
		const auto control = getEdgeControl(nodeId, nearbyEdge, simGraph);
		const auto* priority = approach->roadType == RoadType::Arterial && control == TrafficControl::None
			? network.getEdge(nearbyEdge) : nullptr;
		for (const size_t index : m_laneTraffic.edgeVehicles(nearbyEdge))
		{
			const auto& other = m_vehicles[index];
			if (other.id == v.id || other.currentEdge != nearbyEdge) { continue; }
			// 交差点内の車は進入時の予約で確認する。ここではこれから入ってくる優先車だけを見る。
			if (other.location == VehicleLocation::OnConnection || getExitNodeId(other, *approach) != nodeId) { continue; }
			const float distance = isForwardLane(*approach, other.currentLane) ? approach->length - other.arcPos : other.arcPos;
			// 停止線から発進して交差点を抜ける間に、幹線の車の先端が交差点入口へ届くなら待つ。
			constexpr float kStartSeconds = 3.6f;
			float lookAhead = kYieldDist;
			if (priority)
			{
				const float cutoff = priority->nodeA == nodeId ? priority->cutoffA : priority->cutoffB;
				const float nose = static_cast<float>(TrafficSpawn::vehicleLength(other.type)) * .5f;
				lookAhead = Max(lookAhead, cutoff + nose + other.speed * kStartSeconds);
			}
			if (distance > lookAhead) { continue; }
			if (other.speed < kStopArrivalThreshold)
			{
				// 赤信号や渋滞で停車した車まで待ち続けない。同時に一時停止した場合は順番をそろえる。
				if (other.state == VehicleState::WaitingStopSign || other.id > v.id) { continue; }
				if (control != TrafficControl::Yield && !(control == TrafficControl::Stop && other.stoppedAtSign)) { continue; }
			}
			const auto* turn = plannedTurn(other);
			if (!incoming || !turn || pathsConflict(*incoming, *turn, 0)) { return true; }
		}
	}
	return false;
}

/// @brief 実際に止まっている車の台数と列の長さから、方向別の遅れを見積もる。
void VehicleManager::reportQueues(double dt,const RoadNetwork& network)
{
	if (dt<=0 || (m_queueTimer-=dt)>0) { return; }
	m_queueTimer=8.;
	for (const auto& car : m_vehicles)
	{
		if (car.location!=VehicleLocation::OnLane || car.speed>1.f || car.currentEdge<0 || car.tripCompleted) { continue; }
		auto& queue=m_queues[LaneVehicleIndex::key(car.currentEdge,car.currentLane)];
		queue.meters+=static_cast<float>(TrafficSpawn::vehicleLength(car.type))+1.8f;
		++queue.count;
	}
	QueueUpdate update;
	Array<uint64> expired;
	for (auto& [key,queue] : m_queues)
	{
		const int edge=static_cast<int>(key>>32),lane=static_cast<int>(static_cast<uint32>(key));
		const auto* road=network.getEdge(edge);
		// 車列の発進に要する時間に、列が前の交差点まで伸びた場合の信号待ちを加える。
		const float usable=road ? Max(7.f,road->length-road->cutoffA-road->cutoffB) : 7.f;
		const float spill=Clamp((queue.meters/usable-.45f)/.40f,0.f,1.f);
		const float delay=2.2f*queue.count+spill*24.f;
		const float previous=queue.delay;
		queue.delay=.6f*previous+.4f*delay;
		queue.meters=0; queue.count=0;
		if (!road || queue.delay<.7f) { queue.delay=0; expired << key; }
		if (queue.delay>0 || previous>0) { update.lanes << QueueUpdate::LaneWait{edge,lane,queue.delay}; }
	}
	for (const uint64 key : expired) { m_queues.erase(key); }
	if (!update.lanes.isEmpty()) { m_pendingRequests << SimRequest{std::move(update)}; }
}

// ===== 経路リクエスト =====

void VehicleManager::requestRoute(Vehicle& v, const SimGraph& simGraph)
{
	if (v.goalEdgeId < 0)
	{
		if (!assignBuildingGoal(v, simGraph)) { return; }
	}
	if (v.goalEdgeId == v.currentEdge && v.goalArc >= 0) { return; }

	RouteRequest req;
	req.vehicleId = v.id;
	req.startEdge = v.currentEdge;
	req.startLane = v.currentLane;
	req.goalEdge  = v.goalEdgeId;
	req.goalLane = v.goalLane;

	m_pendingRequests << SimRequest{ req };
	v.routeRequested = true;
}
