#include "TrainManager.hpp"
#include <bit>
#include "TrainNetwork.hpp"
#include "TrainConsist.hpp"
#include "RailTimetable.hpp"
#include "../debug/DebugLog.hpp"

namespace
{
	/// @brief 停車順を実際の運行方向へ変換する。呼び出し側が範囲を検査する。
	const StopEntry& serviceStop(const TrainSchedule& schedule, size_t index, bool reverse)
	{
		return schedule.stops[reverse ? schedule.stops.size() - 1 - index : index];
	}

	/// @brief 前区間と同じ側の軌道を次の閉塞でも選ぶ。
	Optional<float> exitOffset(const RoadEdge& edge, const Train& train)
	{
		const auto lane = TransportCrossSection::reservedRailLane(edge, train.forward, train.id);
		if (!lane) { return none; }
		return TransportCrossSection::travelOffset(edge.lanes[*lane], train.forward, true);
	}

	float brakingSpeed(float distance, float deceleration)
	{
		// 駅端点まで到達させるため、制動曲線の終端にも小さな速度を残す。
		constexpr float kMinimumSpeedSquared = 0.01f;
		return Math::Sqrt(Max(kMinimumSpeedSquared, 2 * deceleration * distance));
	}
}

void TrainManager::init(TrainNetwork* network)
{
	m_network = network;
	m_trains.clear();
	m_nextId = 0;
	m_stopEvents.clear();
	if (!m_network) { return; }
	for (const auto& edge : m_network->edges())
	{
		if (auto* current = m_network->getEdge(edge.id)) { current->occupiedBy = -1; for (auto& lane : current->lanes) { lane.reservedBy = -1; } }
	}
}

void TrainManager::finishService(Train& train)
{
	for (const int id : train.routeEdges) { m_network->releaseOccupy(id, train.id); }
	if (m_passengerEventsEnabled) { m_stopEvents << StopEvent{train.id,-1,train.position,true}; }
	train.currentEdge = -1;
}

void TrainManager::updatePosition(Train& train)
{
	if (const auto curve = m_network->getBezier(train.currentEdge))
	{
		const float arc = train.forward ? train.arcPos : curve->totalLength - train.arcPos;
		const auto* edge = m_network->getEdge(train.currentEdge);
		const auto lane = TransportCrossSection::reservedRailLane(*edge, train.forward, train.id);
		if (!lane) { finishService(train); return; }
		train.position = TransportCrossSection::lanePosition(*edge, *curve, arc, *lane);
		const Vec3 tangent = curve->tangentAt(arc) * (train.forward ? 1 : -1);
		train.heading = static_cast<float>(Math::Atan2(tangent.x, tangent.z));
	}
}

void TrainManager::addTrain(Train train)
{
	if (m_network && train.currentEdge >= 0 && !m_network->tryOccupy(train.currentEdge, m_nextId, train.forward, none, train.serviceStops)) { return; }
	train.id = m_nextId++;
	m_trains << std::move(train);
}

void TrainManager::update(double dt, GameTime now)
{
	if (!m_network || dt <= 0) { return; }
	spawnScheduledTrains(now);
	for (double remaining = dt; remaining > 0; remaining -= Min(kMaximumStep, remaining))
	{
		const double step = Min(kMaximumStep, remaining);
		for (auto& gate : m_network->infrastructure().levelCrossings)
		{
			gate.requested = false;
			for (const auto& train : m_trains)
			{
				if (train.currentEdge!=gate.rail) { continue; }
				const auto* edge = m_network->getEdge(gate.rail);
				if (!edge) { continue; }
				const float distance = (train.forward ? gate.railArc : edge->length-gate.railArc)-train.arcPos;
				if (distance >= -TrainConsist::length(train.type)-8 && distance<=Max(80.f,train.speed*10.f))
				{
					gate.requested = true;
				}
			}
			gate.warning = Clamp(gate.warning+(gate.requested ? step : -step),0.,4.);
		}
		for (auto& train : m_trains)
		{
			if (train.currentEdge >= 0) { updateTrain(train, step); }
		}
	}
	m_trains.remove_if([](const Train& train) { return train.currentEdge < 0; });
}

void TrainManager::updateTrain(Train& train, double dt)
{
	const auto* current = m_network->getEdge(train.currentEdge);
	if (!current || !exitOffset(*current, train)) { finishService(train); return; }
	if (train.state == TrainState::WaitingStation)
	{
		train.waitRemaining -= static_cast<float>(dt);
		if (train.waitRemaining > 0) { return; }
		train.waitRemaining = 0;
		++train.nextStopIdx;
		train.state = TrainState::Running;
	}
	if (train.state == TrainState::WaitingSignal)
	{
		if (train.routeProgress + 1 >= static_cast<int>(train.routeEdges.size())) { return; }
		const auto* next = m_network->getEdge(train.routeEdges[train.routeProgress + 1]);
		if (!next) { finishService(train); return; }
		const int end = train.forward ? current->nodeB : current->nodeA;
		if (!m_network->canOccupy(next->id, train.id, next->nodeA == end, exitOffset(*current, train),
			train.serviceStops)) { return; }
		train.state = TrainState::Running;
	}
	advanceTrain(train, dt);
}

Optional<StopEntry> TrainManager::nextStop(const Train& train) const
{
	if (train.nextStopIdx >= 0 && train.nextStopIdx < static_cast<int>(train.serviceStops.size()))
	{
		return train.serviceStops[train.nextStopIdx];
	}
	return none;
}

void TrainManager::advanceTrain(Train& train, double dt)
{
	const float target = targetSpeed(train);
	const float step = static_cast<float>(dt);
	train.speed = target > train.speed
		? Min(target, train.speed + kMaxAccel * step)
		: Max(target, train.speed - kMaxDecel * step);
	float travel = Max(0.0f, train.speed * step);
	for (;;)
	{
		const auto* edge = m_network->getEdge(train.currentEdge);
		const int end = train.forward ? edge->nodeB : edge->nodeA;
		const float remaining = Max(0.0f, edge->length - train.arcPos);
		for (const auto& gate : m_network->infrastructure().levelCrossings)
		{
			if (edge->id!=gate.rail || (gate.arm()>=1 && !gate.occupied)) { continue; }
			const float distance=(train.forward ? gate.railArc : edge->length-gate.railArc)-train.arcPos-10.f;
			if (distance>=0 && travel>=distance) { travel=distance; train.speed=0; }
		}
		const float move = Min(remaining, travel);
		train.arcPos += move;
		travel -= move;
		if (train.arcPos < edge->length - kArrivalTolerance) { break; }
		train.arcPos = edge->length;

		if (const auto stop = nextStop(train); stop && stop->stationNodeId == end)
		{
			train.state = TrainState::WaitingStation;
			train.speed = 0;
			train.waitRemaining = stop->dwellSec;
			recordStop(train, end, false);
			break;
		}
		if (train.routeProgress + 1 >= static_cast<int>(train.routeEdges.size()))
		{
			finishService(train);
			return;
		}
		const int nextId = train.routeEdges[train.routeProgress + 1];
		const auto* next = m_network->getEdge(nextId);
		if (!next || (next->nodeA != end && next->nodeB != end))
		{
			finishService(train);
			return;
		}
		if (!m_network->tryOccupy(nextId, train.id, next->nodeA == end, exitOffset(*edge, train),
			train.serviceStops))
		{
			train.state = TrainState::WaitingSignal;
			train.speed = 0;
			break;
		}
		train.currentEdge = nextId;
		++train.routeProgress;
		train.forward = next->nodeA == end;
		train.arcPos = 0;
		if (travel <= 0) { break; }
	}
	releaseBehind(train);
	updatePosition(train);
}

float TrainManager::targetSpeed(const Train& train) const
{
	const auto* current = m_network->getEdge(train.currentEdge);
	if (!current) { return 0; }
	constexpr float kKmhPerMetrePerSecond = 3.6f;
	float speed = Min(current->speedLimit, TrainConsist::profile(train.type).maximumSpeed) / kKmhPerMetrePerSecond;
	const auto stop = nextStop(train);
	for (const auto& gate : m_network->infrastructure().levelCrossings)
	{
		if (gate.rail!=current->id || !gate.occupied) { continue; }
		const float remaining = (train.forward ? gate.railArc : current->length-gate.railArc)-train.arcPos-10.f;
		if (remaining>0) { speed=Min(speed,brakingSpeed(remaining,kMaxDecel)); }
	}
	float distance = -train.arcPos;
	auto offset = exitOffset(*current, train);
	int start = train.forward ? current->nodeA : current->nodeB;
	for (int index = train.routeProgress; index < static_cast<int>(train.routeEdges.size()); ++index)
	{
		const auto* edge = m_network->getEdge(train.routeEdges[index]);
		if (!edge) { break; }
		if (index > train.routeProgress)
		{
			const bool forward = edge->nodeA == start;
			const auto lane = m_network->availableLane(edge->id, train.id, forward, offset, train.serviceStops);
			if (!lane)
			{
				speed = Min(speed, brakingSpeed(distance, kMaxDecel));
				break;
			}
			offset = TransportCrossSection::travelOffset(edge->lanes[*lane], forward, true);
			const float limit = Min(edge->speedLimit, TrainConsist::profile(train.type).maximumSpeed) / kKmhPerMetrePerSecond;
			speed = Min(speed, Math::Sqrt(limit * limit + 2 * kMaxDecel * Max(0.0f, distance)));
		}
		distance += edge->length;
		start = edge->nodeA == start ? edge->nodeB : edge->nodeA;
		if (stop && start == stop->stationNodeId)
		{
			speed = Min(speed, brakingSpeed(distance, kMaxDecel));
			break;
		}
		if (distance > kLookAheadDistance) { break; }
	}
	return speed;
}

Array<int> TrainManager::plannedServiceRoute(const TrainSchedule& schedule, uint64 network)
{
	// 前の列車が区間を空けるまで毎フレーム同じ経路が要るので、線路とダイヤが変わるまで使い回す。
	uint64 key = network;
	const auto add = [&](uint64 value) { key = (key ^ value) * 1099511628211ULL; };
	for (const auto& stop : schedule.stops) { add(static_cast<uint32>(stop.stationNodeId)); add(std::bit_cast<uint32>(stop.dwellSec)); }
	add(static_cast<uint32>(schedule.firstDepartureMinute)); add(static_cast<uint32>(schedule.lastDepartureMinute));
	add(std::bit_cast<uint32>(schedule.headwaySec)); add(static_cast<uint64>(schedule.type)); add(schedule.reverseNext ? 1 : 2);
	auto& cached = m_serviceRoutes[schedule.id];
	if (cached.key != key) { cached.key = key; cached.route = buildServiceRoute(schedule); }
	return cached.route;
}

Array<int> TrainManager::buildServiceRoute(const TrainSchedule& schedule) const
{
	if (!RailTimetable::validate(*m_network, schedule).isEmpty()) { return {}; }
	return RailTimetable::route(*m_network, schedule, schedule.reverseNext);
}

/// @brief 単線を含む運行は終点まで確保する。全線複線なら出発時は編成と前方の閉塞だけを確保する。
int TrainManager::reserveDeparture(const Array<int>& route, const TrainSchedule& schedule, int origin)
{
	const float minimum = TrainConsist::length(schedule.type) + kDepartureClearance;
	float length = 0;
	int blocks = 0;
	bool shared = false;
	bool narrows = false;
	int start = origin;
	for (const int id : route)
	{
		const auto* edge = m_network->getEdge(id);
		if (!edge || !edge->electrified || (edge->nodeA != start && edge->nodeB != start)) { return 0; }
		const bool forward = edge->nodeA == start;
		if (TransportCrossSection::railLane(*edge, forward) < 0) { return 0; }
		narrows |= edge->lanes.count_if([](const Lane& lane) { return lane.type == LaneType::Rail; }) <= 2;
		shared |= edge->lanes.any([](const Lane& lane) { return lane.type == LaneType::Rail && lane.bidirectional; });
		if (length < minimum + kLookAheadDistance) { ++blocks; }
		start = forward ? edge->nodeB : edge->nodeA;
		length += edge->length;
	}
	if (length <= minimum) { return 0; }
	if (shared) { blocks = static_cast<int>(route.size()); }

	// 複々線は発車時に連続して空いている線を探す。途中で塞がっていたら仮予約を全て戻す。
	const auto* first = m_network->getEdge(route.front());
	const bool outbound = first->nodeA == origin;
	// 複々線から複線へ続く便は、複線の中心と一致する内側を優先する。
	auto candidates = first->openLanes(outbound ? LaneDir::Forward : LaneDir::Backward, 0, TransportMode::Rail);
	if (outbound == narrows) { candidates.reverse(); }
	for (const int i : candidates)
	{
		float offset = TransportCrossSection::travelOffset(first->lanes[i], outbound, false);
		start = origin;
		int reserved = 0;
		for (; reserved < blocks; ++reserved)
		{
			const auto* edge = m_network->getEdge(route[reserved]);
			const bool forward = edge->nodeA == start;
			if (!m_network->tryOccupy(edge->id, m_nextId, forward, offset, schedule.stops)) { break; }
			const int lane = *TransportCrossSection::reservedRailLane(*edge, forward, m_nextId);
			offset = TransportCrossSection::travelOffset(edge->lanes[lane], forward, true);
			start = forward ? edge->nodeB : edge->nodeA;
		}
		if (reserved == blocks) { return blocks; }
		while (reserved > 0) { m_network->releaseOccupy(route[--reserved], m_nextId); }
	}
	return 0;
}

/// @brief 車体が複数区間にまたがっていても最後尾からさらに 40m は後続に開けない。
void TrainManager::releaseBehind(Train& train)
{
	if (train.firstReserved<0 || train.firstReserved>=train.routeProgress) { return; }
	float rear=train.arcPos-TrainConsist::length(train.type)-40.f;
	int keep=train.routeProgress;
	while (keep>train.firstReserved && rear<0)
	{
		const auto* edge=m_network->getEdge(train.routeEdges[--keep]);
		if (!edge) { return; }
		rear+=edge->length;
	}
	while (train.firstReserved<keep) { m_network->releaseOccupy(train.routeEdges[train.firstReserved++],train.id); }
}

Train TrainManager::makeScheduledTrain(const TrainSchedule& schedule, Array<int> route, GameTime now) const
{
	Train train;
	train.id = m_nextId;
	train.type = schedule.type;
	train.serviceStops = schedule.stops;
	if (schedule.reverseNext) { train.serviceStops.reverse(); }
	train.reverseService = schedule.reverseNext;
	train.currentEdge = route.front();
	train.routeEdges = std::move(route);
	const int origin = serviceStop(schedule, 0, schedule.reverseNext).stationNodeId;
	train.forward = m_network->getEdge(train.currentEdge)->nodeA == origin;
	train.position = m_network->getNode(origin)->position;
	train.nextStopIdx = 1;
	train.scheduleId = schedule.id;
	train.departedAt = now;
	// 編成全体を線路に収めて出発する。車両を線路外へ外挿しない。
	float departureArc = TrainConsist::length(train.type);
	while (departureArc > m_network->getEdge(train.currentEdge)->length)
	{
		const auto* edge = m_network->getEdge(train.currentEdge);
		departureArc -= edge->length;
		const int end = train.forward ? edge->nodeB : edge->nodeA;
		train.currentEdge = train.routeEdges[++train.routeProgress];
		train.forward = m_network->getEdge(train.currentEdge)->nodeA == end;
	}
	train.arcPos = departureArc;
	return train;
}

void TrainManager::spawnScheduledTrains(GameTime now)
{
	Optional<uint64> signature;
	for (auto& schedule : m_network->schedules())
	{
		if (!RailTimetable::dueDeparture(schedule, now)) { continue; }
		if (!signature) { signature = m_network->routingSignature(); }
		auto route = plannedServiceRoute(schedule, *signature);
		if (route.isEmpty()) { continue; }
		const int origin = serviceStop(schedule, 0, schedule.reverseNext).stationNodeId;
		const int blocks = reserveDeparture(route, schedule, origin);
		if (!blocks) { continue; }
		Train train = makeScheduledTrain(schedule, std::move(route), now);
		if (blocks<static_cast<int>(train.routeEdges.size())) { train.firstReserved=0; }
		updatePosition(train);
		DBG_LOG(U"[Train] spawn id={} type={} cars={} reverse={} sections={}"_fmt(
			m_nextId, static_cast<int>(train.type), TrainConsist::profile(train.type).cars,
			train.reverseService, train.routeEdges.size()));
		// 発車前に全閉塞を確保済み。先頭を二重に予約せず確保時の ID を使う。
		++m_nextId;
		m_trains << std::move(train);
		recordStop(m_trains.back(), origin, true);
		schedule.lastSpawnAt = now;
		schedule.reverseNext = !schedule.reverseNext;
	}
}

void TrainManager::recordStop(const Train& train, int stationId, bool departure)
{
	if (!m_passengerEventsEnabled) { return; }
	const int id = departure ? train.routeEdges.front() : train.currentEdge;
	const auto* edge = m_network->getEdge(id);
	if (!edge) { return; }
	const bool atA = edge->nodeA == stationId;
	const auto lane = TransportCrossSection::reservedRailLane(*edge, atA == departure, train.id);
	const auto curve = m_network->getBezier(id);
	if (!lane || !curve) { return; }
	const auto position = TransportCrossSection::lanePosition(*edge, *curve, atA ? 0.0f : curve->totalLength, *lane);
	// 同じ更新内で終着・解放まで進んでも、同一座標に接続する上下の進入辺を区別できるようにする。
	m_stopEvents << StopEvent{train.id, stationId, position, false, id, *lane};
}

Array<TrainManager::StopEvent> TrainManager::drainStopEvents()
{
	auto result=std::move(m_stopEvents); m_stopEvents.clear(); return result;
}
void TrainManager::setPassengerCount(int trainId,int count)
{
	for(auto& train:m_trains) { if(train.id==trainId) { train.passengerCount=Max(0,count); return; } }
}
