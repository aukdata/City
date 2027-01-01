#include "TrainNetwork.hpp"
#include "../road/LevelCrossingSite.hpp"
#include <bit>
#include "RailTimetable.hpp"
#include "RailwaySite.hpp"
#include <queue>

namespace
{
	/// @brief ホームは全軌道の外端にある。閉鎖線・逆方向線も含め、車道と配列順は無視する。
	bool besidePlatform(const TrackEdge& edge, int index, float fraction)
	{
		constexpr float kTolerance = .01f;
		const float center = edge.lanes[index].centerAt(fraction);
		bool left = false, right = false;
		for (const auto& lane : edge.lanes)
		{
			if (lane.type != LaneType::Rail) { continue; }
			const float delta = lane.centerAt(fraction) - center;
			left |= delta < -kTolerance;
			right |= delta > kTolerance;
			if (left && right) { return false; }
		}
		return true;
	}
}

void TrainNetwork::registerNode(int id)
{
	if (m_nodeIndex.contains(id)) { return; }
	const auto* source = infrastructure().getNode(id); if (!source) { return; }
	TrackNode node; node.id = id; node.position = source->position;
	m_nodeIndex[id] = static_cast<int>(m_nodes.size()); m_nodes << std::move(node);
}

void TrainNetwork::synchronize()
{
	m_edgeIds.clear();
	// 共通網から撤去された駅・接続点は、表示や保存用の参照にも残さない。
	m_nodes.remove_if([&](const TrackNode& node) { return !infrastructure().getNode(node.id); });
	m_nodeIndex.clear();
	for (size_t i=0;i<m_nodes.size();++i) { m_nodeIndex[m_nodes[i].id]=static_cast<int>(i); m_nodes[i].edgeIds.clear(); }
	m_depots.remove_if([&](const RailDepot& depot)
	{
		return !getNode(depot.stationNodeId) || !getNode(depot.throatNodeId)
			|| depot.sidingNodes.any([&](int id) { return !getNode(id); });
	});
	for (const auto& edge : infrastructure().edges())
	{
		if (edge.id < 0 || !edge.hasRailLanes()) { continue; }
		m_edgeIds << edge.id;
		registerNode(edge.nodeA); registerNode(edge.nodeB);
		for (const int id : {edge.nodeA,edge.nodeB})
		{
			auto& node = m_nodes[m_nodeIndex.at(id)];
			node.position = infrastructure().getNode(id)->position; node.edgeIds << edge.id;
		}
	}
	// Slot reuse must not reverse station orientation when rebuilding rail references.
	m_edgeIds.sort();
	for (auto& node : m_nodes) { node.edgeIds.sort(); }
	auto& crossings = infrastructure().levelCrossings;
	Array<LevelCrossing> previous;
	previous.swap(crossings);
	for (const auto& rail : edges())
	{
		if (rail.lanes.size()!=1 || rail.useElevation || rail.tunnel || rail.depotTrack || !rail.isRoadbedBuilt()) { continue; }
		const auto track = getBezier(rail.id);
		if (!track || rail.length<180) { continue; }
		for (const auto& road : infrastructure().edges())
		{
			if (road.id<0 || !road.hasRoadLanes() || !road.isRoadbedBuilt()) { continue; }
			const auto* start = infrastructure().getNode(road.nodeA);
			if (!start || start->position.distanceFromSq(track->p0)>Square(rail.length+road.length+1.)) { continue; }
			const auto curve = infrastructure().getBezier(road.id);
			if (!curve) { continue; }
			auto site = levelCrossingSite(rail,*track,road,*curve);
			if (!site) { continue; }
			auto& gate = *site;
			for (const auto& old : previous)
			{
				if (old.road==road.id && old.rail==rail.id && old.center.distanceFrom(gate.center)<1.)
				{
					gate.warning=old.warning;
					gate.requested=old.requested;
				}
			}
			crossings << gate;
		}
	}
}

int TrainNetwork::addNode(Vec3 pos, TrackNodeType type, const String& name)
{
	const int id = infrastructure().addNode(pos);
	registerNode(id);
	auto* node = getNode(id); node->type = type; node->name = name;
	return id;
}

int TrainNetwork::addEdge(int nodeA, int nodeB, Vec3 ctrlA, Vec3 ctrlB, float speedLimit, bool doubleTrack)
{
	return addEdge(nodeA, nodeB, ctrlA, ctrlB, speedLimit,
		RailProfile{doubleTrack ? RailTracks::Double : RailTracks::Single});
}

int TrainNetwork::addEdge(int nodeA, int nodeB, Vec3 ctrlA, Vec3 ctrlB, float speedLimit, const RailProfile& profile)
{
	if (!getNode(nodeA) || !getNode(nodeB)) { return -1; }
	const auto id = infrastructure().addEdge(nodeA,nodeB,ctrlA,ctrlB);
	if (!id) { return -1; }
	auto* edge = infrastructure().getEdge(*id);
	TransportCrossSection::railway(*edge, profile);
	edge->speedLimit = speedLimit; edge->edgeState = EdgeState::Existing;
	edge->designGrade = true;
	// 接続は道路網が所有し、鉄道側は運行に必要な軌道だけを参照する。
	m_edgeIds << *id;
	getNode(nodeA)->edgeIds << *id; getNode(nodeB)->edgeIds << *id;
	infrastructure().updateNodeCutoffs(nodeA); infrastructure().updateNodeCutoffs(nodeB);
	infrastructure().rebuildLaneConnections(nodeA); infrastructure().rebuildLaneConnections(nodeB);
	return *id;
}

int TrainNetwork::addStation(Vec3 pos, const String& name)
{
	// 駅は通常ノード生成の薄いラッパーとして扱い、種別だけ明示して追加する。
	return addNode(pos, TrackNodeType::Station, name);
}

TrackNode* TrainNetwork::getNode(int id)
{
	const int i = nodeIndex(id);
	return i >= 0 ? &m_nodes[i] : nullptr;
}

const TrackNode* TrainNetwork::getNode(int id) const
{
	const int i = nodeIndex(id);
	return i >= 0 ? &m_nodes[i] : nullptr;
}

TrackEdge* TrainNetwork::getEdge(int id)
{
	auto* edge = infrastructure().getEdge(id);
	return edge && edge->hasRailLanes() ? edge : nullptr;
}
const TrackEdge* TrainNetwork::getEdge(int id) const
{
	const auto* edge = infrastructure().getEdge(id);
	return edge && edge->hasRailLanes() ? edge : nullptr;
}
Optional<CubicBezier> TrainNetwork::getBezier(int edgeId) const
{
	return getEdge(edgeId) ? infrastructure().getBezier(edgeId) : none;
}

Optional<int> TrainNetwork::availableLane(int edgeId, int trainId, bool forward, Optional<float> offset,
	const Array<StopEntry>& stops) const
{
	const auto* edge = getEdge(edgeId);
	if (!edge || trainId < 0) { return none; }

	// ホームの途中で分割された短い閉塞も、駅側と同じく外側に限定する。
	const auto alongPlatform = [&](int nodeId) -> Optional<bool>
	{
		if (stops.isEmpty() || edge->lanes.size() <= 2 || edge->depotTrack) { return none; }
		int previous = edgeId;
		double distance = 0;
		while (distance < RailwaySite::kPlatformLength - .01)
		{
			const auto* node = getNode(nodeId);
			if (!node) { break; }
			if (node->type == TrackNodeType::Station)
			{
				if (!node->isPassengerStation() || !stops.any([&](const StopEntry& stop) { return stop.stationNodeId == nodeId; })) { return none; }
				return previous==edgeId && RailwaySite::islandStation(*this,*node)
					&& node->innerStop[RailwaySite::stopDirection(*node,*edge,forward)];
			}
			if (node->edgeIds.size() != 2) { break; }
			const auto* next = getEdge(node->edgeIds[0] == previous ? node->edgeIds[1] : node->edgeIds[0]);
			if (!next || next->depotTrack || next->length < .01f || next->id == edgeId) { break; }
			distance += next->length;
			previous = next->id;
			nodeId = next->nodeA == nodeId ? next->nodeB : next->nodeA;
		}
		return none;
	};
	const auto atA = alongPlatform(edge->nodeA), atB = alongPlatform(edge->nodeB);
	const bool fan = TransportCrossSection::stationFan(*edge);
	if (fan)
	{
		// 分岐器から車尾が抜けるまで、合流する同方向の他進路も鎖錠する。
		const LaneDir direction = forward ? LaneDir::Forward : LaneDir::Backward;
		for (const auto& lane : edge->lanes)
		{
			if (lane.dir==direction && lane.reservedBy>=0 && lane.reservedBy!=trainId) { return none; }
		}
	}
	const auto usable = [&](int index)
	{
		if (fan && offset && Abs(TransportCrossSection::travelOffset(edge->lanes[index],forward,false)-*offset)>.01f
			&& !(forward ? atA : atB)) { return false; }
		return (!atA || (*atA ? RailwaySite::innerLane(*edge,index) : besidePlatform(*edge,index,0.f)))
			&& (!atB || (*atB ? RailwaySite::innerLane(*edge,index) : besidePlatform(*edge,index,1.f)));
	};

	for (int i = 0; i < static_cast<int>(edge->lanes.size()); ++i)
	{
		if (edge->lanes[i].reservedBy == trainId)
		{
			if (!usable(i) || !TransportCrossSection::openRail(*edge, i, forward)) { return none; }
			return i;
		}
	}

	// 幅が変わる接続では入口の最も近い線を使う。連続する同一軌道が塞がっていれば待つ。
	Optional<int> best;
	float nearest = Math::InfF;
	for (int i = 0; i < static_cast<int>(edge->lanes.size()); ++i)
	{
		const auto& lane = edge->lanes[i];
		// 複線の中心位置が複々線の内側と一致しても、停車できる線を先に絞り込む。
		if (lane.type != LaneType::Rail || !usable(i)) { continue; }
		const bool open = TransportCrossSection::openRail(*edge, i, forward);
		const float lateral = TransportCrossSection::travelOffset(lane, forward, false);
		const bool free = open && lane.reservedBy < 0
			&& (!lane.bidirectional || edge->occupiedBy < 0 || edge->occupiedBy == trainId);
		constexpr float kJoinTolerance = .01f;
		if (offset && Abs(lateral - *offset) < kJoinTolerance)
		{
			if (!free) { return none; }
			return i;
		}
		const float distance = offset ? Abs(lateral - *offset) : lateral;
		if (free && distance < nearest)
		{
			nearest = distance;
			best = i;
		}
	}
	return best;
}

bool TrainNetwork::canOccupy(int edgeId, int trainId, bool forward, Optional<float> offset,
	const Array<StopEntry>& stops) const
{
	return availableLane(edgeId, trainId, forward, offset, stops).has_value();
}

bool TrainNetwork::tryOccupy(int edgeId, int trainId, bool forward, Optional<float> offset,
	const Array<StopEntry>& stops)
{
	const auto index = availableLane(edgeId, trainId, forward, offset, stops);
	if (!index) { return false; }
	auto* edge = getEdge(edgeId);
	auto& lane = edge->lanes[*index];
	lane.reservedBy = trainId;
	if (lane.bidirectional) { edge->occupiedBy = trainId; }
	return true;
}

void TrainNetwork::releaseOccupy(int edgeId, int trainId)
{
	if (auto* edge = getEdge(edgeId))
	{
		for (auto& lane : edge->lanes) { if (lane.reservedBy == trainId) { lane.reservedBy = -1; } }
		if (edge->occupiedBy == trainId) { edge->occupiedBy = -1; }
	}
}

int TrainNetwork::addSchedule(TrainSchedule schedule)
{
	int nextId = 0;
	for (const auto& current : m_schedules) { nextId = Max(nextId, current.id + 1); }
	if (schedule.id < 0 || getSchedule(schedule.id)) { schedule.id = nextId; }
	m_schedules << std::move(schedule);
	return m_schedules.back().id;
}

TrainSchedule* TrainNetwork::getSchedule(int id)
{
	for (auto& schedule : m_schedules) { if (schedule.id == id) { return &schedule; } }
	return nullptr;
}
const TrainSchedule* TrainNetwork::getSchedule(int id) const
{
	for (const auto& schedule : m_schedules) { if (schedule.id == id) { return &schedule; } }
	return nullptr;
}
bool TrainNetwork::applySchedule(const TrainSchedule& schedule, String& error)
{
	error = RailTimetable::validate(*this, schedule);
	if (!error.isEmpty()) { return false; }
	if (auto* current = getSchedule(schedule.id))
	{
		const auto lastSpawn = current->lastSpawnAt;
		const bool reverse = current->reverseNext;
		*current = schedule;
		current->lastSpawnAt = lastSpawn;
		current->reverseNext = reverse;
	}
	else { addSchedule(schedule); }
	return true;
}

int TrainNetwork::nodeIndex(int id) const
{
	const auto found = m_nodeIndex.find(id);
	return found == m_nodeIndex.end() ? -1 : found->second;
}

uint64 TrainNetwork::routingSignature() const
{
	uint64 hash=1469598103934665603ULL;
	const auto add=[&](uint64 value) { hash=(hash^value)*1099511628211ULL; };
	for (const auto& node:m_nodes)
	{
		add(static_cast<uint32>(node.id)); add(static_cast<uint64>(node.type));
		for (const int id:node.edgeIds) { add(static_cast<uint32>(id)); }
	}
	for (const auto& edge:edges())
	{
		add(static_cast<uint32>(edge.id)); add(static_cast<uint32>(edge.nodeA)); add(static_cast<uint32>(edge.nodeB));
		add(std::bit_cast<uint32>(edge.length)); add(std::bit_cast<uint32>(edge.speedLimit)); add(edge.electrified ? 1 : 2);
		for (int i = 0; i < static_cast<int>(edge.lanes.size()); ++i)
		{
			if (edge.lanes[i].type != LaneType::Rail) { continue; }
			add(static_cast<uint32>(i));
			add(TransportCrossSection::openRail(edge, i, true));
			add(TransportCrossSection::openRail(edge, i, false));
		}
	}
	return hash;
}

Array<int> TrainNetwork::findRoute(int from,int to) const
{
	if (!getNode(from) || !getNode(to)) { return {}; }
	HashTable<int,double> distance; HashTable<int,int> parent;
	std::priority_queue<std::pair<double,int>,std::vector<std::pair<double,int>>,std::greater<>> pending;
	distance[from]=0; pending.emplace(0,from);
	while (!pending.empty())
	{
		const auto [cost,node]=pending.top(); pending.pop();
		if (node==to) { break; }
		if (cost>distance[node]) { continue; }
		for (const int id : getNode(node)->edgeIds)
		{
			const auto* edge=getEdge(id);
			if (!edge || !edge->electrified || TransportCrossSection::railLane(*edge,edge->nodeA==node)<0) { continue; }
			const int next=edge->nodeA==node ? edge->nodeB : edge->nodeA;
			const double candidate=cost+edge->length;
			if (!distance.contains(next) || candidate<distance[next])
			{
				distance[next]=candidate; parent[next]=id; pending.emplace(candidate,next);
			}
		}
	}
	if (!distance.contains(to)) { return {}; }
	Array<int> route;
	for (int node=to;node!=from;)
	{
		const int id=parent[node]; route << id;
		const auto* edge=getEdge(id); node=edge->nodeA==node ? edge->nodeB : edge->nodeA;
	}
	route.reverse(); return route;
}
