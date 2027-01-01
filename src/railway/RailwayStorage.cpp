#include "TrainNetwork.hpp"
#include "RailTimetable.hpp"
#include "../road/RoadPreset.hpp"

namespace
{
	JSON vectorJson(Vec3 point) { JSON value; value = Array<double>{point.x, point.y, point.z}; return value; }
	Vec3 readVector(const JSON& value)
	{
		return {value[0].get<double>(), value[1].get<double>(), value[2].get<double>()};
	}
	bool finite(Vec3 point) { return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z); }
}
JSON TrainNetwork::saveState() const
{
	JSON state;
	state[U"version"] = 2;
	state[U"shared"] = sharedInfrastructure();
	state[U"nodes"] = Array<JSON>{}; state[U"edges"] = Array<JSON>{};
	state[U"schedules"] = Array<JSON>{}; state[U"depots"] = Array<JSON>{};
	for (const auto& node : m_nodes)
	{
		JSON item; item[U"id"] = node.id; item[U"type"] = static_cast<int>(node.type); item[U"name"] = node.name;
		item[U"stationKind"] = static_cast<int>(node.stationKind);
		if (node.entrance) { item[U"entrance"] = vectorJson(*node.entrance); }
		if (node.innerStop[0] || node.innerStop[1]) { item[U"innerStop"] = int(node.innerStop[0]) + 2 * int(node.innerStop[1]); }
		if (node.terminalSite)
		{
			item[U"terminalSite"] = Array<double>{node.terminalSite->platformWidth,node.terminalSite->hallLength};
		}
		if (node.concourse)
		{
			Array<double> values{node.concourse->left,node.concourse->right,static_cast<double>(node.concourse->spans.size())};
			for (const Vec2 span : node.concourse->spans) { values << span.x << span.y; }
			for (const auto& yard : node.concourse->yards)
			{
				item[U"stationYards"].push_back(Array<double>{yard.left,yard.right,yard.start,yard.end,
					yard.gate.x,yard.gate.y,yard.curb.x,yard.curb.y,static_cast<double>(yard.edgeId),yard.arc});
			}
			item[U"concourse"] = values;
		}
		if (node.forecourt)
		{
			item[U"forecourt"][U"origin"] = vectorJson(node.forecourt->origin);
			item[U"forecourt"][U"size"] = Array<double>{node.forecourt->size.x,node.forecourt->size.y};
			item[U"forecourt"][U"streetAccess"] = vectorJson(node.forecourt->streetAccess);
		}
		if (!sharedInfrastructure()) { item[U"position"] = vectorJson(node.position); }
		state[U"nodes"].push_back(item);
	}
	for (const auto& edge : edges())
	{
		JSON item; item[U"id"] = edge.id;
		// 本体の形状・断面は roads.bin に一度だけ保存する。
		if (!sharedInfrastructure())
		{
			item[U"a"] = edge.nodeA; item[U"b"] = edge.nodeB;
			item[U"ctrlA"] = vectorJson(edge.ctrlA); item[U"ctrlB"] = vectorJson(edge.ctrlB);
			item[U"speed"] = edge.speedLimit; item[U"electric"] = edge.electrified; item[U"depot"] = edge.depotTrack;
			// 単体網には roads.bin がない。地下線・高架線の構造属性も同じエッジに残す。
			if (edge.tunnel) { item[U"tunnel"] = true; }
			if (edge.useElevation) { item[U"useElevation"] = true; }
			item[U"parts"] = Array<JSON>{}; item[U"lanes"] = Array<JSON>{};
			for (const auto& part : edge.parts) { item[U"parts"].push_back(RoadSectionJson::partToJson(part)); }
			for (const auto& lane : edge.lanes) { item[U"lanes"].push_back(RoadSectionJson::laneToJson(lane)); }
		}
		state[U"edges"].push_back(item);
	}
	for (size_t index = 0; index < m_schedules.size(); ++index)
	{
		const auto& schedule = m_schedules[index]; JSON item;
		item[U"id"] = schedule.id; item[U"name"] = schedule.name; item[U"enabled"] = schedule.enabled;
		item[U"first"] = schedule.firstDepartureMinute; item[U"last"] = schedule.lastDepartureMinute;
		item[U"interval"] = schedule.headwaySec; item[U"type"] = static_cast<int>(schedule.type);
		item[U"reverse"] = schedule.reverseNext; item[U"lastSpawn"] = schedule.lastSpawnAt; item[U"outside"] = schedule.outside;
		item[U"stops"] = Array<JSON>{};
		for (size_t stop = 0; stop < schedule.stops.size(); ++stop)
		{
			item[U"stops"][stop][U"station"] = schedule.stops[stop].stationNodeId;
			item[U"stops"][stop][U"dwell"] = schedule.stops[stop].dwellSec;
		}
		state[U"schedules"][index] = item;
	}
	for (size_t index = 0; index < m_depots.size(); ++index)
	{
		const auto& depot = m_depots[index]; JSON item;
		item[U"station"] = depot.stationNodeId; item[U"throat"] = depot.throatNodeId;
		item[U"sidings"] = depot.sidingNodes; item[U"name"] = depot.name;
		state[U"depots"][index] = item;
	}
	return state;
}
bool TrainNetwork::restoreState(const JSON& state)
{
	if (!state || state[U"version"].getOr<int>(0) != 2) { return false; }
	const bool shared = state[U"shared"].getOr<bool>(false);
	if (shared && !m_sharedRoads) { return false; }
	TrainNetwork restored;
	if (shared) { restored.m_sharedRoads = m_sharedRoads; }
	try
	{
		for (const auto& item : state[U"nodes"].arrayView())
		{
			const int id = item[U"id"].get<int>(), type = item[U"type"].get<int>();
			if (id < 0 || id == std::numeric_limits<int>::max() || !InRange(type,0,3) || restored.getNode(id)) { return false; }
			if (shared)
			{
				if (!restored.infrastructure().getNode(id)) { return false; }
				restored.registerNode(id);
			}
			else
			{
				const Vec3 point = readVector(item[U"position"]);
				if (!finite(point)) { return false; }
				RoadNode node; node.id = id; node.position = point;
				restored.infrastructure().addNodeRaw(node);
				restored.registerNode(id);
			}
			auto* node = restored.getNode(id); node->type = static_cast<TrackNodeType>(type); node->name = item[U"name"].get<String>();
			const int kind=item[U"stationKind"].getOr<int>(0);
			if (!InRange(kind,0,static_cast<int>(StationKind::Portal))) { return false; }
			node->stationKind=static_cast<StationKind>(kind);
			if (item.contains(U"innerStop"))
			{
				const int mask = item[U"innerStop"].get<int>();
				if (!InRange(mask,0,3)) { return false; }
				node->innerStop = {bool(mask & 1),bool(mask & 2)};
			}
			if (item.contains(U"entrance"))
			{
				const Vec3 entrance=readVector(item[U"entrance"]);
				if (!finite(entrance)) { return false; }
				node->entrance=entrance;
			}
			if (item.contains(U"terminalSite"))
			{
				const auto& site = item[U"terminalSite"];
				if (!node->isPassengerStation() || node->stationKind != StationKind::Terminal || !site.isArray() || site.size() != 2) { return false; }
				const double width = site[0].get<double>(), length = site[1].get<double>();
				if (!std::isfinite(width) || !std::isfinite(length) || !InRange(width,4.3,10.) || !InRange(length,12.,90.)) { return false; }
				node->terminalSite = TerminalSite{width,length};
			}
			if (item.contains(U"concourse"))
			{
				Array<double> values;
				for (const auto& value : item[U"concourse"].arrayView()) { values << value.get<double>(); }
				if (values.size()<5 || values.size()%2==0 || values[2]<1 || values.size()<3+values[2]*2 || values.any([](double value) { return !std::isfinite(value) || Abs(value)>200; })) { return false; }
				StationConcourse concourse{values[0],values[1],{},{}};
				for (size_t i=3;i<values.size();i+=2)
				{
					if (concourse.spans.size()<values[2]) { concourse.spans << Vec2{values[i],values[i+1]}; }
					else { concourse.yards << StationYard{values[0],values[1],values[i],values[i+1]}; }
				}
				if (item.contains(U"stationYards")) for (const auto& row : item[U"stationYards"].arrayView())
				{
					Array<double> p;
					for (const auto& value : row.arrayView()) { p << value.get<double>(); }
					if (p.size()!=10 || p.any([](double v) { return !std::isfinite(v); })
						|| p[0]>=p[1] || p[2]>=p[3] || p[8]<-1 || p[8]>2147483647 || p[9]<0 || p[9]>150000) { return false; }
					for (size_t k=0;k<8;++k) { if (Abs(p[k])>200) { return false; } }
					concourse.yards << StationYard{p[0],p[1],p[2],p[3],{p[4],p[5]},{p[6],p[7]},static_cast<int>(p[8]),static_cast<float>(p[9])};
				}
				node->concourse=std::move(concourse);
			}
			if (item.contains(U"forecourt"))
			{
				const auto& saved = item[U"forecourt"];
				StationForecourt forecourt{readVector(saved[U"origin"]),
					{saved[U"size"][0].get<double>(),saved[U"size"][1].get<double>()},readVector(saved[U"streetAccess"])};
				if (node->type != TrackNodeType::Station || node->stationKind == StationKind::Underground
					|| !finite(forecourt.origin) || !finite(forecourt.streetAccess)
					|| !std::isfinite(forecourt.size.x) || !std::isfinite(forecourt.size.y)
					|| !InRange(forecourt.size.x,10.0,80.0) || !InRange(forecourt.size.y,10.0,80.0)) { return false; }
				node->forecourt = forecourt;
			}
		}
		HashSet<int> edgeIds;
		HashSet<uint64> nodePairs;
		for (const auto& item : state[U"edges"].arrayView())
		{
			const int id = item[U"id"].get<int>();
			if (id < 0 || id == std::numeric_limits<int>::max() || !edgeIds.insert(id).second) { return false; }
			if (shared)
			{
				const auto* edge = restored.getEdge(id);
				if (!edge || !restored.getNode(edge->nodeA) || !restored.getNode(edge->nodeB)) { return false; }
				continue;
			}
			const int a = item[U"a"].get<int>(), b = item[U"b"].get<int>();
			const Vec3 ctrlA = readVector(item[U"ctrlA"]), ctrlB = readVector(item[U"ctrlB"]);
			const float speed = item[U"speed"].get<float>();
			if (!restored.getNode(a) || !restored.getNode(b) || a == b || !finite(ctrlA) || !finite(ctrlB) || !std::isfinite(speed) || speed <= 0) { return false; }
			const uint64 pair = (static_cast<uint64>(Min(a, b)) << 32) | static_cast<uint32>(Max(a, b));
			if (!nodePairs.insert(pair).second || restored.infrastructure().getNode(a)->attachments.size() >= static_cast<size_t>(RoadNetwork::kMaxEdgesPerNode)
				|| restored.infrastructure().getNode(b)->attachments.size() >= static_cast<size_t>(RoadNetwork::kMaxEdgesPerNode)) { return false; }
			// 撤去で欠番になった ID も保存時の値のまま復元する。
			RoadEdge edge; edge.id = id; edge.nodeA = a; edge.nodeB = b;
			edge.ctrlA = ctrlA; edge.ctrlB = ctrlB; edge.speedLimit = speed;
			edge.length = CubicBezier{restored.getNode(a)->position, ctrlA, ctrlB, restored.getNode(b)->position}.totalLength;
			edge.edgeState = EdgeState::Existing; edge.designGrade = true;
			edge.electrified = item[U"electric"].get<bool>(); edge.depotTrack = item[U"depot"].get<bool>();
			edge.tunnel = item.contains(U"tunnel") && item[U"tunnel"].get<bool>();
			edge.useElevation = item.contains(U"useElevation") && item[U"useElevation"].get<bool>();
			for (const auto& part : item[U"parts"].arrayView()) { edge.parts << RoadSectionJson::partFromJson(part); }
			for (const auto& lane : item[U"lanes"].arrayView()) { edge.lanes << RoadSectionJson::laneFromJson(lane); }
			if (!edge.hasRailLanes() || !edge.isRoadbedBuilt()) { return false; }
			edge.laneVehicles.resize(edge.lanes.size());
			restored.infrastructure().addEdgeRaw(edge);
		}
		restored.synchronize();
		for (const auto& item : state[U"schedules"].arrayView())
		{
			TrainSchedule schedule; schedule.id = item[U"id"].get<int>(); schedule.name = item[U"name"].get<String>();
			schedule.enabled = item[U"enabled"].get<bool>(); schedule.firstDepartureMinute = item[U"first"].get<int>();
			schedule.lastDepartureMinute = item[U"last"].get<int>(); schedule.headwaySec = item[U"interval"].get<float>();
			const int type = item[U"type"].get<int>();
			if (!InRange(type, 0, 4) || restored.getSchedule(schedule.id) || schedule.id < 0) { return false; }
			schedule.type = static_cast<TrainType>(type); schedule.reverseNext = item[U"reverse"].get<bool>();
			schedule.lastSpawnAt = item[U"lastSpawn"].get<double>();
			schedule.outside = item.contains(U"outside") && item[U"outside"].getOr<bool>(false);
			if (!std::isfinite(schedule.lastSpawnAt)) { return false; }
			for (const auto& stop : item[U"stops"].arrayView()) { schedule.stops << StopEntry{stop[U"station"].get<int>(), stop[U"dwell"].get<float>()}; }
			// 共通網は駅・線路を撤去できる。途切れたダイヤは修正用に保存し、発車時に経路を検査する。
			const String error = shared ? RailTimetable::validateSettings(schedule) : RailTimetable::validate(restored,schedule);
			if (!error.isEmpty()) { return false; }
			restored.addSchedule(schedule);
		}
		for (const auto& item : state[U"depots"].arrayView())
		{
			RailDepot depot; depot.stationNodeId = item[U"station"].get<int>(); depot.throatNodeId = item[U"throat"].get<int>();
			depot.name = item[U"name"].get<String>();
			for (const auto& id : item[U"sidings"].arrayView()) { depot.sidingNodes << id.get<int>(); }
			if (!restored.getNode(depot.stationNodeId) || !restored.getNode(depot.throatNodeId) || depot.sidingNodes.size() != 2) { return false; }
			for (const int id : depot.sidingNodes) { if (!restored.getNode(id) || restored.findRoute(depot.throatNodeId, id).isEmpty()) { return false; } }
			restored.m_depots << std::move(depot);
		}
	}
	catch (const Error&) { return false; }
	*this = std::move(restored);
	return true;
}
