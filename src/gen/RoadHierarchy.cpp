#include "RoadHierarchy.hpp"
#include "StreetProfile.hpp"
#include "../road/RoadPriority.hpp"
#include "../road/RoadMarkingGenerator.hpp"
#include "../debug/DebugLog.hpp"
#include "../sim/ParallelJobs.hpp"
#include <queue>
#include <set>
#include "RoadAlignment.hpp"
#include "RoadSpans.hpp"

namespace
{
	using Role = GeneratedStreet::Role;
	using Settlement = MapGenerator::Settlement;

	Vec2 flat(Vec3 point) { return {point.x, point.z}; }

	bool hasWalkway(const RoadEdge& edge)
	{
		return edge.parts.any([](const RoadPart& part) { return part.type == RoadPartType::Sidewalk; });
	}

	/// @param maximumNumber この番号までの国道だけを数える。二桁までは都市どうしを結ぶ幹線、三桁は地方の国道。
	bool isNational(const RoadNetwork& roads, const RoadEdge& edge, int maximumNumber = 9999)
	{
		return edge.routeIds.any([&](int id)
		{
			const auto* route = roads.getRoute(id);
			return route && route->kind == RoadRouteKind::NationalRoute && route->number <= maximumNumber;
		});
	}

	int otherEnd(const RoadEdge& edge, int node) { return edge.nodeA == node ? edge.nodeB : edge.nodeA; }

	/// @brief 節点から道へ入る向き。
	Vec2 heading(const RoadNetwork& roads, const RoadEdge& edge, int node)
	{
		const Vec2 from = flat(roads.getNode(node)->position);
		const Vec2 control = flat(edge.nodeA == node ? edge.ctrlA : edge.ctrlB) - from;
		if (control.lengthSq() > 1) { return control.normalized(); }
		const Vec2 chord = flat(roads.getNode(otherEnd(edge, node))->position) - from;
		return chord.lengthSq() > 1e-6 ? chord.normalized() : Vec2{1, 0};
	}

	/// @brief 同じ幹線に沿って信号・横断歩道までの距離を測る。裏通りの信号は数えない。
	bool nearbyCrossing(const RoadNetwork& roads,int start,const RoadEdge* arm)
	{
		constexpr double kSpacing = 150.;
		int from = start;
		double distance = 0;
		while (arm && arm->length > .1 && (distance += arm->length) < kSpacing)
		{
			const int at = otherEnd(*arm,from);
			const auto* node = roads.getNode(at);
			if (!node || at == start) { break; }
			if (node->signalPlacement || RoadMarkingGenerator::approachAt(roads,*arm,at).crosswalk) { return true; }
			const auto main = RoadPriority::through(roads,*node);
			if (main && main->contains(arm->id))
			{
				arm = main->first == arm ? main->second : main->first;
			}
			else if (node->attachments.size() == 2)
			{
				const auto& ends = node->attachments;
				arm = roads.getEdge(ends[ends[0].edgeId == arm->id ? 1 : 0].edgeId);
				if (!arm || arm->roadType != RoadType::Arterial) { break; }
			}
			else { break; }
			from = at;
		}
		return false;
	}

	/// @brief 多車線の幹線や駅前の広い歩道が途切れる十字路で、横断場所が遠いときに信号を補う。
	bool addCrossingSignal(RoadNetwork& roads,const RoadNode& node,const RoadPriority::Through& main)
	{
		if (node.attachments.size() != 4 || !hasWalkway(*main.first) || !hasWalkway(*main.second)) { return false; }
		for (const auto& arm : node.attachments)
		{
			const auto* edge = roads.getEdge(arm.edgeId);
			if (arm.control != TrafficControl::None || edge->farmAccess || edge->length < 38.) { return false; }
			// 片側一車線では、交差する駅前通りの両側から幅広の歩道が続く地点に限る。
			if (main.first->lanes.size() < 4 && !main.contains(edge->id) && !edge->parts.any([](const RoadPart& part)
				{ return part.type == RoadPartType::Sidewalk && part.offsetR() - part.offsetL() >= 3.f; })) { return false; }
		}
		if (nearbyCrossing(roads,node.id,main.first) || nearbyCrossing(roads,node.id,main.second)) { return false; }
		auto* junction = roads.getNode(node.id);
		SignalPlacement signal;
		signal.signalDefId = U"signal_3lamp";
		signal.phases = roads.buildDefaultSignalPhases(node.id);
		if (signal.phases.size() < 2) { return false; }
		junction->signalPlacement = std::move(signal);
		for (auto& arm : junction->attachments) { arm.control = TrafficControl::Signal; }
		// 曲線や急角度のため幹線を横断できない地点には、信号だけを残さない。
		if (RoadMarkingGenerator::approachAt(roads,*main.first,node.id).crosswalk
			|| RoadMarkingGenerator::approachAt(roads,*main.second,node.id).crosswalk) { return true; }
		junction->signalPlacement = none;
		for (auto& arm : junction->attachments) { arm.control = TrafficControl::None; }
		return false;
	}

	/// @brief 計画された市街地（中心都市と町）の中か。農村は町に含めない。
	bool insideTown(const Array<Settlement>& settlements, Vec2 point)
	{
		return settlements.any([&](const Settlement& town)
		{
			if (town.kind == MapGenerator::SettlementKind::RuralSettlement) { return false; }
			const Vec2 delta = point - town.center;
			if (Abs(delta.dot(town.gridAxisX)) > town.plan.halfExtent.x + 60 || Abs(delta.dot(town.gridAxisZ)) > town.plan.halfExtent.y + 60) { return false; }
			return town.plan.footprint.empty() || town.plan.footprint.outlineDistance({delta.dot(town.gridAxisX), delta.dot(town.gridAxisZ)}) > -60;
		});
	}

	/// @brief 最寄りの町（中心都市と町）の中心までの距離 [m]。
	double townDistance(const Array<Settlement>& settlements, Vec2 point)
	{
		double nearest = Math::Inf;
		for (const auto& town : settlements)
		{
			if (town.kind != MapGenerator::SettlementKind::RuralSettlement) { nearest = Min(nearest, town.center.distanceFrom(point)); }
		}
		return nearest;
	}

	/// @brief 400m四方の高低差 [m]。
	double relief(const World& world, Vec2 point)
	{
		constexpr int kReach = 2; constexpr double kStep = 100;
		double low = Math::Inf, high = -Math::Inf;
		for (int z = -kReach; z <= kReach; ++z) for (int x = -kReach; x <= kReach; ++x)
		{
			const double height = world.sampleHeight(static_cast<float>(Clamp(point.x + x * kStep, 0.0, static_cast<double>(WORLD_SIZE))),
				static_cast<float>(Clamp(point.y + z * kStep, 0.0, static_cast<double>(WORLD_SIZE))));
			low = Min(low, height); high = Max(high, height);
		}
		return high - low;
	}

	enum class Ground : uint8 { Flat, Hill, Mountain };
}

namespace RoadHierarchy
{
	int rank(const RoadEdge& edge)
	{
		if (edge.id < 0 || edge.farmAccess || edge.lanes.isEmpty() || !edge.hasRoadLanes()) { return 0; }
		if (edge.roadType != RoadType::Arterial && edge.roadType != RoadType::LocalRoad) { return 0; }
		if (edge.lanes.size() >= 4) { return 3; }
		for (size_t i = 0; i + 1 < edge.lanes.size(); ++i)
		{
			if (edge.lanes[i].dir != edge.lanes[i + 1].dir && edge.lanes[i].lineRight != LineType::None) { return 2; }
		}
		return 1;
	}

	/// @brief 無信号の丁字路・十字路で直進する優先道路を選び、そこへ出る生活道路だけを止める。
	void setSideStreetStops(RoadNetwork& roads)
	{
		int stops=0, priorityJunctions=0, crossingSignals=0;
		for (const auto& node : roads.nodes())
		{
			const size_t count=node.attachments.size();
			if (node.id<0 || node.signalPlacement || count<3 || count>4) { continue; }
			if (const auto main = RoadPriority::through(roads,node))
			{
				if (addCrossingSignal(roads,node,*main)) { ++crossingSignals; continue; }
				++priorityJunctions;
				for (const auto& arm : node.attachments)
				{
					// 短い流入路も一時停止にする。停止線と文字の余地は標示の生成側で調べる。
					if (main->contains(arm.edgeId) || arm.control != TrafficControl::None) { continue; }
					if (!node.laneConnections.any([&](const LaneConnection& move) { return move.fromEdgeId == arm.edgeId; })) { continue; }
					roads.getNode(node.id)->getAttachment(arm.edgeId)->control = TrafficControl::Stop;
					++stops;
				}
				continue;
			}
			struct Arm { const RoadEdge* road; Vec2 direction; int grade; };
			std::array<Arm,4> arms{};
			size_t used=0;
			for (const auto& att : node.attachments)
			{
				const auto* road=roads.getEdge(att.edgeId);
				if (!road || att.control!=TrafficControl::None || road->useElevation || road->tunnel
					|| !road->isRoadbedBuilt() || !rank(*road)) { break; }
				arms[used++]={road,heading(roads,*road,node.id),rank(*road)};
			}
			if (used!=count) { continue; }
			// 折れ曲がる道の継ぎ目や分流部で本線を止めない。十字路では太さと直進性を合わせて比べる。
			double best=0;
			size_t first=0,second=0;
			for (size_t i=0;i<count;++i)
			for (size_t j=i+1;j<count;++j)
			{
				const double straight=-arms[i].direction.dot(arms[j].direction);
				if (straight<.87) { continue; }
				const double score=5*Min(arms[i].grade,arms[j].grade)+straight+
					Min(arms[i].road->totalWidth(),arms[j].road->totalWidth())*.12;
				if (score>best) { first=i; second=j; best=score; }
			}
			if (best==0) { continue; }
			const auto& a=arms[first];
			const auto& b=arms[second];
			for (size_t i=0;i<count;++i)
			{
				if (i==first || i==second) { continue; }
				const auto& side=*arms[i].road;
				if (side.roadType!=RoadType::LocalRoad || side.lanes.size()>2 || arms[i].grade>Min(a.grade,b.grade)
					|| side.totalWidth()>Min(a.road->totalWidth(),b.road->totalWidth())+.5
					|| side.length-side.cutoffA-side.cutoffB<15.
					|| Abs(arms[i].direction.dot(a.direction))>.60 || Abs(arms[i].direction.dot(b.direction))>.60) { continue; }
				if (!node.laneConnections.any([&](const LaneConnection& move)
					{ return move.fromEdgeId==side.id && (move.toEdgeId==a.road->id || move.toEdgeId==b.road->id); })) { continue; }
				roads.getNode(node.id)->getAttachment(side.id)->control=TrafficControl::Stop;
				++stops;
			}
		}
		DBG_LOG(U"[SideStreetStops] approaches={} nodes={} priorityJunctions={} crossingSignals={}"_fmt(stops,roads.nodes().size(),priorityJunctions,crossingSignals));
	}

	RuralReport applyRuralStandards(const Array<Settlement>& settlements, const World& world, RoadNetwork& roads)
	{
		struct Item { int edge = -1; double length = 0, relief = 0; bool national = false, trunk = false, arterial = false, remote = false; Ground ground = Ground::Flat; };
		Array<Item> items;
		for (const auto& edge : roads.edges())
		{
			if (edge.id < 0 || edge.farmAccess || edge.lanes.size() < 2 || edge.lanes.size() > 3 || !edge.hasRoadLanes()) { continue; }
			if ((edge.roadType != RoadType::Arterial && edge.roadType != RoadType::LocalRoad) || hasWalkway(edge)) { continue; }
			items << Item{edge.id};
		}
		ParallelJobs::run(static_cast<int>(items.size()), [&](int i)
		{
			auto& item = items[i];
			const auto& edge = *roads.getEdge(item.edge); const auto curve = roads.getBezier(item.edge);
			if (!curve) { return; }
			const Vec2 middle = flat(curve->positionAt(curve->totalLength * .5f));
			if (insideTown(settlements, middle)) { return; }
			item.length = curve->totalLength; item.relief = relief(world, middle);
			// 三桁の国道は、町から遠い峠道だけが狭い。県道は町のすぐ近くを除いて山地なら狭い。
			constexpr double kNationalRemote = 6000, kPrefecturalRemote = 1500;
			item.national = isNational(roads, edge); item.trunk = isNational(roads, edge, 99);
			item.remote = townDistance(settlements, middle) > (item.national ? kNationalRemote : kPrefecturalRemote); item.arterial = edge.roadType == RoadType::Arterial;
		});
		items.remove_if([](const Item& item) { return item.length <= 0; });
		HashTable<int, int> itemOf;
		for (size_t i = 0; i < items.size(); ++i) { itemOf[items[i].edge] = static_cast<int>(i); }

		// 同じ格の道が枝分かれせずに続く区間を1本の路線とみなし、前後800mの起伏の平均で断面を決める。
		// 1本ごとに決めると、数十mおきに中央線が現れたり消えたりする。
		constexpr double kWindow = 800, kMinimumRun = 600;
		constexpr double kHillRelief = 30, kMountainRelief = 100;
		const auto next = [&](int item, int node) -> int
		{
			int found = -1;
			for (const auto& attachment : roads.getNode(node)->attachments)
			{
				const auto other = itemOf.find(attachment.edgeId);
				if (other == itemOf.end())
				{
					const auto* edge = roads.getEdge(attachment.edgeId);
					if (items[item].arterial && edge && edge->roadType == RoadType::Arterial) { return -1; }
					continue;
				}
				if (other->second == item || items[other->second].arterial != items[item].arterial) { continue; }
				if (found >= 0 || items[other->second].national != items[item].national) { return -1; }
				found = other->second;
			}
			return found;
		};
		Array<bool> visited(items.size(), false);
		RuralReport report;
		HashSet<int> touched;
		Array<std::pair<double, double>> samples; // 幹線の起伏と長さ。分布を記録に残す。
		for (size_t seed = 0; seed < items.size(); ++seed)
		{
			if (visited[seed]) { continue; }
			// 一方の端までさかのぼってから、反対の端まで順に並べる。
			int first = static_cast<int>(seed), entry = roads.getEdge(items[seed].edge)->nodeA;
			for (size_t guard = 0; guard < items.size(); ++guard)
			{
				const int before = next(first, entry);
				if (before < 0 || before == static_cast<int>(seed) || visited[before]) { break; }
				first = before; entry = otherEnd(*roads.getEdge(items[first].edge), entry);
			}
			Array<int> chain;
			for (int current = first; current >= 0 && !visited[current];)
			{
				visited[current] = true; chain << current;
				entry = otherEnd(*roads.getEdge(items[current].edge), entry);
				current = next(current, entry);
			}
			Array<double> middle; double total = 0;
			for (const int i : chain) { middle << total + items[i].length * .5; total += items[i].length; }
			for (size_t i = 0, low = 0; i < chain.size(); ++i)
			{
				while (middle[i] - middle[low] > kWindow) { ++low; }
				double sum = 0, weight = 0;
				for (size_t j = low; j < chain.size() && middle[j] - middle[i] <= kWindow; ++j) { sum += items[chain[j]].relief * items[chain[j]].length; weight += items[chain[j]].length; }
				const double mean = sum / weight;
				samples << std::pair{mean, items[chain[i]].arterial ? items[chain[i]].length : 0.0};
				// 町から遠い三桁の国道は谷底を通り、400m四方では起伏が小さく出る。丘陵なみの起伏があれば山あいとみなす。
				const bool valley = items[chain[i]].national && !items[chain[i]].trunk;
				items[chain[i]].ground = mean >= (valley ? kHillRelief : kMountainRelief) && items[chain[i]].remote ? Ground::Mountain : mean >= kHillRelief ? Ground::Hill : Ground::Flat;
			}
			// 短い区間だけ断面が変わらないよう、山地とそれ以外の短い並びは前後に合わせる。
			for (size_t start = 0; start < chain.size();)
			{
				size_t end = start; double run = 0;
				const bool mountain = items[chain[start]].ground == Ground::Mountain;
				for (; end < chain.size() && (items[chain[end]].ground == Ground::Mountain) == mountain; ++end) { run += items[chain[end]].length; }
				if (run < kMinimumRun && (start > 0 || end < chain.size()))
				{
					const Ground neighbor = items[chain[start > 0 ? start - 1 : end]].ground;
					for (size_t i = start; i < end; ++i) { items[chain[i]].ground = neighbor; }
				}
				start = end;
			}
			for (const int i : chain)
			{
				const auto& item = items[i]; auto& edge = *roads.getEdge(item.edge); const double km = item.length / 1000;
				const bool mountain = item.ground == Ground::Mountain;
				Role role = Role::Village;
				if (item.national && (item.trunk || !mountain))
				{
					report.nationalKm += km;
					if (edge.lanes.size() == 3) { continue; } // 国道の急坂の登坂車線は残す。
					role = mountain ? Role::Mountain : Role::Regional;
				}
				else if (item.arterial)
				{
					(item.national ? report.nationalKm : report.prefecturalKm) += km; report.narrowKm += mountain ? km : 0;
					role = mountain ? Role::MountainPrefectural : Role::Regional;
				}
				else
				{
					report.municipalKm += km;
					if (!mountain) { continue; }
					report.municipalNarrowKm += km; role = Role::MountainLane;
				}
				GeneratedStreet::apply(edge, GeneratedStreet::describe(role));
				touched.insert(edge.nodeA); touched.insert(edge.nodeB);
			}
		}
		for (const int node : touched) { roads.rebuildLaneConnections(node); }
		double low = 0, hill = 0, mountain = 0;
		for (const auto& [value, length] : samples) { (value < kHillRelief ? low : value < kMountainRelief ? hill : mountain) += length / 1000; }
		DBG_LOG(U"[RuralRoadRelief] arterialKm flat={:.1f} hill={:.1f} mountain={:.1f}"_fmt(low, hill, mountain));
		DBG_LOG(U"[RuralRoadStandards] nationalKm={:.1f} prefecturalKm={:.1f} narrowKm={:.1f} municipalKm={:.1f} municipalNarrowKm={:.1f}"_fmt(
			report.nationalKm, report.prefecturalKm, report.narrowKm, report.municipalKm, report.municipalNarrowKm));
		return report;
	}

	ContinuityReport connect(const Array<Settlement>& settlements, RoadNetwork& roads, bool widen)
	{
		constexpr double kBorder = 80, kStationReach = 140;
		HashTable<int, int> ranks;
		for (const auto& edge : roads.edges()) { if (const int value = rank(edge)) { ranks[edge.id] = value; } }
		Array<Vec2> stations;
		for (const auto& town : settlements)
		{
			if (town.plan.station) { stations << town.center + town.gridAxisX * town.plan.station->x + town.gridAxisZ * town.plan.station->y; }
		}
		const auto rankOf = [&](int id) { const auto found = ranks.find(id); return found == ranks.end() ? 0 : found->second; };
		/// 太い道がこの節点で終わってよいか。地図の端・駅前広場・高速道路の出入口は行き先がある。
		const auto destination = [&](const RoadNode& node)
		{
			if (Min(node.position.x, node.position.z) < kBorder || Max(node.position.x, node.position.z) > WORLD_SIZE - kBorder) { return true; }
			if (stations.any([&](Vec2 station) { return station.distanceFrom(flat(node.position)) < kStationReach; })) { return true; }
			return node.attachments.any([&](const EdgeAttachment& item)
			{
				const auto* edge = roads.getEdge(item.edgeId);
				return edge && (edge->roadType == RoadType::Expressway || edge->roadType == RoadType::Highway);
			});
		};
		/// この端の先に、つりあう格の道が続くか。県道は中央線がなくても県道として続くとみなす。
		const auto dangling = [&](const RoadEdge& edge, int nodeId)
		{
			const int own = rankOf(edge.id); if (own < 2) { return false; }
			const auto& node = *roads.getNode(nodeId);
			for (const auto& item : node.attachments)
			{
				if (item.edgeId == edge.id) { continue; }
				if (rankOf(item.edgeId) >= 2) { return false; }
				if (own == 2 && rankOf(item.edgeId) == 1 && roads.getEdge(item.edgeId)->roadType == RoadType::Arterial) { return false; }
			}
			return !destination(node);
		};
		struct End { int edge = -1, node = -1; };
		const auto collect = [&](int wanted)
		{
			Array<End> ends;
			for (const auto& edge : roads.edges())
			{
				if (rankOf(edge.id) != wanted) { continue; }
				for (const int node : {edge.nodeA, edge.nodeB}) { if (dangling(edge, node)) { ends << End{edge.id, node}; } }
			}
			return ends;
		};
		ContinuityReport report;
		HashSet<int> touched;
		const auto change = [&](int id, Role role)
		{
			auto& edge = *roads.getEdge(id);
			GeneratedStreet::apply(edge, GeneratedStreet::describe(role));
			ranks[id] = rank(edge); report.changed.insert(id); touched.insert(edge.nodeA); touched.insert(edge.nodeB);
		};
		report.danglingWide = static_cast<int>(collect(3).size()); report.danglingCollector = static_cast<int>(collect(2).size());

		if (widen)
		{
			// 4車線どうしの間に残った短い2車線を広げ、車線の増減をなくす。
			constexpr double kGap = 350;
			Array<End> wideEnds;
			for (const auto& edge : roads.edges())
			{
				if (rankOf(edge.id) != 3) { continue; }
				for (const int nodeId : {edge.nodeA, edge.nodeB})
				{
					const auto& attachments = roads.getNode(nodeId)->attachments;
					if (attachments.count_if([&](const EdgeAttachment& item) { return rankOf(item.edgeId) == 3; }) == 1) { wideEnds << End{edge.id, nodeId}; }
				}
			}
			for (const auto& end : wideEnds)
			{
				Array<int> path; double length = 0; int edgeId = end.edge, node = end.node; bool reached = false;
				while (length < kGap)
				{
					const Vec2 forward = -heading(roads, *roads.getEdge(edgeId), node);
					int best = -1; double bestTurn = .82;
					for (const auto& item : roads.getNode(node)->attachments)
					{
						if (item.edgeId == edgeId || rankOf(item.edgeId) < 2) { continue; }
						const double turn = heading(roads, *roads.getEdge(item.edgeId), node).dot(forward);
						if (turn > bestTurn) { bestTurn = turn; best = item.edgeId; }
					}
					if (best < 0 || path.contains(best)) { break; }
					if (rankOf(best) == 3) { reached = !path.isEmpty(); break; }
					const auto& edge = *roads.getEdge(best);
					if (!hasWalkway(edge) || edge.useElevation) { break; }
					path << best; length += edge.length; edgeId = best; node = otherEnd(edge, node);
					if (roads.getNode(node)->attachments.any([&](const EdgeAttachment& item) { return rankOf(item.edgeId) == 3; })) { reached = true; break; }
				}
				if (!reached || length > kGap) { continue; }
				for (const int id : path) { change(id, Role::MainArterial); ++report.promoted; }
			}

			// 片側2車線の道は、まっすぐ長く続く幹線だけにする。住宅地の中に短く孤立した区間は2車線へ戻す。
			constexpr double kMinimumWideStroke = 900, kStraight = .75;
			HashSet<int> reviewed;
			Array<int> shortWide;
			for (const auto& edge : roads.edges())
			{
				if (rankOf(edge.id) != 3 || reviewed.contains(edge.id)) { continue; }
				Array<int> stroke{edge.id}; reviewed.insert(edge.id); double length = edge.length;
				for (const int start : {edge.nodeA, edge.nodeB})
				{
					int current = edge.id, node = start;
					while (true)
					{
						const Vec2 forward = -heading(roads, *roads.getEdge(current), node);
						int best = -1; double bestTurn = kStraight;
						for (const auto& item : roads.getNode(node)->attachments)
						{
							if (item.edgeId == current || rankOf(item.edgeId) != 3 || reviewed.contains(item.edgeId)) { continue; }
							const double turn = heading(roads, *roads.getEdge(item.edgeId), node).dot(forward);
							if (turn > bestTurn) { bestTurn = turn; best = item.edgeId; }
						}
						if (best < 0) { break; }
						reviewed.insert(best); stroke << best; length += roads.getEdge(best)->length;
						node = otherEnd(*roads.getEdge(best), node); current = best;
					}
				}
				if (length < kMinimumWideStroke) { shortWide.append(stroke); }
			}
			for (const int id : shortWide)
			{
				if (isNational(roads, *roads.getEdge(id), 99) || !hasWalkway(*roads.getEdge(id))) { continue; }
				change(id, Role::Collector); ++report.demoted;
			}

			// 端から先の生活道路をたどり、別の幹線へ短く届くなら、そこまで中央線のある道にする。
			constexpr double kReach = 380, kInterchangeReach = 1800, kTurnCost = 90, kMinimumLaneWidth = 2.4;
			for (const int wanted : {3, 2}) for (const auto& end : collect(wanted))
			{
				const auto* source = roads.getEdge(end.edge);
				if (!source || !dangling(*source, end.node)) { continue; }
				// インターへは大型車も通うので、遠くても幹線まで広げる。
				const bool interchange = source->parts.any([](const RoadPart& part) { return part.type == RoadPartType::Median; });
				const double reach = interchange ? kInterchangeReach : kReach;
				// 中央線のある道は、ほぼまっすぐ先に幹線がある場合だけ延ばす。街区を1つ回り込む不自然な輪を作らない。
				const double directness = interchange ? .5 : wanted == 3 ? .75 : .88;
				struct Step { double cost = 0, length = 0; int node = -1, edge = -1, parent = -1; };
				Array<Step> steps{Step{0, 0, end.node, end.edge, -1}};
				using Entry = std::pair<double, int>;
				std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open; open.emplace(0.0, 0);
				HashSet<int> closed; int goal = -1;
				while (!open.empty() && goal < 0)
				{
					const int index = open.top().second; open.pop();
					const Step step = steps[index];
					if (!closed.insert(step.node).second) { continue; }
					const auto& node = *roads.getNode(step.node);
					if (index != 0 && node.attachments.any([&](const EdgeAttachment& item)
						{ return item.edgeId != step.edge && (rankOf(item.edgeId) >= 2 || (rankOf(item.edgeId) == 1 && roads.getEdge(item.edgeId)->roadType == RoadType::Arterial)); }))
					{
						const double direct = flat(node.position).distanceFrom(flat(roads.getNode(end.node)->position));
						if (direct > step.length * directness) { goal = index; break; }
						continue;
					}
					const Vec2 forward = -heading(roads, *roads.getEdge(step.edge), step.node);
					for (const auto& item : node.attachments)
					{
						const auto* edge = roads.getEdge(item.edgeId);
						if (item.edgeId == step.edge || rankOf(item.edgeId) != 1 || edge->lanes.size() != 2 || edge->useElevation
							|| edge->lanes[0].nominalWidth < kMinimumLaneWidth) { continue; }
						const double turn = heading(roads, *edge, step.node).dot(forward);
						const double length = step.length + edge->length;
						if (turn < -.3 || length > reach) { continue; }
						steps << Step{step.cost + edge->length + (1 - turn) * kTurnCost, length, otherEnd(*edge, step.node), item.edgeId, index};
						open.emplace(steps.back().cost, static_cast<int>(steps.size()) - 1);
					}
				}
				for (int index = goal; index > 0; index = steps[index].parent) { change(steps[index].edge, Role::Collector); ++report.promoted; }
			}

			// 両端で別の幹線と交差すると、直進する集散道路が一街区だけ細くても行き止まりにはならない。
			constexpr double kMaximumCollectorGap = 100, kStraightCollector = .96, kCrossing = .60;
			const auto continuesCollector = [&](const RoadEdge& gap, int node)
			{
				const auto& arms = roads.getNode(node)->attachments;
				if (arms.size() < 3) { return false; }
				const Vec2 forward = -heading(roads, gap, node);
				bool through = false, crossing = false;
				for (const auto& item : arms)
				{
					if (item.edgeId == gap.id) { continue; }
					const auto* road = roads.getEdge(item.edgeId);
					if (!road) { continue; }
					if (road->leveeRoad || road->farmAccess) { return false; }
					const int grade = rankOf(item.edgeId);
					if (grade < 2) { continue; }
					const double alignment = heading(roads, *road, node).dot(forward);
					if (Abs(alignment) < kCrossing) { crossing = true; }
					if (alignment > kStraightCollector && grade == 2 && road->roadType == RoadType::Arterial
						&& road->lanes.size() == 2 && hasWalkway(*road)) { through = true; }
				}
				return through && crossing;
			};
			Array<int> gaps;
			for (const auto& edge : roads.edges())
			{
				// 整地済みの地上街路にも設計高が入る。高架・トンネル・堤防だけを地上の拡幅から外す。
				if (rankOf(edge.id) != 1 || edge.roadType != RoadType::LocalRoad || edge.length > kMaximumCollectorGap
					|| edge.useElevation || edge.tunnel || edge.leveeRoad || hasWalkway(edge)
					|| edge.lanes.size() != 2 || edge.lanes[0].dir == edge.lanes[1].dir
					|| Min(edge.lanes[0].nominalWidth, edge.lanes[1].nominalWidth) < kMinimumLaneWidth) { continue; }
				if (!continuesCollector(edge, edge.nodeA) || !continuesCollector(edge, edge.nodeB)) { continue; }
				const auto curve = roads.getBezier(edge.id);
				if (curve && insideTown(settlements, flat(curve->positionAt(curve->totalLength * .5f)))) { gaps << edge.id; }
			}
			for (const int id : gaps) { change(id, Role::Collector); ++report.promoted; }
		}

		// 届かなかった端は、つりあう道との交差点まで一段ずつ細くする。4車線は中央線のある道へ、中央線のある道は生活道路へ。
		std::queue<End> open;
		const auto enqueue = [&](int nodeId)
		{
			for (const auto& item : roads.getNode(nodeId)->attachments) { if (rankOf(item.edgeId) >= 2) { open.push(End{item.edgeId, nodeId}); } }
		};
		for (const int wanted : {3, 2}) { for (const auto& end : collect(wanted)) { open.push(end); } }
		while (!open.empty())
		{
			const End end = open.front(); open.pop();
			const auto* edge = roads.getEdge(end.edge);
			if (!edge || !dangling(*edge, end.node) || isNational(roads, *edge, 99)
				|| edge->parts.any([](const RoadPart& part) { return part.type == RoadPartType::Median; })) { continue; } // 中央分離帯はインターの取付道路
			const bool wide = rankOf(edge->id) == 3, town = hasWalkway(*edge);
			const int far = otherEnd(*edge, end.node);
			// 町の外の県道は、中央線のない県道として残す。
			change(edge->id, wide ? Role::Collector : town ? Role::Local : edge->roadType == RoadType::Arterial ? Role::MountainPrefectural : Role::Village);
			++report.demoted; enqueue(far); enqueue(end.node);
			if (!town && !wide)
			{
				// 路線の途中で中央線が消えないよう、次の交差点まで同じ断面を続ける。
				int previous = edge->id, node = far;
				while (true)
				{
					const auto& attachments = roads.getNode(node)->attachments;
					if (attachments.count_if([&](const EdgeAttachment& item) { return rankOf(item.edgeId) > 0; }) != 2) { break; }
					int next = -1;
					for (const auto& item : attachments) { if (item.edgeId != previous && rankOf(item.edgeId) == 2) { next = item.edgeId; } }
					const auto* road = next >= 0 ? roads.getEdge(next) : nullptr;
					if (!road || hasWalkway(*road) || isNational(roads, *road, 99)) { break; }
					node = otherEnd(*road, node); previous = next;
					change(next, Role::MountainPrefectural); ++report.demoted;
				}
				enqueue(node);
			}
		}
		report.remaining = static_cast<int>(collect(3).size() + collect(2).size());
		for (const int node : touched) { roads.updateNodeCutoffs(node); roads.rebuildLaneConnections(node); }
		DBG_LOG(U"[RoadContinuity] widen={} danglingWide={} danglingCollector={} promoted={} demoted={} remaining={}"_fmt(
			widen, report.danglingWide, report.danglingCollector, report.promoted, report.demoted, report.remaining));
		return report;
	}
}

namespace
{
	/// @brief 幹線の交点から取付勾配を置ける次の平面交差点まで。外側の辺を迂回経路の検証に使う。
	struct Approach
	{
		Array<int> edges, nodes, streets;
		int beyond = -1;
		double distance = 0;
	};

	bool wideArterial(const RoadEdge& edge)
	{
		return edge.roadType == RoadType::Arterial && !edge.useElevation && !edge.tunnel && edge.planId < 0
			&& edge.lanes.count_if([](const Lane& l) { return l.dir == LaneDir::Forward && l.allows(TransportMode::Road); }) >= 2
			&& edge.lanes.count_if([](const Lane& l) { return l.dir == LaneDir::Backward && l.allows(TransportMode::Road); }) >= 2;
	}

	/// @brief 両側に並行街路のある街区に限定。国道や集散道路、行き止まりへの唯一の道を取り除かない。
	Optional<Approach> traceApproach(const RoadNetwork& roads, int center, int start)
	{
		const Vec2 axis = heading(roads, *roads.getEdge(start), center);
		Approach arm;
		int at = center, id = start;
		while (arm.edges.size() < 6)
		{
			const auto& edge = *roads.getEdge(id);
			at = otherEnd(edge, at);
			const auto& node = *roads.getNode(at);
			if (node.customMarkings || node.attachments.size() != 4) { return none; }
			const Vec2 delta = flat(node.position - roads.getNode(center)->position);
			arm.distance = delta.dot(axis);
			if (arm.distance > 285 || (delta - axis * arm.distance).length() > 3) { return none; }
			arm.nodes << at;
			arm.edges << id;
			int next = -1;
			Array<int> sides;
			for (const int other : node.edgeIds())
			{
				if (other == id) { continue; }
				const auto& road = *roads.getEdge(other);
				if (wideArterial(road) && heading(roads,road,at).dot(axis) > .985) { next = other; }
				else { sides << other; }
			}
			if (next < 0 || sides.size() != 2) { return none; }
			if (arm.distance >= 185)
			{
				arm.beyond = next;
				return arm;
			}
			for (const int other : sides)
			{
				const auto& road = *roads.getEdge(other);
				const auto& far = *roads.getNode(otherEnd(road,at));
				if (road.roadType != RoadType::LocalRoad || !road.routeIds.isEmpty() || road.planId >= 0 || road.useElevation
					|| road.lanes.size() > 2 || road.length > 100 || far.attachments.size() != 4 || far.customMarkings) { return none; }
				arm.streets << other;
			}
			id = next;
		}
		return none;
	}

	/// @brief 交差点手前の車線から、側道を回って残り三方向すべてへ出られるか。車線接続のない近接道路は使わない。
	bool canTurn(const RoadNetwork& roads, int start, int entry, const Array<int>& exits, const Array<int>& entries)
	{
		struct Step { double distance; int node, edge, lane; };
		const auto farther = [](const Step& a, const Step& b) { return a.distance > b.distance; };
		std::priority_queue<Step,std::vector<Step>,decltype(farther)> queue(farther);
		queue.push({0,entry,start,-1});
		std::set<std::tuple<int,int,int>> seen;
		HashSet<int> reached{start};
		while (!queue.empty())
		{
			const auto step = queue.top();
			queue.pop();
			if (step.distance > 850) { break; }
			if (!seen.emplace(step.node,step.edge,step.lane).second) { continue; }
			for (const auto& turn : roads.getNode(step.node)->laneConnections)
			{
				if (turn.fromEdgeId != step.edge || turn.toEdgeId == step.edge) { continue; }
				if (step.lane >= 0 && turn.fromLaneIndex != step.lane)
				{
					const auto& incoming = *roads.getEdge(step.edge);
					const auto& lane = incoming.lanes[step.lane];
					const int shift = turn.fromLaneIndex - step.lane;
					if (incoming.length < 35 || Abs(shift) != 1 || !(shift < 0 ? lane.canChangeLaneLeft : lane.canChangeLaneRight)) { continue; }
				}
				const auto& road = *roads.getEdge(turn.toEdgeId);
				if (turn.toLaneIndex < 0 || static_cast<size_t>(turn.toLaneIndex) >= road.lanes.size() || !road.lanes[turn.toLaneIndex].allows(TransportMode::Road)) { continue; }
				for (size_t i=0; i<exits.size(); ++i)
				{
					// 反対側の交差点から同じ辺に入る方向は出口にならない。
					if (road.id == exits[i] && step.node == entries[i] && reached.insert(road.id).second && reached.size() == exits.size()) { return true; }
				}
				queue.push({step.distance + road.length, otherEnd(road,step.node),road.id,turn.toLaneIndex});
			}
		}
		return false;
	}

	/// @brief 道路敷を広げず両端で勾配がゼロになる縦断を作る。平面線形・路線・車線の ID は元のまま。
	bool separate(RoadNetwork& roads, const World& world, int center, const Approach& first, const Approach& second, bool tunnel)
	{
		const Vec3 crossing = roads.getNode(center)->position;
		const double level = crossing.y + (tunnel ? -7.6 : 7.2);
		const int deck = roads.addNode({crossing.x,level,crossing.z}, NodeType::Joint);
		Array<int> built;
		HashSet<int> touched{center,deck};
		Array<int> exits, entries;
		for (const auto& arm : { &first, &second })
		{
			for (int id : arm->streets)
			{
				const auto* street = roads.getEdge(id);
				if (!street) { return false; }
				touched.insert(street->nodeA);
				touched.insert(street->nodeB);
				roads.removeEdge(id);
			}
			auto* branch = roads.getEdge(arm->edges.front());
			if (branch->nodeA == center) { branch->nodeA = deck; }
			else { branch->nodeB = deck; }
			roads.getNode(center)->removeEdge(branch->id);
			roads.getNode(deck)->addEdge(branch->id);
			const int end = arm->nodes.back();
			exits << arm->beyond;
			entries << end;
			const Vec3 landing = roads.getNode(end)->position;
			const Vec2 along = flat(landing-crossing);
			const double rise = landing.y - level;
			const auto progress = [&](Vec3 position) { return flat(position-crossing).dot(along) / along.lengthSq(); };
			for (size_t i = 0; i < arm->edges.size(); ++i)
			{
				const int id = arm->edges[i], next = arm->nodes[i];
				touched.insert(next);
				auto* node = roads.getNode(next);
				const double t = progress(node->position);
				if (next != end) { node->position.y = level + rise*t*t*(3-2*t); }
				auto& road = *roads.getEdge(id);
				const auto control = [&](int at, Vec3 p)
				{
					const Vec3 origin = roads.getNode(at)->position;
					const double u = progress(origin);
					return origin.y + rise*6*u*(1-u)*(progress(p)-u);
				};
				road.ctrlA.y = control(road.nodeA,road.ctrlA);
				road.ctrlB.y = control(road.nodeB,road.ctrlB);
				const auto bez = roads.getBezier(id);
				if (!bez || !RoadAlignment::respectsLimits(*bez, RoadType::Arterial)) { return false; }
				road.length = bez->totalLength;
				road.designGrade = road.useElevation = true;
				road.tunnel = tunnel;
				built << id;
				for (float arc=0; arc<road.length; arc+=4)
				{
					const Vec3 point = bez->positionAt(arc);
					const Vec3 right = tangentToRight(bez->tangentAt(arc));
					const auto [leftEdge,rightEdge] = road.structuralSpanAt(arc / road.length);
					for (const float x : {leftEdge,0.f,rightEdge})
					{
						const Vec3 p = point+right*x;
						const double ground = world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z));
						if (Min(ground,p.y) < world.waterPlanningHeight(p.x,p.z)+1.5
							|| (tunnel ? p.y-ground : ground-p.y) > .65) { return false; }
						if (tunnel && flat(point-crossing).length() < 16 && !RoadEnvironment::coveredAt(world,p,true)) { return false; }
					}
				}
			}
		}
		for (int id : roads.getNode(center)->edgeIds())
		{
			const int at = otherEnd(*roads.getEdge(id),center);
			int through = -1;
			for (const int other : roads.getNode(at)->edgeIds())
			{
				const auto& road = *roads.getEdge(other);
				if (wideArterial(road) && heading(roads,road,at).dot(heading(roads,*roads.getEdge(id),at)) < -.965) { through = other; }
			}
			if (through < 0) { return false; }
			exits << through;
			entries << at;
		}
		for (int at : touched)
		{
			auto* node = roads.getNode(at);
			if (node->attachments.size() < 2) { return false; }
			if (at != first.nodes.back() && at != second.nodes.back()) { node->signalPlacement.reset(); }
			roads.updateNodeCutoffs(at);
		}
		for (int at : touched) { roads.rebuildLaneConnections(at); }
		// 桁・覆工と下道を車道中心だけでなく、両端の重なる面の全幅で照合。
		if (RoadSpans::overlappingStrips(roads,built,[&](Vec3 p, Vec3 q)
		{
			const double ground = world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z));
			return !RoadSpans::verticallyClear(p.y,q.y,ground);
		})) { return false; }
		for (const int at : {center,deck})
		{
			const auto& node = *roads.getNode(at);
			for (int id : node.edgeIds())
			{
				if (!node.laneConnections.any([&](const auto& link) { return link.fromEdgeId == id && link.toEdgeId != id; })) { return false; }
			}
		}
		// 直進のほか、両脇の平面交差点と並行街路で左右に曲がれることを確認。
		for (size_t i=0; i<exits.size(); ++i)
		{
			if (!canTurn(roads,exits[i],entries[i],exits,entries)) { return false; }
		}
		DBG_LOG(U"[ArterialCrossing] center={} node={} deck={} tunnel={} rise={:.2f} lengths=({:.1f},{:.1f}) streets={} paths=12"_fmt(
			crossing,center,deck,tunnel,level-crossing.y,first.distance,second.distance,first.streets.size()+second.streets.size()));
		return true;
	}
}

void RoadHierarchy::separateArterials(uint64 seed, RoadNetwork& roads, const World& world)
{
	// 地図全体で最大一か所。余地のない住宅街や駅前を無理に広げない。
	struct Site { int center; Approach a,b; double score; };
	Array<Site> sites;
	int wide = 0;
	const auto& source = std::as_const(roads);
	for (const auto& node : source.nodes())
	{
		if (node.id < 0 || node.customMarkings || node.attachments.size()!=4
			|| !node.attachments.all([&](const auto& arm) { return wideArterial(*source.getEdge(arm.edgeId)); })) { continue; }
		++wide;
		const auto ids = node.edgeIds();
		for (int a : ids) for (int b : ids)
		{
			if (a >= b) { continue; }
			const Vec2 axis = heading(source,*source.getEdge(a),node.id);
			if (axis.dot(heading(source,*source.getEdge(b),node.id)) > -.985
				|| ids.any([&](int id) { return id!=a && id!=b && Abs(axis.dot(heading(source,*source.getEdge(id),node.id))) > .22; })) { continue; }
			const auto first = traceApproach(source,node.id,a), second = traceApproach(source,node.id,b);
			if (!first || !second) { continue; }
			const double cost = first->streets.size()+second->streets.size()
				+ Abs(source.getNode(first->nodes.back())->position.y - source.getNode(second->nodes.back())->position.y);
			sites << Site{node.id,*first,*second,cost};
		}
	}
	sites.stable_sort_by([](const Site& a,const Site& b) { return a.score < b.score; });
	int attempts = 0;
	for (const auto& site : sites)
	{
		if (++attempts > 8) { break; }
		const double y = source.getNode(site.center)->position.y;
		const double relief = y - .5*(source.getNode(site.a.nodes.back())->position.y+source.getNode(site.b.nodes.back())->position.y);
		const bool lower = Abs(relief) < .35 ? (seed & 1) != 0 : relief > 0;
		for (const bool tunnel : {lower,!lower})
		{
			RoadNetwork trial = roads;
			if (!separate(trial,world,site.center,site.a,site.b,tunnel)) { continue; }
			roads = std::move(trial);
			DBG_LOG(U"[ArterialCrossing] wide={} candidates={} built=1"_fmt(wide,sites.size()));
			return;
		}
	}
	DBG_LOG(U"[ArterialCrossing] wide={} candidates={} built=0"_fmt(wide,sites.size()));
}
