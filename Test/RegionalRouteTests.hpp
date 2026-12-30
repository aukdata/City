#pragma once
#include "TestRunner.hpp"
#include "src/gen/ExpresswayCrossSection.hpp"
#include "src/gen/ExpresswayNetwork.hpp"
#include "src/gen/RoadSpans.hpp"
#include "src/traffic/OutsideConnections.hpp"
#include "src/gen/MapGenerator.hpp"
#include "src/gen/RoadAlignment.hpp"
#include "src/gen/RoadHierarchy.hpp"

/// @brief 国道の路線順と道路網・車線の両方向の接続を、都市と郊外を通して照合する。
namespace RegionalRouteTests
{
	using Settlement = MapGenerator::Settlement;

	inline Optional<int> side(Vec2 point)
	{
		const double margin = GenerationSettings::get().network_borderInset + 1;
		if (point.x <= margin) { return 0; }
		if (point.x >= WORLD_SIZE - margin) { return 1; }
		if (point.y <= margin) { return 2; }
		if (point.y >= WORLD_SIZE - margin) { return 3; }
		return none;
	}

	/// @brief 番号・逆引き・始終端・交差点・実幅を計測。別の街路を挟んだ長さの合計を連続延長とは数えない。
	inline void audit(TestContext& context, const RoadNetwork& roads, const RoadRoute& route,
		const Array<Settlement>& towns, bool developed)
	{
		constexpr double kCoreRadius = 750, kMinimumWideRun = 1000, kSharpCosine = .5;
		constexpr int kMinimumJunctions = 5;
		if (route.edgeIds.size() < 2) { context.expect(false, U"国道の区間が不足"); return; }
		const auto* first = roads.getEdge(route.edgeIds.front());
		const auto* second = roads.getEdge(route.edgeIds[1]);
		if (!first || !second) { context.expect(false, U"起点に削除済み区間がある"); return; }
		int node = (second->nodeA == first->nodeA || second->nodeB == first->nodeA) ? first->nodeB : first->nodeA;
		const Vec2 origin = roads.getNode(node)->position.xz();
		HashSet<int> nodes{ node }, edges;
		Array<double> run(towns.size(), 0.0), longest(towns.size(), 0.0);
		Array<int> junctions(towns.size(), 0);
		int turns = 0, changes = 0, missingTurns = 0, duplicates = 0, wrongWidth = 0;
		double length = 0, backtrack = 0;
		Vec2 heading{ 0, 0 };
		const RoadEdge* previous = nullptr;
		for (const int id : route.edgeIds)
		{
			const auto* edge = roads.getEdge(id);
			const auto curve = roads.getBezier(id);
			if (!edge || !curve || (edge->nodeA != node && edge->nodeB != node))
			{
				context.expect(false, U"国道{}号が節点{}と辺{}の間で不連続"_fmt(route.number, node, id));
				return;
			}
			const auto& joint = *roads.getNode(node);
			const bool forward = edge->nodeA == node;
			const int next = forward ? edge->nodeB : edge->nodeA;
			duplicates += !edges.insert(id).second || !nodes.insert(next).second;
			context.expect(edge->routeIds.count(route.id) == 1, U"所属路線の逆引きは一件");
			context.expect(edge->roadType == RoadType::Arterial && RoadHierarchy::rank(*edge) >= 2
				&& edge->lanes.front().dir != edge->lanes.back().dir && !edge->farmAccess, U"中央線付き双方向の幹線だけを通る");
			context.expect(RoadAlignment::respectsLimits(*curve, RoadType::Arterial), U"幹線の勾配・曲率を守る");
			const Vec2 into = (forward ? curve->tangent(0) : -curve->tangent(1)).xz().normalized();
			if (previous)
			{
				turns += heading.dot(into) < kSharpCosine;
				changes += previous->lanes.size() != edge->lanes.size();
				if (developed)
				{
					const auto connected = [&](int from, int to)
					{
						return joint.laneConnections.any([&](const LaneConnection& move)
						{
							return move.fromEdgeId == from && move.toEdgeId == to;
						});
					};
					missingTurns += !connected(previous->id, id) || !connected(id, previous->id);
				}
			}
			heading = (forward ? curve->tangent(1) : -curve->tangent(0)).xz().normalized();
			const Vec2 middle = curve->evaluate(.5f).xz();
			bool rural = true;
			for (size_t i = 0; i < towns.size(); ++i)
			{
				const double distance = towns[i].center.distanceFrom(middle);
				if (distance < towns[i].plan.halfExtent.length() + 500) { rural = false; }
				if (distance <= kCoreRadius && edge->lanes.size() >= 4)
				{
					run[i] += edge->length;
					longest[i] = Max(longest[i], run[i]);
					junctions[i] += joint.attachments.size() >= 3;
				}
				else { run[i] = 0; }
			}
			if (developed && rural && edge->lanes.size() != 2) { ++wrongWidth; }
			const double step = roads.getNode(next)->position.x - joint.position.x;
			backtrack += Max(0.0, origin.x < WORLD_SIZE * .5 ? -step : step);
			length += edge->length;
			node = next;
			previous = edge;
		}
		for (const auto& edge : roads.edges())
		{
			if (edge.id < 0 || !edge.routeIds.contains(route.id)) { continue; }
			context.expect(edges.contains(edge.id), U"逆引きにも路線外の辺を残さない");
		}
		const auto start = side(origin), end = side(roads.getNode(node)->position.xz());
		context.expect(start && end && *start != *end, U"路線の両端は地図の別の辺に届く");
		context.expectEqual(duplicates, 0, U"辺の重複・節点の再訪なし");
		context.expectEqual(missingTurns, 0, U"全交差点で国道の両方向に車線接続がある");
		context.expectEqual(wrongWidth, 0, U"平地の郊外では中央線付き二車線に戻る");
		context.expect(backtrack < 1, U"東西を結ぶ平野の国道で逆戻りが生じた（{}m）"_fmt(backtrack));
		if (!developed) { return; }
		context.expect(changes <= static_cast<int>(towns.size()) * 2, U"一街区だけ車線数が変わる箇所を作らない");
		context.expect(turns <= 2, U"平地で繰り返し急折しない");
		JSON report;
		report[U"number"] = route.number;
		report[U"edges"] = route.edgeIds.size();
		report[U"entrySide"] = start.value_or(-1);
		report[U"exitSide"] = end.value_or(-1);
		report[U"lengthM"] = length;
		report[U"reverseM"] = backtrack;
		report[U"sharpTurns"] = turns;
		report[U"widthChanges"] = changes;
		report[U"missingMovements"] = missingTurns;
		report[U"duplicates"] = duplicates;
		for (size_t i = 0; i < towns.size(); ++i)
		{
			context.expect(longest[i] >= kMinimumWideRun && junctions[i] >= kMinimumJunctions,
				U"各市中心を四車線で連続して通る（市{}、{}m、交差点{}）"_fmt(i, longest[i], junctions[i]));
			report[U"cities"][i][U"wideRunM"] = longest[i];
			report[U"cities"][i][U"junctions"] = junctions[i];
		}
		report.save(U"TestResults/regional_routes.json");
	}

	/// @brief 海を避けられる陸地だけを用意し、地図端の探索セルと三種の市街地を実際の生成手順で検証。
	inline void threeCities(TestContext& context)
	{
		constexpr uint64 kSeed = 42;
		constexpr double kHeight = 30;
		World world;
		world.reserveChunks();
		for (int z = 26; z < 38; ++z)
		{
			for (int x = 0; x < WORLD_CHUNKS; ++x)
			{
				world.installChunkDirect({ x, z }, { Grid<float>(HEIGHT_CELLS + 1, HEIGHT_CELLS + 1, kHeight), kHeight, kHeight });
			}
		}
		constexpr std::array kTypes{ UrbanStructure::Type::HistoricGrid, UrbanStructure::Type::RegionalHub, UrbanStructure::Type::TransitCorridor };
		Array<Settlement> towns;
		for (const Vec2 center : { Vec2{ 12288, 32768 }, Vec2{ 32768, 33768 }, Vec2{ 53248, 32768 } })
		{
			Settlement town;
			town.center = center;
			town.kind = MapGenerator::SettlementKind::RegionalCity;
			town.radius = GenerationSettings::get().placement_cityRadius;
			town.plan = UrbanMorphology::makePlan(UrbanMorphology::Origin::Castle, 0, {}, kSeed + towns.size(), true);
			UrbanStructure::apply(town.plan, kTypes[towns.size()]);
			towns << std::move(town);
		}
		RoadNetwork roads;
		MapGenerator::generateGlobalRoads(kSeed, towns, world, roads);
		const auto through = [](const RoadRoute& route)
		{
			return route.id >= 0 && route.kind == RoadRouteKind::NationalRoute && route.number > 0 && route.number < 100;
		};
		context.expectEqual(roads.routes().count_if(through), 1, U"地図端から地図端へ通じる一・二桁国道は一本");
		const auto found = std::find_if(roads.routes().begin(), roads.routes().end(), through);
		if (found == roads.routes().end()) { return; }
		const int id = found->id, number = found->number;
		audit(context, roads, *found, towns, false);
		MapGenerator::generateDistrictRoads(kSeed, towns, world, roads);
		RoadHierarchy::applyRuralStandards(towns, world, roads);
		RoadHierarchy::connect(towns, roads, true);
		const auto* route = roads.getRoute(id);
		context.expectEqual(roads.routes().count_if(through), 1, U"市内の切替で同じ番号の飛び地を作らない");
		context.expect(route && route->number == number && route->name == U"国道{}号"_fmt(number), U"元の路線ID・番号・名称を継承");
		if (route) { audit(context, roads, *route, towns, true); }
	}

	/// @brief 折り返す最小木で枝線と本線を分離し、既存の三桁国道と番号・所属を共有しないことを確認。
	inline void branches(TestContext& context)
	{
		World world;
		world.reserveChunks();
		for (int z = 27; z < 37; ++z)
		{
			for (int x = 0; x < WORLD_CHUNKS; ++x)
			{
				world.installChunkDirect({ x, z }, { Grid<float>(HEIGHT_CELLS + 1, HEIGHT_CELLS + 1, 30), 30, 30 });
			}
		}
		Array<Settlement> towns;
		for (const Vec2 center : { Vec2{ 32000, 32000 }, Vec2{ 14000, 32000 }, Vec2{ 50000, 32000 }, Vec2{ 32000, 36000 } })
		{
			Settlement town;
			town.center = center;
			town.kind = MapGenerator::SettlementKind::RegionalCity;
			towns << town;
		}
		RoadNetwork roads;
		const int a = roads.addNode({ 1000, 30, 30000 }), b = roads.addNode({ 1300, 30, 30000 });
		const int district = *roads.addEdge(a, b, { 1100, 30, 30000 }, { 1200, 30, 30000 }, RoadType::Arterial, 2);
		const int original = roads.addRoute(RoadRouteKind::NationalRoute, U"国道314号", { district }, 314);
		MapGenerator::generateGlobalRoads(0, towns, world, roads);
		HashSet<int> members, numbers;
		int trunks = 0;
		for (const auto& route : roads.routes())
		{
			if (route.id < 0 || route.kind != RoadRouteKind::NationalRoute) { continue; }
			context.expect(numbers.insert(route.number).second, U"支線と既存国道を含めて番号は一意");
			for (const int id : route.edgeIds) { context.expect(members.insert(id).second, U"支線を本線と二重登録しない"); }
			if (route.number > 0 && route.number < 100)
			{
				++trunks;
				audit(context, roads, route, towns, false);
			}
		}
		context.expectEqual(trunks, 1, U"主軸を外れる都市は三桁の支線へ分離");
		context.expectEqual(numbers.size(), 3, U"本線、支線、既存路線を各一本保持");
		const auto* retained = roads.getRoute(original);
		context.expect(retained && retained->number == 314 && retained->edgeIds == Array<int>{ district }, U"既存三桁国道を保持");
	}

	/// @brief 公共用地で市内に道路が一本も通らない場合、実際につながる最長区間だけが幹線番号を継ぐ。
	inline void blockedCity(TestContext& context)
	{
		World world;
		world.reserveChunks();
		for (int z = 30; z <= 33; ++z)
		{
			for (int x = 30; x <= 33; ++x)
			{
				world.installChunkDirect({ x, z }, { Grid<float>(HEIGHT_CELLS + 1, HEIGHT_CELLS + 1, 30), 30, 30 });
			}
		}
		RoadNetwork roads;
		Array<Settlement> towns(1);
		auto& town = towns.front();
		town.center = { 32768, 32768 };
		town.kind = MapGenerator::SettlementKind::RegionalCity;
		town.plan = UrbanMorphology::makePlan(UrbanMorphology::Origin::Castle, 0, {}, 42, false);
		town.plan.civic = RectF{ -2000, -2000, 4000, 4000 };
		Array<int> edges;
		int previous = roads.addNode({ 31268, 30, 32768 });
		for (const double x : { 31468., 32768., 34068., 34768. })
		{
			const Vec3 p = roads.getNode(previous)->position, q{ x, 30, 32768 };
			const int next = roads.addNode(q);
			edges << *roads.addEdge(previous, next, p + (q - p) / 3, q - (q - p) / 3, RoadType::Arterial, 2);
			previous = next;
		}
		const int id = roads.addRoute(RoadRouteKind::NationalRoute, U"国道8号", edges, 8);
		roads.addRoute(RoadRouteKind::NationalRoute, U"国道314号", edges, 314);
		MapGenerator::generateDistrictRoads(42, towns, world, roads);
		const auto count = [&](int number)
		{
			return roads.routes().count_if([&](const RoadRoute& route) { return route.id >= 0 && route.number == number; });
		};
		context.expectEqual(count(8), 1, U"切断された短い断片へ同一の幹線番号を複製しない");
		context.expectEqual(count(314), 2, U"三桁国道は従来どおり両側で所属を保持");
		const auto* route = roads.getRoute(id);
		const auto* near = roads.getEdge(edges.front());
		const auto* far = roads.getEdge(edges.back());
		context.expect(route && route->edgeIds.contains(edges.back()) && !route->edgeIds.contains(edges.front())
			&& near && !near->routeIds.contains(id) && far && far->routeIds.contains(id), U"短い側も道路は残り、長い側の幹線だけに元のIDを残す");
	}

	/// @brief 外部流入車線から反対側の流出車線・料金所までを、車線変更と交差点を含む実際の走行グラフで検査する。
	inline void checkTraffic(TestContext& context, const RoadNetwork& roads, int west, int east, int booths, bool linked)
	{
		const auto graph = SimGraph::build(roads);
		const auto outside = OutsideConnections::find(roads, graph);
		TrafficGraph traffic;
		traffic.rebuild(graph, 0, {});
		const auto* plaza = graph.getEdge(booths);
		for (const int origin : { west, east })
		{
			const auto connection = [&](int node) -> const OutsideConnections::Connection*
			{
				for (const auto& entry : outside) { if (entry.nodeId == node) { return &entry; } }
				return nullptr;
			};
			const auto* a = connection(origin);
			const auto* b = connection(origin == west ? east : west);
			if (!a || !b || a->inboundLanes.size() != 1 || a->outboundLanes.size() != 1 || b->outboundLanes.size() != 1)
			{
				context.expect(false, U"東西両端に外部流入・流出が各一車線必要");
				return;
			}
			const int start = traffic.entryNodeId(a->edgeId, a->inboundLanes.front());
			context.expect(traffic.dijkstra(start, b->edgeId, b->outboundLanes.front()).found, U"国道を端から反対側まで通過できる");
			bool toToll = false, fromToll = false;
			for (int lane = 0; lane < static_cast<int>(plaza->lanes.size()); ++lane)
			{
				if (!TrafficSpawn::laneOpen(*plaza, lane)) { continue; }
				if (TrafficCommon::isForwardLane(*plaza, lane))
				{
					fromToll |= traffic.dijkstra(traffic.entryNodeId(booths, lane), a->edgeId, a->outboundLanes.front()).found;
				}
				else { toToll |= traffic.dijkstra(start, booths, lane).found; }
			}
			context.expect(toToll == linked && fromToll == linked,
				U"外部端点{}と料金所の往復（期待{}、入口{}、出口{}）"_fmt(origin, linked, toToll, fromToll));
		}
	}

	/// @brief 逆向きに登録した国道の先頭辺を横切る IC 取付道路。外部端への直結・20m 分割・通常交差・立体交差を比較。
	inline void interchange(TestContext& context)
	{
		const auto& c = GenerationSettings::get();
		World world;
		world.reserveChunks();
		for (int z = 30; z <= 33; ++z)
		{
			for (int x = 0; x < 4; ++x)
			{
				world.installChunkDirect({ x, z }, { Grid<float>(HEIGHT_CELLS + 1, HEIGHT_CELLS + 1, 30), 30, 30 });
			}
		}
		enum class Site { Endpoint, Short, Crossing, Overpass };
		for (const auto site : { Site::Endpoint, Site::Short, Site::Crossing, Site::Overpass })
		{
			RoadNetwork roads;
			const auto node = [&](double x, double z, double height = 30) { return roads.addNode({ x, height, 32768 + z }); };
			const auto line = [&](int a, int b, int lanes = 2, RoadType type = RoadType::Arterial)
			{
				const Vec3 p = roads.getNode(a)->position, q = roads.getNode(b)->position;
				const int id = *roads.addEdge(a, b, p.lerp(q, 1.0 / 3), p.lerp(q, 2.0 / 3), type, lanes);
				roads.getEdge(id)->edgeState = EdgeState::Open;
				return id;
			};
			const bool elevated = site == Site::Overpass;
			const double level = elevated ? 42 : 30;
			const int west = node(10, 0, level), east = node(WORLD_SIZE - 10, 0, level);
			const int inner = node(1200, 0, level), city = node(2400, 0, level);
			const Array<int> original{ line(inner, west), line(inner, city, 4), line(city, east) };
			for (const int id : original) { roads.getEdge(id)->useElevation = elevated; }
			const int routeId = roads.addRoute(RoadRouteKind::NationalRoute, U"国道8号", original, 8);
			const double ruralWidth = roads.getEdge(original.front())->totalWidth(), urbanWidth = roads.getEdge(original[1])->totalWidth();
			// 最寄りの一般道に向かうと西端の20m先で交差する。近くの別候補なら39.5m残せる。
			const double x = site == Site::Short ? 30 : 500, z = site == Site::Short ? -20 : -300;
			if (site != Site::Endpoint)
			{
				const int target = node(x, 200);
				line(target, node(x, 450));
				if (site == Site::Short) { line(target, node(x + 205, 190)); }
			}

			// 料金所の出入口・すり付け・往復1+1の取付道路を本番と同じ断面・向きで配置。
			using Toll = ExpresswayCrossSection::TollPlazaLayout;
			const double stemZ = z - c.expressway_accessLength;
			const double endZ = stemZ - (c.expressway_tollStemLength - Toll::kSectionLength) * .5;
			const int outer = node(x, z), middle = node(x, stemZ + c.expressway_accessAddedLaneLength), stem = node(x, stemZ);
			const int boothA = node(x, endZ - Toll::kSectionLength), boothB = node(x, endZ);
			const int booths = line(boothA, boothB, 4, RoadType::Expressway), taper = line(boothB, stem, 4, RoadType::Expressway);
			ExpresswayCrossSection::applyTollPlaza(*roads.getEdge(booths));
			ExpresswayCrossSection::applyTollTaper(*roads.getEdge(taper), false);
			Array<int> access{ line(middle, stem), line(outer, middle) };
			for (const int id : access) { ExpresswayCrossSection::applyBypass(*roads.getEdge(id), ExpresswayCrossSection::BypassVariant::OneOne); }
			for (const int id : { booths, taper, access.front(), access.back() })
			{
				const auto* edge = roads.getEdge(id);
				roads.rebuildNodeConnectivity(edge->nodeA, edge->nodeB);
			}
			RoadSpans motorway;
			motorway.add(roads, booths);
			motorway.add(roads, taper);
			audit(context, roads, *roads.getRoute(routeId), {}, false);
			checkTraffic(context, roads, west, east, booths, false);
			const auto number = ExpresswayNetwork::connectAccess(roads, world, outer, { 0, 1 }, motorway, access, U"平野IC");
			context.expect(number && *number == (elevated ? 0 : 8), U"出口案内には実際に接続した国道の番号を使い、立体交差は除く");
			checkTraffic(context, roads, west, east, booths, !elevated);

			const auto* route = roads.getRoute(routeId);
			const bool split = site == Site::Crossing || site == Site::Short;
			if (!route || route->number != 8 || route->edgeIds.size() != original.size() + split)
			{
				context.expect(false, U"国道8号の所属を保ち、平面交差のときだけ一辺増える");
				continue;
			}
			audit(context, roads, *route, {}, false);
			for (size_t i = 0; i < route->edgeIds.size(); ++i)
			{
				const auto* edge = roads.getEdge(route->edgeIds[i]);
				const bool wide = i == 1u + split;
				context.expect(edge && edge->lanes.size() == (wide ? 4 : 2) && edge->totalWidth() == (wide ? urbanWidth : ruralWidth),
					U"両側の二車線と市内四車線の順序・幅を保持");
				if (!split || i >= 2) { context.expect(route->edgeIds[i] == original[i - split], U"分割対象外の道路IDを保持"); }
			}
			const auto* first = roads.getEdge(route->edgeIds.front());
			const double expected = site == Site::Short ? 20.0 + 205.0 * 20 / 210 : split ? 490.0 : 1190.0;
			context.expect(first && first->nodeB == west && Abs(first->length - expected) < .1, U"逆向きの先頭辺は西端を保ち、選択された交差点まで延びる");
		}
	}

	inline void registerTests(TestRunner& runner)
	{
		runner.add(U"RegionalRoutes.ThreeCities", threeCities);
		runner.add(U"RegionalRoutes.Branches", branches);
		runner.add(U"RegionalRoutes.BlockedCity", blockedCity);
		runner.add(U"RegionalRoutes.Interchange", interchange);
	}
}
