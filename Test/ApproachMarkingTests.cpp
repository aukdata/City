#include "TestCases.hpp"
#include "TestRunner.hpp"
#include "src/gen/GenerationSettings.hpp"
#include "src/road/RoadMarkingGenerator.hpp"
#include "src/traffic/TrafficSpawn.hpp"
#include "src/traffic/VehicleManager.hpp"

namespace
{
	/// @brief 中心で直交する十字路。奇数番目の道路は中心を A 端にして、両方の端の向きを確かめる。
	struct Crossroads
	{
		RoadNetwork roads;
		int center = -1;
		Array<int> edges;

		Crossroads(int lanes, double armLength, RoadType type = RoadType::Arterial)
		{
			center = roads.addNode({ 500, 0, 500 });
			const Vec3 origin = roads.getNode(center)->position;
			for (int i = 0; i < 4; ++i)
			{
				const Vec3 direction{ Math::Round(Math::Cos(i * Math::HalfPi)), 0, Math::Round(Math::Sin(i * Math::HalfPi)) };
				const int outer = roads.addNode(origin + direction * armLength);
				const Vec3 nearCenter = origin + direction * (armLength / 3), nearOuter = origin + direction * (armLength * 2 / 3);
				edges << (i % 2 ? *roads.addEdge(center, outer, nearCenter, nearOuter, type, lanes)
					: *roads.addEdge(outer, center, nearOuter, nearCenter, type, lanes));
			}
			roads.updateNodeCutoffs(center);
			roads.rebuildLaneConnections(center);
		}

		/// @brief 標示から交差点の切り口までの距離。
		float distanceFromMouth(const RoadMarkingPlacement& marking) const
		{
			const auto& edge = *roads.getEdge(marking.edgeId);
			return edge.nodeA == center ? marking.arcOffset - edge.cutoffA
				: roads.getBezier(edge.id)->totalLength - marking.arcOffset - edge.cutoffB;
		}

		Array<RoadMarkingPlacement> markings(int edgeId, RoadMarkingKind kind) const
		{
			auto all = RoadMarkingGenerator::collectEdge(roads, *roads.getEdge(edgeId));
			all.append(RoadMarkingGenerator::collectNode(roads, center, true));
			return all.filter([&](const RoadMarkingPlacement& value) { return value.edgeId == edgeId && value.kind == kind; });
		}
	};
}

void registerApproachMarkingTests(TestRunner& runner)
{
	runner.add(U"ApproachMarkings.OrderAndMeasuredSpacing", [](TestContext& context)
	{
		const auto& settings = GenerationSettings::get();
		const Crossroads scene{ 4, 150 };
		for (const int id : scene.edges)
		{
			const auto crosswalks = scene.markings(id, RoadMarkingKind::Crosswalk);
			const auto lines = scene.markings(id, RoadMarkingKind::StopLine);
			const auto arrows = scene.markings(id, RoadMarkingKind::DirectionArrow);
			context.expectEqual(crosswalks.size(), 1, U"流入路に横断歩道が 1 本ある");
			context.expectEqual(lines.size(), 1, U"流入路に停止線が 1 本ある");
			context.expectEqual(arrows.size(), 4, U"片側 2 車線には矢印が 2 列並ぶ");
			if (crosswalks.isEmpty() || lines.isEmpty() || arrows.isEmpty()) { continue; }

			const float crosswalkFar = scene.distanceFromMouth(crosswalks[0]) + crosswalks[0].length * .5f;
			const float line = scene.distanceFromMouth(lines[0]);
			context.expectNear(crosswalks[0].length, settings.roadMarkings_crosswalkDepth, 1e-4, U"横断歩道の奥行は設定どおり");
			context.expectNear(line - crosswalkFar, settings.roadMarkings_stopLineGap, 1e-3, U"停止線は横断歩道の手前に離して引く");
			for (const auto& arrow : arrows)
			{
				const float gap = scene.distanceFromMouth(arrow) - arrow.length * .5f - line - settings.roadMarkings_arrowGap;
				context.expect(Abs(gap) < 1e-3 || Abs(gap - settings.roadMarkings_arrowSpacing) < 1e-3, U"矢印は停止線の手前に決まった間隔で並ぶ");
				context.expect(Abs(arrow.lateralCenter - lines[0].lateralCenter) < lines[0].width * .5f, U"矢印は停止線と同じ流入側にある");
			}
			const auto curve = scene.roads.getBezier(id);
			const auto& edge = *scene.roads.getEdge(id);
			for (const auto& paint : scene.markings(id, RoadMarkingKind::LaneLine))
			{
				const float nearest = edge.nodeA == scene.center ? paint.arcOffset - edge.cutoffA
					: curve->totalLength - edge.cutoffB - paint.arcOffset - paint.length;
				context.expectNear(nearest, line, 1e-3, U"車線の線は停止線で終わり、横断歩道を通らない");
			}
		}
	});

	runner.add(U"ApproachMarkings.SingleLaneAndShortBlocks", [](TestContext& context)
	{
		const Crossroads narrow{ 2, 150 };
		for (const int id : narrow.edges)
		{
			context.expectEqual(narrow.markings(id, RoadMarkingKind::StopLine).size(), 1, U"片側 1 車線にも停止線がある");
			context.expect(narrow.markings(id, RoadMarkingKind::DirectionArrow).isEmpty(), U"全方向へ進める 1 車線には矢印を描かない");
		}
		const Crossroads wide{ 6, 150 };
		const auto deep = wide.markings(wide.edges[0], RoadMarkingKind::Crosswalk);
		context.expect(deep.size() == 1 && Abs(deep[0].length - GenerationSettings::get().roadMarkings_wideCrosswalkDepth) < 1e-4,
			U"片側 3 車線以上の横断歩道は奥行を広げる");

		for (const double length : { 20.0, 30.0, 40.0, 50.0, 70.0 })
		{
			const Crossroads block{ 4, length };
			for (const int id : block.edges)
			{
				const auto& edge = *block.roads.getEdge(id);
				const float usable = block.roads.getBezier(id)->totalLength - edge.cutoffA - edge.cutoffB;
				for (const auto kind : { RoadMarkingKind::StopLine, RoadMarkingKind::DirectionArrow })
				{
					for (const auto& marking : block.markings(id, kind))
					{
						context.expect(block.distanceFromMouth(marking) + marking.length * .5f < usable, U"短い道路でも標示が反対側の交差点へ入らない");
					}
				}
			}
		}
	});

	runner.add(U"ApproachMarkings.ManualSuppressionMovesStopPosition", [](TestContext& context)
	{
		Crossroads scene{ 4, 150 };
		const int id = scene.edges[0];
		RoadMarkingPlacement hidden;
		hidden.kind = RoadMarkingKind::Crosswalk; hidden.scope = RoadMarkingScope::Edge; hidden.edgeId = id;
		hidden.overrideMode = RoadMarkingOverrideMode::Suppress;
		scene.roads.addManualMarking(hidden);
		const auto approach = RoadMarkingGenerator::approachAt(scene.roads, *scene.roads.getEdge(id), scene.center);
		context.expect(!approach.crosswalk, U"手動で消した横断歩道は配置しない");
		context.expect(approach.stopLine && *approach.stopLine == GenerationSettings::get().roadMarkings_stopLineWithoutCrosswalk,
			U"横断歩道がなければ停止線は交差点の近くへ戻る");
	});

	runner.add(U"ApproachMarkings.VehiclesStopBehindLine", [](TestContext& context)
	{
		const Crossroads scene{ 4, 220 };
		const auto graph = SimGraph::build(scene.roads);
		const auto& settings = GenerationSettings::get();
		int stopped = 0;
		for (size_t index = 0; index < scene.edges.size(); ++index)
		{
			const int id = scene.edges[index];
			const auto& edge = *graph.getEdge(id);
			const bool centerIsA = edge.nodeA == scene.center;
			const auto& line = centerIsA ? edge.stopLineA : edge.stopLineB;
			context.expect(line.has_value(), U"車が使う道路情報に停止線の位置が入る");
			// spawnOnEdge は先頭の車線を使うので、その車線が中心へ向かう道路だけを走らせる。
			if (!line || edge.lanes[0].dir != (centerIsA ? LaneDir::Backward : LaneDir::Forward)) { continue; }
			for (const auto type : { VehicleType::PassengerCar, VehicleType::Bus })
			{
				VehicleManager manager;
				manager.init(graph, scene.roads);
				TrafficDemand demand; demand.targetVehicleCount = 0;
				manager.setTrafficDemand(demand);
				manager.spawnOnEdge(id, graph, type, scene.edges[(index + 2) % 4]);
				const HashSet<int> visible(scene.edges.begin(), scene.edges.end());
				GameTime now{};
				for (int frame = 0; frame < 60 * 90; ++frame)
				{
					manager.setPedestrianCrossings({ scene.center });
					manager.update(1.0 / 60, now, graph, scene.roads, visible);
				}
				if (manager.vehicles().isEmpty()) { context.expect(false, U"車が残っている"); continue; }
				const auto& car = manager.vehicles().front();
				++stopped;
				context.expect(car.currentEdge == id && car.location == VehicleLocation::OnLane, U"横断中は交差点へ入らない");
				const auto& road = *scene.roads.getEdge(id);
				const float mouth = centerIsA ? car.arcPos - road.cutoffA : edge.length - road.cutoffB - car.arcPos;
				const float front = mouth - static_cast<float>(TrafficSpawn::vehicleLength(type)) * .5f - *line;
				context.expect(front > settings.roadMarkings_vehicleStopMargin - .3f && front < settings.roadMarkings_vehicleStopMargin + 2.5f,
					U"車の前端が停止線のすぐ手前で止まる: {:.2f} m"_fmt(front));
			}
		}
		context.expect(stopped >= 2, U"乗用車とバスの両方で停止位置を確かめた");
	});
}
