#include "JunctionGuidanceCases.hpp"
#include "TestCases.hpp"
#include "TestRunner.hpp"
#include "CrosswalkSurfaceTests.hpp"
#include "ScrambleCrossingTests.hpp"
#include "src/asset/AssetRegistrar.hpp"
#include "src/gen/GenerationSettings.hpp"
#include "src/render/RoadRenderer.hpp"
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

	/// @brief 描画される三角形だけを道路方向へ投影し、標示の前後端を測る。
	std::pair<double, double> extent(const MeshData& mesh, Vec3 origin, Vec3 direction)
	{
		double low = Math::Inf, high = -Math::Inf;
		for (const auto& face : mesh.indices)
		{
			for (const auto index : { face.i0, face.i1, face.i2 })
			{
				const double s = (Vec3{ mesh.vertices[index].pos } - origin).dot(direction);
				low = Min(low, s);
				high = Max(high, s);
			}
		}
		return { low, high };
	}

	/// @brief 投影後の矢印の尖端などが三角形頂点として残ったか（平面位置を比較）。
	bool hasPoint(const MeshData& mesh, Vec3 point)
	{
		for (const auto& face : mesh.indices)
		{
			for (const auto index : { face.i0, face.i1, face.i2 })
			{
				if (Vec3{ mesh.vertices[index].pos }.xz().distanceFrom(point.xz()) < .001) { return true; }
			}
		}
		return false;
	}
}

void registerApproachMarkingTests(TestRunner& runner)
{
	CrosswalkTests::registerTests(runner);
	runner.add(U"ApproachMarkings.ScrambleCrossing", [](TestContext& context)
	{
		ScrambleCrossingTests::run([&](bool pass, StringView message) { context.expect(pass, message); },
			U"TestResults/scramble_crossing.bin");
	});
	runner.add(U"ApproachMarkings.JunctionGuidance.RightTurn", GuidanceCases::rightTurn);
	runner.add(U"ApproachMarkings.JunctionGuidance.Islands", GuidanceCases::islands);
	runner.add(U"ApproachMarkings.JunctionGuidance.Corners", GuidanceCases::corners);
	runner.add(U"ApproachMarkings.JunctionGuidance.Overrides", GuidanceCases::overrides);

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
			const auto boundaries = scene.markings(id, RoadMarkingKind::LaneLine);
			context.expectEqual(boundaries.size(), 5, U"4 車線の全境界を一度ずつ生成する");
			int incoming = 0;
			for (const auto& paint : boundaries)
			{
				const float nearest = edge.nodeA == scene.center ? paint.arcOffset - edge.cutoffA
					: curve->totalLength - edge.cutoffB - paint.arcOffset - paint.length;
				const bool entry = (edge.nodeA == scene.center ? 1 : -1) * paint.lateralCenter > 0;
				incoming += entry;
				context.expectNear(nearest, entry ? line + lines[0].length * .5f : crosswalkFar + .15f, 1e-3,
					U"流入の境界は停止線の手前縁、中央と流出側は横断歩道の手前で終わる");
				context.expect(nearest > crosswalkFar, U"どの線も横断歩道を通らない");
			}
			context.expectEqual(incoming, 2, U"流入の境界と外側線だけを停止線で切る");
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
				const auto approach = RoadMarkingGenerator::approachAt(block.roads, edge, block.center);
				if (approach.crosswalk)
				{
					const float far = block.distanceFromMouth(*approach.crosswalk) + approach.crosswalk->length * .5f;
					const float gap = approach.stopLine.value_or(0.f) - approach.stopThickness * .5f - far;
					context.expect(gap >= 1 && gap <= 5, U"短区間も停止線と横断歩道の塗装間隔が 1～5 m");
				}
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

	runner.add(U"ApproachMarkings.ProjectedPaint", [](TestContext& context)
	{
		const World world;
		ArrowMarkingRegistry registry;
		context.expect(registry.load(U"../../App/assets/road_markings"), U"本番の矢印を読み込む");
		context.expectEqual(registry.size(), 5, U"直進、左右折、直進と左右折の全 5 種類");
		for (const auto type : { RoadArrowType::Straight, RoadArrowType::Left, RoadArrowType::Right,
			RoadArrowType::StraightLeft, RoadArrowType::StraightRight })
		{
			const auto* mesh = registry.getMesh(type);
			context.expect(mesh && !mesh->indices.isEmpty(), U"矢印の三角形がある");
			if (!mesh) { continue; }
			const bool turnOnly = type == RoadArrowType::Left || type == RoadArrowType::Right;
			context.expect(hasPoint(*mesh, { -2.5, 0, -.075 }) && hasPoint(*mesh, { -2.5, 0, .075 }), U"軸幅は 15 cm");
			if (!turnOnly)
			{
				const double base = type == RoadArrowType::Straight ? 0 : .3;
				context.expect(hasPoint(*mesh, { 2.5, 0, 0 }) && hasPoint(*mesh, { base, 0, -.225 })
					&& hasPoint(*mesh, { base, 0, .225 }), U"直進の先端は軸上で底辺は左右対称");
			}
			if (type != RoadArrowType::Straight)
			{
				const double x = turnOnly ? 1.4 : -1.1;
				const double side = type == RoadArrowType::Left || type == RoadArrowType::StraightLeft ? -1 : 1;
				context.expect(hasPoint(*mesh, { x, 0, side * .6 }) && hasPoint(*mesh, { x - 1.1, 0, side * .3 })
					&& hasPoint(*mesh, { x + 1.1, 0, side * .3 }), U"左右折の先端が底辺中央を向く");
			}
		}

		const Crossroads scene{ 4, 150 };
		for (const int id : scene.edges)
		{
			const auto& edge = *scene.roads.getEdge(id);
			const auto curve = *scene.roads.getBezier(id);
			const bool atA = edge.nodeA == scene.center;
			const auto origin = curve.positionAt(atA ? edge.cutoffA : curve.totalLength - edge.cutoffB);
			const auto outward = curve.tangentAt(0) * (atA ? 1.0 : -1.0);
			const auto right = tangentToRight(-outward);
			const auto stops = RoadRenderDetail::stopLineMeshes(scene.roads, scene.markings(id, RoadMarkingKind::StopLine), world);
			const auto bars = RoadRenderDetail::crosswalkMeshes(scene.roads, scene.markings(id, RoadMarkingKind::Crosswalk), world);
			context.expect(stops.size() == 1 && bars.size() == 1, U"路面投影後も横断歩道と停止線が各 1 本");
			if (stops.isEmpty() || bars.isEmpty()) { continue; }
			const auto [front, back] = extent(stops[0].mesh, origin, outward);
			const auto [start, end] = extent(bars[0].mesh, origin, outward);
			context.expectNear(back - front, .45, .001, U"停止線の塗装幅");
			context.expectNear(end - start, 4.5, .001, U"全白帯が同じ範囲内に並ぶ");
			context.expectNear(front - end, 2.775, .001, U"停止線と白帯の実際の空き");
			context.expectNear(extent(stops[0].mesh, origin, right).second, -.075, .001, U"停止線と中央線が面積を持って重ならない");
			for (const auto& line : scene.markings(id, RoadMarkingKind::LaneLine))
			{
				const auto meshes = RoadRenderDetail::laneLineMeshes(scene.roads, edge, curve, world, edge.cutoffA, edge.cutoffB, { line });
				context.expectEqual(meshes.size(), 1, U"線の本体が路盤に残る");
				if (meshes.isEmpty()) { continue; }
				const auto& mesh = meshes[0].mesh;
				const double nearest = extent(mesh, origin, outward).first;
				const bool entry = (atA ? 1 : -1) * line.lateralCenter > 0;
				context.expectNear(nearest, entry ? back : end + .15, .001, U"路面上の先端が停止線または横断歩道にそろう");
				if (line.boundaryType == LineType::DashedWhite)
				{
					double firstEnd = 0, nextStart = Math::Inf;
					for (const auto& vertex : mesh.vertices)
					{
						const double s = (Vec3{ vertex.pos } - origin).dot(outward) - nearest;
						if (s < 10) { firstEnd = Max(firstEnd, s); }
						else { nextStart = Min(nextStart, s); }
					}
					context.expectNear(firstEnd, 6, .001, U"最初の破線は 6 m");
					context.expectNear(nextStart - firstEnd, 9, .001, U"一般道の破線間隔は 9 m");
				}
			}
			for (const auto& arrow : scene.markings(id, RoadMarkingKind::DirectionArrow))
			{
				const auto meshes = RoadRenderDetail::arrowMeshes(scene.roads, { arrow }, world, registry);
				context.expectEqual(meshes.size(), 1, U"矢印の投影が残る");
				if (meshes.isEmpty()) { continue; }
				const auto& mesh = meshes[0].mesh;
				const auto anchor = curve.positionAt(arrow.arcOffset) + tangentToRight(curve.tangentAt(arrow.arcOffset)) * arrow.lateralCenter;
				const bool left = (anchor - origin).dot(right) < -3.85;
				context.expect(hasPoint(mesh, anchor - outward * 2.5), U"交差点側に直進の先端がある");
				context.expect(hasPoint(mesh, anchor + outward * 1.1 + right * (left ? -.6 : .6)), U"運転者の左車線は左直、右車線は右直");
				context.expect(extent(mesh, origin, outward).first > back, U"最も前の矢じりでも停止線に重ならない");
			}
		}
	});

	runner.add(U"ApproachMarkings.OneWayAndOverrides", [](TestContext& context)
	{
		Crossroads scene{ 4, 150 };
		const int id = scene.edges[0];
		auto& edge = *scene.roads.getEdge(id);
		for (auto& lane : edge.lanes) { lane.dir = LaneDir::Backward; }
		scene.roads.rebuildLaneConnections(scene.center);
		const auto graph = SimGraph::build(scene.roads);
		context.expect(!graph.getEdge(id)->stopLineB, U"流出専用側に交通の停止位置を残さない");
		context.expect(scene.markings(id, RoadMarkingKind::StopLine).isEmpty(), U"流出専用側は停止線なし");
		context.expectEqual(scene.markings(id, RoadMarkingKind::Crosswalk).size(), 1, U"流出側の横断歩道は残す");
		const auto wide = scene.markings(id, RoadMarkingKind::Crosswalk);
		if (wide.isEmpty()) { return; }
		context.expectNear(wide[0].length, 7, .001, U"一方通行 4 車線は広幅員の横断歩道を使う");
		for (const auto& lane : scene.markings(id, RoadMarkingKind::LaneLine))
		{
			context.expectNear(scene.distanceFromMouth(lane) - lane.length, 8.55, .001, U"一方通行の流出部は全線が横断歩道手前まで続く");
		}
		for (auto& lane : edge.lanes) { lane.dir = LaneDir::Forward; }
		edge.lanes[1].op = OpState::Closed;
		scene.roads.rebuildLaneConnections(scene.center);
		const auto separated = scene.markings(id, RoadMarkingKind::StopLine);
		context.expectEqual(separated.size(), 2, U"閉鎖車線を挟んだ停止線は分離する");
		for (const auto& line : separated)
		{
			context.expect(Abs(line.lateralCenter - edge.lanes[1].centerAt(0)) > line.width * .5f, U"閉鎖車線を塗らない");
		}
		const auto original = scene.markings(id, RoadMarkingKind::Crosswalk);
		context.expectEqual(original.size(), 1, U"手動置換の対象を用意");
		if (original.isEmpty() || separated.isEmpty()) { return; }
		auto replacement = original.front();
		replacement.overrideMode = RoadMarkingOverrideMode::Replace;
		replacement.arcOffset -= 2.f;
		scene.roads.addManualMarking(replacement);
		auto approach = RoadMarkingGenerator::approachAt(scene.roads, edge, scene.center);
		context.expectNear(approach.stopLine.value_or(0), 13.4, .001, U"手動で移した横断歩道に停止位置も追従");
		context.expectEqual(scene.markings(id, RoadMarkingKind::Crosswalk).size(), 1, U"手動置換した横断歩道を二重生成しない");
		auto line = separated.front();
		line.overrideMode = RoadMarkingOverrideMode::Replace;
		line.arcOffset -= 4.f;
		scene.roads.addManualMarking(line);
		const auto manual = SimGraph::build(scene.roads);
		context.expectNear(manual.getEdge(id)->stopLineB.value_or(0), 15.4, .001, U"停止線の手動置換を交通に反映");
		context.expectEqual(scene.markings(id, RoadMarkingKind::StopLine).size(), 1, U"手動置換はノードの自動停止線を消す");
		scene.roads.clearManualMarkings();
		line.overrideMode = RoadMarkingOverrideMode::Suppress;
		scene.roads.addManualMarking(line);
		context.expect(!RoadMarkingGenerator::approachAt(scene.roads, edge, scene.center).stopLine, U"非表示の停止線は交通にも残さない");
		context.expect(scene.markings(id, RoadMarkingKind::DirectionArrow).isEmpty(), U"停止線を抑制した端に自動矢印を残さない");
	});

	runner.add(U"ApproachMarkings.OppositeStopAndSkew", [](TestContext& context)
	{
		Crossroads scene{ 4, 70 };
		const int id = scene.edges[0], far = scene.roads.getEdge(id)->nodeA;
		const auto origin = scene.roads.getNode(far)->position;
		for (double sign : { -1.0, 1.0 })
		{
			const Vec3 direction{ 0, 0, sign };
			const int outer = scene.roads.addNode(origin + direction * 120);
			const auto side = scene.roads.addEdge(far, outer, origin + direction * 40, origin + direction * 80, RoadType::Arterial, 4);
			context.expect(side.has_value(), U"反対端の交差道路を生成");
		}
		scene.roads.updateNodeCutoffs(far);
		scene.roads.rebuildLaneConnections(far);
		const auto& edge = *scene.roads.getEdge(id);
		const auto curve = *scene.roads.getBezier(id);
		const auto original = RoadMarkingGenerator::approachAt(scene.roads, edge, far);
		context.expect(original.crosswalk.has_value(), U"反対端に横断歩道がある");
		if (!original.crosswalk) { return; }
		auto crossing = *original.crosswalk;
		crossing.overrideMode = RoadMarkingOverrideMode::Replace;
		crossing.angleOffset = static_cast<float>(15_deg);
		scene.roads.addManualMarking(crossing);
		const auto nearEnd = RoadMarkingGenerator::approachAt(scene.roads, edge, scene.center);
		const double slope = 1.4 / (crossing.width * .5); // 奥行の半分を除いた切り口までの余裕
		auto inset = crossing;
		inset.arcOffset += 1;
		context.expectNear(RoadMarkingGenerator::fitCrosswalk(inset, edge, curve.totalLength).angleOffset, 15_deg, .001,
			U"十分な余裕があれば手動設定の角度を保つ");
		const auto farEnd = RoadMarkingGenerator::approachAt(scene.roads, edge, far);
		context.expectNear(nearEnd.stopLine.value_or(0), 2, .001, U"自動横断歩道が消えた端の停止線");
		context.expectNear(farEnd.stopLine.value_or(0), 8.9 + crossing.width * .5 * slope, .001,
			U"斜め横断の手前まで停止線を下げる");
		const auto arrows = scene.markings(id, RoadMarkingKind::DirectionArrow);
		context.expectEqual(arrows.size(), 2, U"反対端の横断歩道に入る 2 列目だけを省く");
		const World world;
		const auto meshes = RoadRenderDetail::crosswalkMeshes(scene.roads, { crossing }, world);
		context.expectEqual(meshes.size(), 1, U"手動で斜めに移した横断歩道の縞が残る");
		if (meshes.isEmpty()) { return; }
		const Vec3 center = curve.positionAt(crossing.arcOffset);
		const Vec3 along = curve.tangentAt(crossing.arcOffset), right = tangentToRight(along);
		const int count = static_cast<int>(Floor((crossing.width + .45) / .9));
		for (int i = 0; i < count; ++i)
		{
			const double offset = (i - (count - 1) * .5) * .9;
			const auto bar = center + right * (crossing.lateralCenter + offset) + along * (offset * slope);
			context.expect(hasPoint(meshes[0].mesh, bar + right * .225 + along * 2.25)
				&& hasPoint(meshes[0].mesh, bar - right * .225 - along * 2.25), U"斜交でも縞は車道に平行で幅・間隔は各 45 cm");
		}
	});

	runner.add(U"ApproachMarkings.CurveAndPriority", [](TestContext& context)
	{
		Crossroads scene{ 4, 150 };
		const int id = scene.edges[1];
		auto& edge = *scene.roads.getEdge(id);
		edge.ctrlB.x += 15;
		for (auto& lane : edge.lanes)
		{
			lane.offsetB_L += 1;
			lane.offsetB_R += 1;
		}
		scene.roads.rebuildLaneConnections(scene.center);
		const World world;
		const auto curve = *scene.roads.getBezier(id);
		const auto crossings = scene.markings(id, RoadMarkingKind::Crosswalk);
		const auto arrows = scene.markings(id, RoadMarkingKind::DirectionArrow);
		context.expect(crossings.size() == 1 && arrows.size() == 4, U"緩い曲線で標示を落とさない");
		if (crossings.isEmpty()) { return; }
		const auto origin = curve.positionAt(crossings[0].arcOffset);
		const auto tangent = curve.tangentAt(crossings[0].arcOffset);
		const auto meshes = RoadRenderDetail::laneLineMeshes(scene.roads, edge, curve, world, edge.cutoffA, edge.cutoffB,
			scene.markings(id, RoadMarkingKind::LaneLine));
		context.expectEqual(meshes.size(), 5, U"曲線上でも 5 本を描画する");
		for (const auto& batch : meshes)
		{
			context.expect(extent(batch.mesh, origin, tangent).first > crossings[0].length * .5, U"カーブ内側でも白帯に線が重ならない");
		}
		ArrowMarkingRegistry registry;
		context.expect(registry.load(U"../../App/assets/road_markings"), U"曲線上の本番矢印");
		for (const auto& arrow : arrows)
		{
			const float arc = arrow.arcOffset - 2.5f;
			const auto tip = curve.positionAt(arc) + tangentToRight(curve.tangentAt(arc))
				* edge.lanes[arrow.laneIndex].centerAt(arc / curve.totalLength);
			const auto projected = RoadRenderDetail::arrowMeshes(scene.roads, { arrow }, world, registry);
			context.expect(projected.size() == 1 && hasPoint(projected[0].mesh, tip), U"曲線と車線幅の変化に矢じりが追従する");
		}

		Crossroads priority{ 2, 150, RoadType::LocalRoad };
		auto& node = *priority.roads.getNode(priority.center);
		for (int i = 0; i < 4; ++i)
		{
			auto& arm = *priority.roads.getEdge(priority.edges[i]);
			if (i % 2 == 0) { arm.roadType = RoadType::Arterial; arm.lanes = RoadNetwork::buildDefaultLanes(4, arm.roadType); }
			else { node.getAttachment(arm.id)->control = TrafficControl::Stop; }
			arm.parts.clear();
			RoadNetwork::buildDefaultParts(arm);
		}
		priority.roads.updateNodeCutoffs(priority.center);
		priority.roads.rebuildLaneConnections(priority.center);
		context.expect(RoadPriority::through(priority.roads, node).has_value(), U"幹線を優先する交差点を構成");
		context.expect(RoadMarkingGenerator::collectNode(priority.roads, node.id, true).any([](const auto& marking)
		{
			return marking.kind == RoadMarkingKind::LaneLine;
		}), U"優先交差点では幹線の接続線を残す");
		for (int i = 0; i < 4; ++i)
		{
			const auto& arm = *priority.roads.getEdge(priority.edges[i]);
			const auto approach = RoadMarkingGenerator::approachAt(priority.roads, arm, node.id);
			context.expect(!approach.crosswalk && approach.stopLine.has_value() == (i % 2 == 1), U"脇道だけに停止線を設ける");
		}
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

	runner.add(U"ApproachMarkings.Rendering", [](TestContext& context)
	{
		const FilePath directory = FileSystem::CurrentDirectory();
		struct RestoreDirectory
		{
			FilePath path;
			~RestoreDirectory() { FileSystem::ChangeCurrentDirectory(path); }
		} restore{ directory };
		FileSystem::ChangeCurrentDirectory(directory + U"../../App/");
		RegisterAssets();
		World world;
		world.reserveChunks();
		world.setGenerationParams(42, WORLD_SIZE, WORLD_SIZE);
		world.installChunkDirect({ 0, 0 }, HeightMapResult{ Grid<float>(HEIGHT_CELLS + 1, HEIGHT_CELLS + 1, 0.f), 0, 0 });
		Crossroads scene{ 4, 150 };
		for (int id : scene.edges) { scene.roads.getEdge(id)->edgeState = EdgeState::Open; }
		const Vec3 center = scene.roads.getNode(scene.center)->position;
		world.update(center);
		RoadRenderer renderer;
		context.expect(renderer.loadAssets(), U"交差点の本番アセットを読み込む");
		renderer.setCacheBuildBudget(1000);
		const Size size{ 1600, 1200 };
		const RenderTexture target{ size, TextureFormat::R8G8B8A8_Unorm_SRGB, HasDepth::Yes };
		for (int view = 0; view < 3; ++view)
		{
			const Vec3 focus = center + Vec3{ 0, 0, view == 0 ? 0.0 : -26.0 };
			const Vec3 offset = view == 2 ? Vec3{ 9, 12, -23 } : Vec3{ 0, view == 0 ? 160.0 : 36.0, -.1 };
			const BasicCamera3D camera{ size, 40_deg, focus + offset, focus };
			{
				const ScopedRenderTarget3D renderTarget{ target.clear(ColorF{ .08, .13, .07 }) };
				const ScopedRenderStates3D state{ DepthStencilState::DepthTestWrite };
				Graphics3D::SetCameraTransform(camera);
				Graphics3D::SetSunDirection(Vec3{ 1, 2, -1 }.normalized());
				Graphics3D::SetGlobalAmbientColor(ColorF{ .5 });
				renderer.render(scene.roads, world, ViewFrustum{ camera, 4000 }, camera.getEyePosition());
			}
			Graphics3D::Flush();
			Image image;
			target.readAsImage(image);
			context.expect(image.save(directory + U"Screenshot/intersection_markings_{}.png"_fmt(view)), U"同一交差点の全景・先端・斜視を比較用に保存");
			if (view != 1) { continue; }
			const int id = scene.edges[3];
			const auto& edge = *scene.roads.getEdge(id);
			const auto curve = *scene.roads.getBezier(id);
			const auto stops = scene.markings(id, RoadMarkingKind::StopLine);
			const auto crossings = scene.markings(id, RoadMarkingKind::Crosswalk);
			context.expect(stops.size() == 1 && crossings.size() == 1, U"近景に停止線と横断歩道を配置");
			if (stops.isEmpty() || crossings.isEmpty()) { continue; }
			const auto white = [&](double arc, double lateral)
			{
				const float s = static_cast<float>(arc);
				const auto p = curve.positionAt(s) + tangentToRight(curve.tangentAt(s)) * lateral + Vec3{ 0, kRoadLineLift, 0 };
				const auto screen = camera.worldToScreenPoint(Float3{ p });
				const Point pixel{ static_cast<int>(Round(screen.x)), static_cast<int>(Round(screen.y)) };
				for (int dy = -1; dy <= 1; ++dy)
				{
					for (int dx = -1; dx <= 1; ++dx)
					{
						const auto sample = pixel + Point{ dx, dy };
						if (!image.inBounds(sample)) { continue; }
						const auto color = image[sample];
						if (Min(color.r, Min(color.g, color.b)) > 180) { return true; }
					}
				}
				return false;
			};
			const float stop = stops[0].arcOffset;
			const float boundary = edge.lanes[2].offsetA_R;
			const float crossEnd = crossings[0].arcOffset + crossings[0].length * .5f;
			context.expect(white(stop, boundary * .5) && !white(stop, -boundary * .5), U"停止線は流入側だけに見える");
			context.expect(white(stop + .5, boundary) && !white(stop - .5, boundary), U"破線が停止線に届き、停止線を越えない");
			context.expect(white(crossEnd + .4, -boundary), U"流出側の区切りは横断歩道まで続く");
			int tips = 0;
			for (const auto& arrow : scene.markings(id, RoadMarkingKind::DirectionArrow))
			{
				if (arrow.arcOffset - stop > 10) { continue; }
				if (white(arrow.arcOffset - 1.6, arrow.lateralCenter)) { ++tips; }
				context.expect(!white(arrow.arcOffset - 2.9, arrow.lateralCenter), U"矢じり前方に路面が見える");
			}
			context.expectEqual(tips, 2, U"両流入車線の直進矢じりが見える");
		}
	});
}
