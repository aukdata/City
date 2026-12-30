#pragma once
#include "TestRunner.hpp"
#include "src/gen/StreetProfile.hpp"
#include "src/pedestrian/PedestrianNetwork.hpp"
#include "src/render/CrosswalkStrip.hpp"
#include "src/render/RoadRenderer.hpp"
#include "src/road/ObjParser.hpp"

namespace CrosswalkTests
{
	/// @brief 自動生成の幹線断面を使い、交差点側を A 端・B 端の両方に置く。
	struct Scene
	{
		World world;
		RoadNetwork roads;
		PedestrianNetwork walk;
		int center;
		Array<int> edges;

		Scene()
		{
			const Vec3 origin{500, 7, 500};
			center = roads.addNode(origin);
			for (int i = 0; i < 4; ++i)
			{
				const Vec3 delta{120 * Math::Cos(i * Math::HalfPi), 0, 120 * Math::Sin(i * Math::HalfPi)};
				const int far = roads.addNode(origin + delta);
				const Vec3 a = origin + delta / 3, b = origin + delta * (2.0 / 3);
				edges << (i % 2 ? *roads.addEdge(center, far, a, b, RoadType::Arterial, 4)
					: *roads.addEdge(far, center, b, a, RoadType::Arterial, 4));
				auto& edge = *roads.getEdge(edges.back());
				// B 端側には縁石と側溝の順序が異なる建設ツールの標準断面を残す。
				if (i % 2) { GeneratedStreet::apply(edge, GeneratedStreet::describe(GeneratedStreet::Role::MainArterial)); }
				edge.edgeState = EdgeState::Open;
			}
			roads.updateNodeCutoffs(center);
			roads.rebuildLaneConnections(center);
		}

		void rebuild() { walk.rebuild(world, roads, BuildingAccessIndex{}, TrainNetwork{}); }
	};

	/// @brief 敷設後の三角形を鉛直に照合する。上面がなければ未接地。
	inline Optional<double> top(const Array<MeshData>& meshes, Vec3 p)
	{
		Optional<double> result;
		for (const auto& mesh : meshes)
		{
			for (const auto& face : mesh.indices)
			{
				const Vec3 a{mesh.vertices[face.i0].pos}, b{mesh.vertices[face.i1].pos}, c{mesh.vertices[face.i2].pos};
				const Vec2 ab = (b - a).xz(), ac = (c - a).xz(), ap = (p - a).xz();
				const double area = ab.cross(ac);
				if (Abs(area) < 1e-9) { continue; }
				const double u = ap.cross(ac) / area, v = ab.cross(ap) / area;
				if (u < -.0001 || v < -.0001 || u + v > 1.0001) { continue; }
				const double y = a.y + u * (b.y - a.y) + v * (c.y - a.y);
				if (!result || *result < y) { result = y; }
			}
		}
		return result;
	}

	/// @brief 本番と同じ OBJ と切下げ処理で路肩から歩道まで作る。LOD の切替えも検証する。
	inline Array<MeshData> strips(TestContext& context, const RoadEdge& edge, const CrosswalkSurface::Surface& surface, bool far)
	{
		Array<MeshData> meshes;
		const String root = FileSystem::IsDirectory(U"assets/road_parts/") ? U"assets/road_parts/" : U"../../App/assets/road_parts/";
		for (const auto& part : edge.parts)
		{
			if (!CrosswalkSurface::raised(part) && part.type != RoadPartType::Shoulder) { continue; }
			const TOMLReader toml{root + part.defId + U".toml"};
			RoadPartDef def;
			def.modelUnitWidth = static_cast<float>(toml[U"model_unit_width"].get<double>());
			def.modelUnitLen = static_cast<float>(toml[U"model_unit_len"].get<double>());
			def.heightOffset = static_cast<float>(toml[U"height_offset"].get<double>());
			const auto model = ObjParser::buildModel(ObjParser::parse(root + toml[U"model"].getString()), toml[U"symmetric"].get<bool>());
			const auto& geometry = far && !model.lods.isEmpty() && !model.lods[0].center.isEmpty() ? model.lods[0].center : model.center;
			auto mesh = RoadRenderDetail::crossingStrip(surface, part, def, geometry);
			context.expect(mesh && !mesh->indices.isEmpty(), U"道路部品の三角形を作る " + part.defId);
			if (mesh) { meshes << std::move(*mesh); }
		}
		return meshes;
	}

	/// @brief 通行判定は従来の中心弧長。歩行者の両端は実メッシュの歩道天端と一致する。
	inline void verify(TestContext& context, const Scene& scene, int id)
	{
		const auto& edge = *scene.roads.getEdge(id);
		const auto curve = *scene.roads.getBezier(id);
		const auto marking = RoadMarkingGenerator::approachAt(scene.roads, edge, scene.center).crosswalk;
		const auto profile = CrosswalkSurface::build(scene.roads, edge, curve);
		context.expect(marking && profile.crossings.size() == 1, U"有効な横断口が一つ");
		if (!marking || profile.crossings.size() != 1) { return; }
		const auto& crossing = profile.crossings.front();
		const auto& walk = scene.walk;
		const auto arcs = walk.crossingArcs().find(id);
		context.expect(arcs != walk.crossingArcs().end(), U"横断判定の対象");
		if (arcs == walk.crossingArcs().end()) { return; }
		context.expectNear(arcs->second[edge.nodeA == scene.center ? 0 : 1], marking->arcOffset, .0001, U"譲り位置は標示中心");
		const auto drains = CrosswalkSurface::drainExclusions(scene.roads, edge, curve);
		const float start = Max(0.f, edge.cutoffA - .1f), end = Min(curve.totalLength, curve.totalLength - edge.cutoffB + .1f);
		const auto surface = CrosswalkSurface::sample(profile, edge, curve, scene.world, RoadGeometry::pavementGrid(start, end));
		auto meshes = strips(context, edge, surface, false);
		const auto lod = CrosswalkSurface::sample(profile, edge, curve, scene.world, RoadGeometry::pavementGrid(start, end, .25f));
		const auto farMeshes = strips(context, edge, lod, true);
		Array<MeshData> temporary;
		for (const auto& part : edge.parts)
		{
			if (auto topMesh = RoadRenderDetail::crossingTop(lod, part)) { temporary << std::move(*topMesh); }
		}
		for (int side = 0; side < 2; ++side)
		{
			const auto& landing = crossing.sides[side];
			context.expect(drains.any([&](Vec2 interval){ return interval.x < landing.begin && interval.y > landing.end; }),
				U"排水桝は切下げの範囲外");
			context.expectNear(profile.height(side, landing.center), .02, .0001, U"横断位置の段差 2 cm");
			context.expectNear(profile.height(side, landing.begin), .15, .0001, U"切下げ始点は通常の歩道");
			context.expectNear(profile.height(side, landing.end), .15, .0001, U"切下げ終点は通常の歩道");
			context.expect(landing.high - landing.low >= 1.499f, U"標準の平坦部を確保");
			context.expect(landing.low - landing.begin >= 1.624f && landing.end - landing.high >= 1.624f, U"相対勾配は 8% 以内");
			for (const float arc : {landing.low, landing.center, landing.high, (landing.begin + landing.low) * .5f, (landing.high + landing.end) * .5f})
			{
				const auto foot = surface.sidewalk(side, arc), distant = lod.sidewalk(side, arc);
				context.expectNear(top(meshes, foot).value_or(-100), foot.y, .001, U"近景の歩道と接地");
				context.expectNear(top(farMeshes, distant).value_or(-100), distant.y, .002, U"遠景の切下げを保持");
				context.expectNear(top(temporary, distant).value_or(-100), distant.y, .002, U"一時表示の切下げを保持");
			}
		}
		meshes << RoadGeometry::roadbedSurface(edge, curve, scene.world);
		Array<MeshData> paint;
		for (auto& batch : RoadRenderDetail::crosswalkMeshes(scene.roads, {*marking}, scene.world)) { paint << std::move(batch.mesh); }
		int count = 0, painted = 0;
		for (size_t i = 0; i < walk.links().size(); ++i)
		{
			const auto& link = walk.links()[i];
			if (link.crossingNode != scene.center || link.crossingEdge != id) { continue; }
			++count;
			const int step = static_cast<int>(i) + 1;
			for (int j = 0; j <= 100; ++j)
			{
				const float distance = link.length * (j / 100.f);
				const Vec3 foot = walk.position(step, distance);
				const double clearance = foot.y - top(meshes, foot).value_or(-100);
				if (const auto stripe = top(paint, foot))
				{
					++painted;
					context.expectNear(foot.y, *stripe, .001, U"投影済み白帯での接地");
				}
				context.expect(clearance >= -.002 && clearance <= .022, U"足元と路面の差は白帯描画高さまで " + Format(j, U" ", clearance));
				context.expectNear(foot.distanceFrom(walk.position(-step, link.length - distance)), 0, .0001, U"両方向で同じ接地");
			}
			for (const int sign : {1, -1})
			{
				const int node = sign == 1 ? link.a : link.b;
				const auto foot = walk.position(sign * step, 0);
				context.expectNear(foot.distanceFrom(walk.nodes()[node].position), 0, .0001, U"歩道ノードと横断開始位置が連続");
				context.expectNear(top(meshes, foot).value_or(-100), foot.y, .001, U"歩道上で浮き・沈みなし");
				for (const int index : walk.nodes()[node].links)
				{
					const auto& adjacent = walk.links()[index];
					if (adjacent.roadShape < 0) { continue; }
					const auto p = walk.position((adjacent.a == node ? 1 : -1) * (index + 1), Min(adjacent.length, 2.8f));
					context.expectNear(top(meshes, p).value_or(-100), p.y, .001, U"歩道を歩く位置も切下げに追従");
				}
			}
		}
		context.expect(painted > 20, U"白帯上で接地を計測");
		context.expectEqual(count, 1, U"同じ横断を一つのリンクで接続");
	}

	inline void registerTests(TestRunner& runner)
	{
		runner.add(U"ApproachMarkings.CrosswalkSurface", [](TestContext& context)
		{
			Scene scene;
			scene.world.reserveChunks();
			Grid<float> ground(HEIGHT_CELLS + 1, HEIGHT_CELLS + 1);
			for (int z = 0; z <= HEIGHT_CELLS; ++z)
			{
				for (int x = 0; x <= HEIGHT_CELLS; ++x) { ground[z][x] = 4.f + .32f * x + .48f * z; }
			}
			scene.world.installChunkDirect({0,0}, HeightMapResult{std::move(ground), 4.f, 56.f});
			scene.rebuild();
			for (const int id : {scene.edges[0], scene.edges[1]}) { verify(context, scene, id); }
			const int id = scene.edges[1];
			auto& edge = *scene.roads.getEdge(id);
			edge.ctrlA += Vec3{5, 2.4, 0};
			edge.ctrlB += Vec3{11, 3.2, 0};
			edge.designGrade = true;
			for (auto& part : edge.parts)
			{
				part.offsetB_L *= 1.13f;
				part.offsetB_R *= 1.13f;
			}
			edge.length = scene.roads.getBezier(id)->totalLength;
			scene.roads.updateNodeCutoffs(scene.center);
			scene.roads.rebuildLaneConnections(scene.center);
			const auto original = RoadMarkingGenerator::approachAt(scene.roads, edge, scene.center).crosswalk;
			context.expect(original.has_value(), U"斜交する幹線の横断口");
			if (!original) { return; }
			auto crossing = *original;
			crossing.overrideMode = RoadMarkingOverrideMode::Replace;
			crossing.arcOffset += 8;
			crossing.angleOffset = static_cast<float>(12_deg);
			crossing.lateralCenter = .4f;
			scene.roads.addManualMarking(crossing);
			scene.rebuild();
			verify(context, scene, id);
			const auto curve = *scene.roads.getBezier(id);
			const auto profile = CrosswalkSurface::build(scene.roads, edge, curve);
			if (profile.crossings.isEmpty()) { return; }
			const auto& sides = profile.crossings.front().sides;
			context.expect(sides[0].center < crossing.arcOffset - 1 && sides[1].center > crossing.arcOffset + 1,
				U"手動の斜め横断で乗り口が左右にずれる");
			const int mid = scene.roads.splitEdgeAt(id, curve.totalLength * .5f);
			context.expect(mid >= 0, U"既存道路を実際に分割");
			if (mid < 0) { return; }
			scene.roads.updateNodeCutoffs(scene.center);
			scene.roads.rebuildLaneConnections(scene.center);
			scene.rebuild();
			const int child = scene.roads.manualMarkings().front().edgeId;
			context.expect(scene.roads.getNode(scene.center)->getAttachment(child) != nullptr, U"手動横断口が交差点側の子道路に残る");
			verify(context, scene, child);
		});

		runner.add(U"ApproachMarkings.CrosswalkShortAndBothEnds", [](TestContext& context)
		{
			Scene scene;
			const int id = scene.edges[1];
			const auto& original = *scene.roads.getEdge(id);
			const int far = original.nodeB;
			const Vec3 origin = scene.roads.getNode(far)->position;
			for (const Vec3 delta : {Vec3{120,0,0}, Vec3{-120,0,0}, Vec3{0,0,120}})
			{
				const int outer = scene.roads.addNode(origin + delta);
				const auto arm = scene.roads.addEdge(far, outer, origin + delta / 3, origin + delta * (2.0 / 3), RoadType::Arterial, 4);
				if (arm) { scene.roads.getEdge(*arm)->edgeState = EdgeState::Open; }
			}
			scene.roads.updateNodeCutoffs(far);
			scene.roads.rebuildLaneConnections(far);
			scene.rebuild();
			const auto& edge = *scene.roads.getEdge(id);
			const auto curve = *scene.roads.getBezier(id);
			const auto profile = CrosswalkSurface::build(scene.roads, edge, curve);
			context.expectEqual(profile.crossings.size(), 2, U"幹線の両端を切り下げる");
			for (const int node : {scene.center, far})
			{
				const auto end = RoadMarkingGenerator::approachAt(scene.roads, edge, node).crosswalk;
				context.expect(end.has_value(), U"端ごとの横断位置が残る");
				if (!end) { continue; }
				context.expectNear(scene.walk.crossingArcs().at(id)[node == scene.center ? 0 : 1], end->arcOffset, .0001,
					U"A端とB端の譲り位置を保持");
				context.expect(scene.walk.links().count_if([&](const PedestrianNetwork::Link& link)
				{
					return link.crossingEdge == id && link.crossingNode == node;
				}) == 1, U"左右の歩道を各端で一回ずつつなぐ");
			}

			// 切り口の方が既存歩行リンクの始点より奥に入る長さで分割する。
			const int mid = scene.roads.splitEdgeAt(id, 48.f);
			context.expect(mid >= 0, U"短い子道路を作る");
			if (mid < 0) { return; }
			scene.roads.updateNodeCutoffs(scene.center);
			scene.roads.rebuildLaneConnections(scene.center);
			scene.rebuild();
			int tested = 0;
			for (const auto& arm : scene.roads.getNode(mid)->attachments)
			{
				const auto& child = *scene.roads.getEdge(arm.edgeId);
				if (child.nodeA != scene.center) { continue; }
				const float seam = child.cutoffA - .1f;
				const auto marked = RoadMarkingGenerator::approachAt(scene.roads, child, scene.center).crosswalk;
				context.expect(marked.has_value(), U"分割後も短い道路の手前に横断歩道がある");
				if (!marked) { continue; }
				for (size_t i = 0; i < scene.walk.links().size(); ++i)
				{
					const auto& link = scene.walk.links()[i];
					if (link.roadShape < 0 || link.arcA >= seam || Abs(link.arcB - marked->arcOffset) > .001f) { continue; }
					const float d = seam - link.arcA;
					const int step = static_cast<int>(i) + 1;
					const Vec3 before = scene.walk.position(step, d - .0001f), after = scene.walk.position(step, d + .0001f);
					context.expect(before.distanceFrom(after) < .002, U"切り口をまたいでも高さが飛ばない");
					context.expectNear(after.y, kRoadSurfaceLift + .15, .001, U"切り口で通常の歩道高");
					++tested;
				}
			}
			context.expectEqual(tested, 2, U"短い道路の左右の切り口を測定");
		});

		runner.add(U"ApproachMarkings.CrosswalkAbsentOrManual", [](TestContext& context)
		{
			Scene scene;
			const int id = scene.edges[0];
			auto& edge = *scene.roads.getEdge(id);
			const auto curve = *scene.roads.getBezier(id);
			const auto original = RoadMarkingGenerator::approachAt(scene.roads, edge, scene.center).crosswalk;
			context.expect(original.has_value(), U"手動抑制前の横断口");
			if (!original) { return; }
			scene.rebuild();
			auto change = *original;
			change.overrideMode = RoadMarkingOverrideMode::Suppress;
			scene.roads.addManualMarking(change);
			scene.rebuild();
			context.expect(CrosswalkSurface::build(scene.roads, edge, curve).crossings.isEmpty(), U"抑制した横断歩道を切り下げない");
			context.expect(CrosswalkSurface::drainExclusions(scene.roads, edge, curve).isEmpty(), U"抑制時は排水桝を除外しない");
			const size_t links = scene.walk.links().size();
			change.overrideMode = RoadMarkingOverrideMode::Add;
			change.arcOffset = curve.totalLength * .45f;
			scene.roads.addManualMarking(change);
			change.arcOffset += 7;
			scene.roads.addManualMarking(change);
			scene.rebuild();
			context.expectEqual(scene.walk.links().size(), links, U"手動追加だけで横断リンクを増やさない");
			const auto profile = CrosswalkSurface::build(scene.roads, edge, curve);
			context.expectEqual(profile.crossings.size(), 2, U"追加標示の切下げを両方作る");
			if (profile.crossings.size() == 2)
			{
				const float middle = change.arcOffset - 3.5f;
				context.expect(profile.breaks(0).any([&](float arc){ return Abs(arc - middle) < .001f; }), U"すりつけの重複部で分割");
				context.expectNear(profile.height(0, middle), .02 + (3.5 - change.length * .5) * .05, .0001, U"すりつけの低い側で接続");
			}
			edge.parts.remove_if([](const RoadPart& part){ return part.type == RoadPartType::Sidewalk && part.offsetL() < 0; });
			change.scope = RoadMarkingScope::Node;
			change.nodeId = scene.center;
			change.arcOffset += 14;
			scene.roads.addManualMarking(change);
			const auto one = CrosswalkSurface::build(scene.roads, edge, curve);
			context.expectEqual(one.crossings.size(), 3, U"ノード指定の手動横断口を含む");
			context.expect(!one.sides[0].built && one.sides[1].built, U"片側歩道");
			const auto sample = CrosswalkSurface::sample(one, edge, curve, scene.world, RoadGeometry::pavementGrid(edge, curve.totalLength));
			for (const auto& part : edge.parts)
			{
				if (part.type != RoadPartType::Curb) { continue; }
				const auto topMesh = RoadRenderDetail::crossingTop(sample, part);
				context.expect(topMesh.has_value() == (part.offsetL() > 0), U"歩道のない側の縁石は変更しない");
			}
			scene.rebuild();
			context.expect(!scene.walk.crossingArcs().contains(id), U"片側歩道の幹線に横断経路を追加しない");
			edge.parts.remove_if([](const RoadPart& part){ return part.type == RoadPartType::Sidewalk; });
			context.expect(CrosswalkSurface::build(scene.roads, edge, curve).crossings.isEmpty(), U"歩道がなければ道路の形を維持");
			scene.rebuild();
			context.expect(!scene.walk.crossingArcs().contains(id), U"歩道のない幹線に横断経路を追加しない");
		});
	}
}
