#pragma once
#include "TestRunner.hpp"
#include "src/gen/ExpresswayCrossSection.hpp"
#include "src/render/MountainRoadGeometry.hpp"
#include "src/render/TerrainSurfaceGeometry.hpp"
#include "src/road/RoadGeometry.hpp"

/// @brief 路肩と分離帯を横切る切土の継ぎ目を、描画に使う座標とメッシュで調べる。
namespace TerrainRoadbedTests
{
	/// @brief 直線・曲線の上り下りで、高い地面だけを路床まで下げる。
	inline void grade(TestContext& context)
	{
		using namespace TerrainSurfaceGeometry;
		for (const float rise : {-.24f, .24f})
		{
			for (const double bend : {0., .8})
			{
				const Vec2 a{30800, 36800}, b = a + Vec2{6, 0};
				const Vec2 left{0, 12}, right{-bend, 13};
				const Array<Vec2> rim{a, b, b+right, a+left};
				const auto profile = RoadbedGrade::between(a, a, left, b, right, rise);
				const auto next = RoadbedGrade::between(b, b, right, b+Vec2{6,0}, left, rise);
				for (const double t : {.05, .5, .95})
				{
					const Vec2 at = b + right * t;
					context.expectNear(profile.offset(at-a), next.offset(at-b) + rise, 1e-5,
						U"Both sides of the joint agree at the shoulder and median");
				}
				Array<TerrainClipVertex> ground;
				for (const auto& p : rim) { ground << TerrainClipVertex{{p.x, 36., p.y}, {0,0}}; }
				ground[3].pos.y = 19.;
				const auto pieces = subtractConvexPolygonXZ(ground, rim, 30.f, nullptr, &profile);
				context.expect(pieces.size() == 1 && pieces.front().size() == 4, U"Clipping preserves the footprint");
				if (pieces.size() != 1 || pieces.front().size() != 4) { continue; }
				const auto& base = pieces.front();
				context.expectNear(base[1].pos.y - base[0].pos.y, rise, 1e-5, U"The cut follows the design grade");
				context.expectNear(base[2].pos.y, base[1].pos.y, 1e-5, U"No step across the end section");
				context.expectNear(base[3].pos.y, 19., 1e-5, U"A lower road or valley keeps its height");
			}
		}
	}

	/// @brief 実際の分割処理で生成した地上の二辺が、両側で同じ擁壁端を持つことを確かめる。
	inline void joints(TestContext& context)
	{
		World world;
		world.reserveChunks();
		world.installChunkDirect({0,0}, HeightMapResult{Grid<float>(HEIGHT_CELLS+1, HEIGHT_CELLS+1, 36.f), 36, 36});
		for (const bool expressway : {false, true})
		{
			for (const double bend : {0., 8.})
			{
				for (const double slope : {-.04, .04})
				{
					RoadNetwork roads;
					const Vec3 a{300, 25, 400}, b{420, 25 + slope * 120, 400}, shift{0, 0, bend};
					const int first = roads.addNode(a), last = roads.addNode(b);
					const auto id = roads.addEdge(first, last, a.lerp(b, 1./3) + shift, a.lerp(b, 2./3) + shift);
					if (!id) { context.expect(false, U"Road created"); continue; }
					auto& parent = *roads.getEdge(*id);
					parent.designGrade = true;
					parent.edgeState = EdgeState::Existing;
					if (expressway) { ExpresswayCrossSection::applyCarriageway(parent, {.cutting=true}); }
					const int split = roads.splitEdgeAt(*id, roads.getBezier(*id)->totalLength * .5f);
					const auto* node = roads.getNode(split);
					if (!node || node->attachments.size() != 2) { context.expect(false, U"Road split"); continue; }
					for (const auto& link : node->attachments)
					{
						const auto& road = *roads.getEdge(link.edgeId);
						const auto path = *roads.getBezier(road.id);
						const auto plan = MountainRoadGeometry::planGuardRail(roads, world, road);
						const bool start = road.nodeA == split;
						const auto& joint = start ? plan.wallStart : plan.wallEnd;
						context.expect(joint.has_value(), U"Retaining wall reaches a split even with an integral barrier");
						context.expect((plan.count == 0) == expressway, U"Only ordinary roads plan a separate guardrail");
						if (!joint) { continue; }
						const auto geometry = MountainRoadGeometry::build(road, path, world, plan, 4.9f, path.totalLength - 4.9f);
						const auto range = RoadGeometry::structuralRangeAt(road, start ? 0.f : 1.f);
						for (const double offset : {range.left, range.right})
						{
							const Vec3 shoulder = node->position + joint->right * offset;
							context.expect(geometry.wall.vertices.any([&](const Vertex3D& vertex)
							{
								const Vec3 v{vertex.pos};
								return v.xz().distanceFrom(shoulder.xz()) < .15 && Abs(v.y - shoulder.y) < .2;
							}), U"Wall mesh reaches the shoulder on both sides of the joint");
						}
					}
					auto& next = *roads.getEdge(node->attachments.back().edgeId);
					const auto& ground = *roads.getEdge(node->attachments.front().edgeId);
					next.useElevation = true;
					for (bool tunnel : {false, true})
					{
						next.tunnel = tunnel;
						const auto plan = MountainRoadGeometry::planGuardRail(roads, world, ground);
						context.expect(!plan.wallStart && !plan.wallEnd, U"No untreated slope across a bridge or tunnel mouth");
					}
					next.useElevation = next.tunnel = false;
					const Vec3 side = node->position + Vec3{0,0,60}, at = node->position;
					const int branch = roads.addNode(side);
					const auto third = roads.addEdge(split, branch, at.lerp(side, 1./3), at.lerp(side, 2./3));
					if (!third) { context.expect(false, U"Third arm created"); continue; }
					const auto& arm = *roads.getEdge(roads.getNode(split)->attachments.front().edgeId);
					const auto plan = MountainRoadGeometry::planGuardRail(roads, world, arm);
					context.expect(!plan.wallStart && !plan.wallEnd, U"At-grade crossing remains open");
				}
			}
		}
	}

	/// @brief 取付道路を路床まで盛り、法尻を動かさず、その後に横切る下道を切れることを調べる。
	inline void approach(TestContext& context)
	{
		using namespace TerrainSurfaceGeometry;
		for (const double slope : {-.04, .04})
		{
			const ApproachSeat seat{{300,400}, {1,0}, -5, 4, 5, 30, slope};
			Array<Array<TerrainClipVertex>> pieces{{
				{{290,22,390}, {0,0}}, {{310,22,390}, {1,0}}, {{310,22,410}, {1,1}}, {{290,22,410}, {0,1}}}};
			fitApproachSeat(seat, pieces);
			int corners = 0;
			const Array<Vec2> lower{{302,390}, {304,390}, {304,410}, {302,410}};
			const auto profile = RoadbedGrade::between(lower[0], lower[0], {1,0}, lower[3], {1,0}, .2f);
			size_t crossings = 0;
			for (const auto& piece : pieces)
			{
				for (const auto& vertex : piece)
				{
					const Vec2 p = vertex.pos.xz() - seat.center;
					const bool land = p.x >= 0 && p.x <= seat.length && p.y >= seat.left && p.y <= seat.right;
					context.expectNear(vertex.pos.y, land ? seat.height + slope * p.x : 22., 1e-5,
						U"The shoulder meets the pavement and the foot keeps the valley height");
					if (land) { ++corners; }
				}
				for (const auto& cut : subtractConvexPolygonXZ(piece, lower, 23.f, nullptr, &profile))
				{
					if (!cut.all([](const TerrainClipVertex& v) { return v.pos.x >= 302 && v.pos.x <= 304; })) { continue; }
					++crossings;
					context.expect(cut.all([](const TerrainClipVertex& v) { return v.pos.y < 23.2; }),
						U"The lower road stays clear after raising the approach");
				}
			}
			context.expect(corners >= 4 && crossings > 0, U"Both shoulders and the crossing have terrain");
		}
	}

	/// @brief 高架に交差する切土の法枠・擁壁が上の車道へ突き出さないことを確認する。
	inline void overpass(TestContext& context)
	{
		World world;
		world.reserveChunks();
		world.installChunkDirect({0,0}, HeightMapResult{Grid<float>(HEIGHT_CELLS+1, HEIGHT_CELLS+1, 38.f), 38, 38});
		RoadNetwork roads;
		const Vec3 a{300,30,400}, b{400,30,400};
		const int id = *roads.addEdge(roads.addNode(a), roads.addNode(b), a.lerp(b, 1./3), a.lerp(b, 2./3));
		auto& edge = *roads.getEdge(id);
		edge.designGrade = true;
		ExpresswayCrossSection::applyCarriageway(edge, {.cutting=true});
		auto plan = MountainRoadGeometry::planGuardRail(roads, world, edge);
		plan.decks << MountainRoadGeometry::GuardRail::Deck{{350,37,380}, {350,37,420}, 6.};
		const auto mesh = MountainRoadGeometry::build(edge, *roads.getBezier(id), world, plan, 0, 100);
		context.expect(mesh.wall.vertices.any([](const auto& v) { return v.pos.x < 330 && v.pos.y > 37; }),
			U"The open cut still reaches the original ground outside the bridge");
		for (const auto* part : { &mesh.wall, &mesh.shotcrete, &mesh.frame })
		{
			context.expect(part->vertices.all([](const auto& v) { return Abs(v.pos.x - 350) > 6 || v.pos.y < 37; }),
				U"Neither wall nor concrete lattice may enter the upper roadway");
		}
	}

	/// @brief 隅切りの外に露出した浅い切土端で、残る地面と路床に同じ断面を使う。
	inline void verge(TestContext& context)
	{
		using namespace TerrainSurfaceGeometry;
		const Array<Vec2> rim{{0,0}, {6,0}, {6,10}, {0,10}};
		for (const float rise : {-.24f, 0.f, .24f})
		{
			auto grade = RoadbedGrade::between(rim[0], rim[0], {0,10}, rim[1], {0,10}, rise);
			grade.blendFrom = true;
			const double height = 30. + Max(0.f, -rise);
			const Array<TerrainClipVertex> ground{
				{{-1,height+.12,2}, {0,0}}, {{1,height+.12,2}, {1,0}}, {{0,height+.12,8}, {0,1}}};
			const auto cut = subtractConvexPolygonXZ(ground, rim, 30.f, nullptr, &grade);
			context.expect(cut.size() == 2, U"The verge crosses the open end of the road");
			for (const auto& part : cut)
			{
				for (const auto& vertex : part)
				{
					if (Abs(vertex.pos.x) > 1e-5) { continue; }
					context.expectNear(vertex.pos.y, height-.001, .0001, U"The verge shares the end height of the cut");
				}
			}
		}
	}

	/// @brief 路床の断面と擁壁の接続を常設テストに追加する。
	inline void registerTests(TestRunner& runner)
	{
		runner.add(U"Terrain.RoadbedGrade", grade);
		runner.add(U"Terrain.CutVerge", verge);
		runner.add(U"Terrain.RetainingWallJoints", joints);
		runner.add(U"Terrain.BridgeApproachRoadbed", approach);
		runner.add(U"Terrain.OverpassSlope", overpass);
	}
}
