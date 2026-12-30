#include "../src/gen/RoadAlignment.hpp"
#include "src/gen/WaterCrossings.hpp"
#include "src/render/BridgeStructure.hpp"
#include "src/save/RoadBinary.hpp"
#include "TestCases.hpp"
#include "src/render/ShaderAsset.hpp"
#include "TestRunner.hpp"
#include "../src/render/TunnelRenderer.hpp"
#include "../src/render/WorldRenderer.hpp"
#include "../src/road/RoadGeometry.hpp"
#include "../src/render/RoadRenderer.hpp"
#include "../src/render/MountainRoadGeometry.hpp"
#include "../src/render/TreeGeometry.hpp"
#include "../src/render/CityLighting.hpp"
#include "../src/gen/StreetProfile.hpp"
#include "../src/ui/Camera.hpp"

namespace
{
	void installMountain(World& world, float height)
	{
		world.reserveChunks(); world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		for (int z=31;z<=33;++z) for (int x=31;x<=33;++x)
		{
			world.installChunkDirect({x,z},HeightMapResult{Grid<float>(HEIGHT_CELLS+1,HEIGHT_CELLS+1,height),height,height});
		}
	}
	/// @brief 川を渡る連続高架。水域の自動分割と同じく、径間より短い道路を逆向きも混ぜて連結する。
	Array<int> bridgeRoad(RoadNetwork& roads, int count, double step, double height, EdgeState state)
	{
		const Vec3 origin{ 32900, height, 33280 };
		int from = roads.addNode(origin);
		Array<int> ids;
		for (int i = 0; i < count; ++i)
		{
			const int to = roads.addNode(origin + Vec3{ step * (i + 1), 0, 0 });
			const int a = (i % 2) ? to : from, b = (i % 2) ? from : to;
			const Vec3 p = roads.getNode(a)->position, q = roads.getNode(b)->position;
			const int id = *roads.addEdge(a, b, p.lerp(q, 1.0 / 3), p.lerp(q, 2.0 / 3), RoadType::Arterial, 2);
			auto& edge = *roads.getEdge(id);
			edge.useElevation = true;
			edge.edgeState = state;
			ids << id;
			from = to;
		}
		return ids;
	}

	/// @brief 幅員外の骨組み、支間、中央径間の下に普通橋脚・通常桁が残っていないことを実メッシュでも調べる。
	void bridgeSpans(TestContext& context)
	{
		using BridgeLayout::Lift;
		World world;
		installMountain(world, -2);
		constexpr double kDeck = 8;
		for (const int count : { 4, 10, 20 })
		{
			RoadNetwork roads;
			const auto ids = bridgeRoad(roads, count, 40, kDeck, EdgeState::Existing);
			const auto summary = PierLayout::placeAll(roads, world);
			context.expectEqual(summary.longBridges, 1, U"One water crossing across {} edges"_fmt(count));
			context.expectEqual(summary.piers, count == 4 ? 2 : 4, U"Only end bearings and tower foundations remain");
			context.expect(summary.longestSpan > count * 18., U"The main span crosses several edge boundaries");
			const auto index = BridgeLayout::buildIndex(roads);
			// 最初の 40 m と、逆向きの次区間の手前 20 m まで架設する。
			const double progress = 60. / (40 * count);
			for (const int id : ids)
			{
				const auto [a, b] = BridgeLayout::at(index, id).builtRange(0, 40, progress);
				context.expectNear(b - a, id == ids.front() ? 40 : id == ids[1] ? 20 : 0, .01, U"One continuous deck under construction");
				if (id == ids[1]) { context.expectNear(b, 40, .01, U"Assembly of a reversed edge starts at B"); }
			}
			int towers = 0, cables = 0, diagonals = 0, hangers = 0;
			double summit = 0, lowCable = Math::Inf;
			for (const int id : ids)
			{
				const auto& edge = *roads.getEdge(id);
				const auto curve = *roads.getBezier(id);
				const auto& layout = BridgeLayout::at(index, id);
				const auto geometry = BridgeStructure::build(edge, curve, layout, 0, curve.totalLength);
				context.expect(!geometry.steel.indices.isEmpty() && !geometry.deck.indices.isEmpty(), U"Steel and slab reach edge {}"_fmt(id));
				context.expect(geometry.steel.indices.size() <= layout.members.size() * 12, U"Member tessellation stays bounded");
				if (id != ids.front() && id != ids.back())
				{
					context.expect(geometry.girders.indices.isEmpty(), U"No ordinary girders inside the reinforced deck");
				}
				for (const auto& member : layout.members)
				{
					const Vec3 delta = member.to.position - member.from.position;
					const double rise = Abs(delta.y);
					towers += member.lift == Lift::Tower && rise > 10;
					diagonals += member.lift == Lift::Deck && Abs(delta.x) > 1 && rise > 1;
					hangers += member.lift == Lift::Deck && Abs(delta.x) < .01 && rise > 3;
					cables += member.lift == Lift::Cable;
					for (const auto& node : { member.from, member.to })
					{
						const double y = node.position.y - kDeck;
						summit = Max(summit, y);
						if (member.lift == Lift::Cable && Abs(node.position.x - 33300) < 80) { lowCable = Min(lowCable, y); }
						context.expect(InRange(node.arc, -.01, curve.totalLength + .01), U"Member kept in its owning edge");
					}
				}
				const bool clear = geometry.steel.vertices.all([&](const Vertex3D& vertex)
				{
					return vertex.normal.lengthSq() > .98f && (vertex.pos.y < kDeck || vertex.pos.y > kDeck + 5
						|| Abs(vertex.pos.z - 33280) > edge.totalWidth() * .5);
				});
				context.expect(clear, U"No steel enters the roadway clearance");
			}
			context.expectEqual(towers, count == 4 ? 0 : 4, U"Exactly two pairs of tower legs on cable-supported spans");
			if (count == 4) { context.expect(diagonals >= 16 && summit > 7 && cables == 0, U"Through truss with paired diagonals"); }
			if (count == 10) { context.expect(diagonals >= 20 && summit > 35 && cables == 0, U"Fan stays rise to the tower shafts"); }
			if (count == 20) { context.expect(cables > 60 && hangers > 50 && lowCable < summit * .3, U"Sagging main cables with vertical suspenders"); }
		}
	}

	/// @brief 保存や分割で ID と弧長の原点が変わっても、鋼材の総延長と支点の位置を保存する。
	void bridgeReconstruction(TestContext& context)
	{
		World world;
		installMountain(world, 26);
		RoadNetwork roads;
		const int id = bridgeRoad(roads, 1, 800, 46, EdgeState::UnderConstruction).front();
		roads.generatePiersForEdge(id, world);
		const auto measure = [](const RoadNetwork& network)
		{
			double length = 0;
			for (const auto& entry : BridgeLayout::buildIndex(network))
			{
				for (const auto& member : entry.second.members) { length += member.from.position.distanceFrom(member.to.position); }
			}
			return length;
		};
		const auto original = BridgeLayout::buildIndex(roads);
		const auto& layout = BridgeLayout::at(original, id);
		const auto curve = *roads.getBezier(id);
		const auto& edge = *roads.getEdge(id);
		context.expect(!layout.members.isEmpty(), U"New construction uses the same layout as generated roads");
		const auto bare = BridgeStructure::build(edge, curve, layout, 0, 0, 0, false);
		const auto towers = BridgeStructure::build(edge, curve, layout, 0, 0, .5, false);
		const auto rigged = BridgeStructure::build(edge, curve, layout, 0, 0);
		const auto half = BridgeStructure::build(edge, curve, layout, 0, 400);
		const auto complete = BridgeStructure::build(edge, curve, layout, 0, 800);
		context.expect(bare.steel.indices.isEmpty() && !towers.steel.indices.isEmpty() && rigged.steel.indices.size() > towers.steel.indices.size(),
			U"Foundations precede towers, which precede main cables");
		context.expect(half.steel.indices.size() > rigged.steel.indices.size() && half.steel.indices.size() < complete.steel.indices.size()
			&& half.deck.indices.size() * 2 == complete.deck.indices.size() + 4, U"Deck and attached members advance with construction");
		const double length = measure(roads);
		for (const int objectId : layout.piers)
		{
			auto* pier = roads.getObject(objectId);
			pier->scale *= .93f;
			pier->columnLeft -= .12f;
			pier->columnRight -= .12f;
		}
		context.expectNear(measure(roads), length, .05, U"Adjusted foundation dimensions do not select a different system");
		const auto adjusted = BridgeLayout::buildIndex(roads);
		const auto& members = BridgeLayout::at(adjusted, id).members;
		if (!members.isEmpty() && !layout.members.isEmpty())
		{
			context.expectNear(members.front().from.position.z - layout.members.front().from.position.z, .12, .001,
				U"Tower feet actually follow the shifted support columns");
		}
		const FilePath path = U"TestResults/mountain_bridge.bin";
		RoadNetwork loaded;
		const bool restored = RoadBinary::writeGlobal(path, roads) && RoadBinary::readGlobal(path, loaded);
		context.expect(restored, U"Actual global save and load preserve bridge bearings");
		if (!restored) { return; }
		context.expectNear(measure(loaded), length, .05, U"Reconstruction uses saved pier stations and column positions");
		const int joint = loaded.splitEdgeAt(id, 321.f);
		context.expect(joint >= 0, U"Split between the two towers");
		if (joint < 0) { return; }
		context.expectNear(measure(loaded), length, .05, U"Splitting steel across a new joint neither loses nor doubles steel");
		const auto children = loaded.getNode(joint)->edgeIds();
		for (const int child : children) { loaded.getEdge(child)->edgeState = EdgeState::Open; }
		context.expectNear(measure(loaded), length, .05, U"Opening preserves the built structure");
		const auto placed = PierLayout::place(loaded, world, { children.back() });
		context.expectEqual(placed.longBridges, 1, U"Replanning one split child covers the complete bridge");
		context.expectNear(measure(loaded), length, .05, U"Replanning retains global stationing");
	}

	/// @brief 側径間のない門型、短い高架、曲がったランプ、地中区間を誤って架橋しない。
	void bridgeFallback(TestContext& context)
	{
		World world;
		installMountain(world, 26);
		RoadNetwork roads;
		const int low = bridgeRoad(roads, 1, 400, 36, EdgeState::Existing).front();
		const int shortEdge = bridgeRoad(roads, 1, 70, 50, EdgeState::Existing).front();
		const int bend = bridgeRoad(roads, 1, 245, 56, EdgeState::Existing).front();
		roads.getEdge(bend)->ctrlA.z += 120;
		roads.getEdge(bend)->ctrlB.z += 120;
		const int tunnel = bridgeRoad(roads, 1, 350, 18, EdgeState::Existing).front();
		roads.getEdge(tunnel)->tunnel = true;
		const auto summary = PierLayout::placeAll(roads, world);
		context.expectEqual(summary.longBridges, 0, U"Low, short, curved and underground alignments keep ordinary structures");
		context.expect(summary.piers > 0, U"Ordinary viaduct piers are still generated");
		roads.removeObjectsByEdge(low);
		for (const float arc : { 25.f, 102.f, 298.f, 375.f })
		{
			RoadObject pier;
			pier.parentEdgeId = low;
			pier.arcPos = arc;
			pier.columnLeft = -4;
			pier.columnRight = 6;
			roads.addObject(pier);
		}
		const auto index = BridgeLayout::buildIndex(roads);
		for (const int id : { shortEdge, low, bend, tunnel })
		{
			context.expect(BridgeLayout::at(index, id).members.isEmpty(), U"Ordinary portals straddling a road do not create towers");
		}
	}

	/// @brief 水域横断の細分化を本番の処理で行う。主塔の予定位置を横切る道があれば支点をずらす。
	void bridgeSite(TestContext& context)
	{
		World world;
		installMountain(world, -2);
		RoadNetwork river;
		const int crossing = bridgeRoad(river, 1, 800, 2, EdgeState::Existing).front();
		river.getEdge(crossing)->useElevation = false;
		const auto result = WaterCrossings::repair(river,
			[&](double x, double z) { return world.sampleHeight(static_cast<float>(x), static_cast<float>(z)); },
			[&](double x, double z) { return world.waterPlanningHeight(x, z); });
		const auto overWater = PierLayout::placeAll(river, world);
		context.expect(result.elevatedEdges > 10 && overWater.longBridges == 1 && overWater.longestSpan > 400,
			U"Water crossing repair creates one long span over many short edges");
		int steelEdges = 0;
		for (const auto& entry : BridgeLayout::buildIndex(river)) { steelEdges += !entry.second.members.isEmpty(); }
		context.expectEqual(steelEdges, result.elevatedEdges, U"Generated approaches and main span share one alignment");

		World valley;
		installMountain(valley, 26);
		RoadNetwork roads;
		const int elevated = bridgeRoad(roads, 1, 400, 46, EdgeState::Existing).front();
		const Vec3 from{ 32995, 26, 33220 }, to{ 32995, 26, 33340 };
		const int street = *roads.addEdge(roads.addNode(from), roads.addNode(to), from.lerp(to, 1. / 3), from.lerp(to, 2. / 3));
		roads.getEdge(street)->edgeState = EdgeState::Existing;
		const auto overStreet = PierLayout::placeAll(roads, valley);
		context.expect(overStreet.longBridges == 1 && overStreet.onRoad == 0, U"Preserve the span while avoiding the road below");
		const auto half = RoadGeometry::roadbedRangeAt(*roads.getEdge(street), .5f).width() * .5;
		const auto index = BridgeLayout::buildIndex(roads);
		const auto& layout = BridgeLayout::at(index, elevated);
		context.expect(layout.members.any([](const auto& member) { return member.lift == BridgeLayout::Lift::Tower; }),
			U"Off-centre support spacing still reconstructs both towers");
		for (const int id : layout.piers)
		{
			const auto& pier = *roads.getObject(id);
			const auto columns = PierLayout::columnsOf(*roads.getEdge(elevated), *roads.getBezier(elevated), pier);
			for (const auto& column : columns)
			{
				context.expect(Abs(column.position.x - from.x) > half + column.footingHalf, U"Both tower foundations clear the roadbed");
			}
		}
	}

	bool hitsPortal(const MeshData& mesh,Vec3 from,Vec3 direction,double maximumDistance=4)
	{
		for (const auto face : mesh.indices)
		{
			const Vec3 a{mesh.vertices[face.i0].pos},b{mesh.vertices[face.i1].pos},c{mesh.vertices[face.i2].pos};
			const Vec3 first=b-a,second=c-a,cross=direction.cross(second);
			const double determinant=first.dot(cross);
			if (Abs(determinant)<1e-9) { continue; }
			const Vec3 delta=from-a;
			const double u=delta.dot(cross)/determinant,v=direction.dot(delta.cross(first))/determinant;
			const double distance=second.dot(delta.cross(first))/determinant;
			if (u>=0 && v>=0 && u+v<=1 && distance>=0 && distance<=maximumDistance) { return true; }
		}
		return false;
	}

	/// @brief 同じ平面線形の上下道を重ね、門型橋脚の実メッシュと車道・桁下の離隔を調べる。
	void checkPortalClearance(TestContext& context, const World& world, double lower, double gap, bool curved, RoadType type)
	{
		RoadNetwork roads;
		const double ground = world.sampleHeight(400, 400);
		const auto add = [&](double y)
		{
			const Vec3 a{ 400, y, 400 };
			const Vec3 b = curved ? Vec3{ 550, y, 550 } : Vec3{ 600, y, 400 };
			const Vec3 p = curved ? a + Vec3{ 83, 0, 0 } : a.lerp(b, 1. / 3);
			const Vec3 q = curved ? b - Vec3{ 0, 0, 83 } : a.lerp(b, 2. / 3);
			const int id = *roads.addEdge(roads.addNode(a), roads.addNode(b), p, q, type, 2);
			roads.getEdge(id)->edgeState = EdgeState::Existing;
			roads.getEdge(id)->useElevation = y > ground;
			return id;
		};
		const int below = add(ground + lower), above = add(ground + lower + gap);
		const auto summary = PierLayout::placeAll(roads, world);
		const auto& edge = *roads.getEdge(above);
		const auto curve = *roads.getBezier(above);
		const auto& street = *roads.getEdge(below);
		const auto layout = BridgeLayout::buildIndex(roads, &world);
		const auto& structure = BridgeLayout::at(layout, above);
		const auto geometry = BridgeStructure::build(edge, curve, structure, 0, curve.totalLength);
		const double low = ground + lower + kRoadSurfaceLift, high = low + gap;
		constexpr double kRequired = 4.7, kTolerance = .001;
		int checked = 0;
		for (const auto& pier : roads.objects())
		{
			if (pier.id < 0 || pier.parentEdgeId != above || !PierLayout::isPortal(pier)) { continue; }
			++checked;
			const double seat = high - structure.seatDepth(pier.arcPos);
			const auto mesh = BridgeStructure::support(edge, curve, pier, world, structure);
			double soffit = Math::Inf, beamTop = -Math::Inf;
			for (const auto& v : mesh.vertices)
			{
				// 上梁の下面だけが地面より上にある下向き面。基礎・柱の下面を除く。
				if (v.normal.y < -.99f && v.pos.y > low + 1) { soffit = Min<double>(soffit, v.pos.y); }
				beamTop = Max<double>(beamTop, v.pos.y);
			}
			context.expect(soffit - low >= kRequired - kTolerance && beamTop - soffit >= .90 - kTolerance,
				U"Portal {} at {:.2f} m leaves {:.3f} m over lower road {:.1f} m (gap {:.1f} m)"_fmt(pier.id, pier.arcPos, soffit - low, lower, gap));
			context.expect(beamTop <= high - .24 && beamTop >= seat - kTolerance,
				U"The crosshead supports the girders without entering the upper slab");
			if (gap >= 10)
			{
				context.expectNear(beamTop, seat, kTolerance, U"With normal headroom, bearings sit on the full-depth cap");
				context.expectNear(beamTop - soffit, (pier.columnRight - pier.columnLeft) / 9., kTolerance, U"Keep the original beam depth");
			}
			for (const double offset : { -.7, 0., .7 })
			{
				const float arc = static_cast<float>(pier.arcPos + offset);
				const Vec3 p = curve.positionAt(arc), right = tangentToRight(curve.tangentAt(arc));
				const float t = arc / curve.totalLength;
				for (const bool upper : { false, true })
				{
					const auto range = RoadGeometry::roadbedRangeAt(upper ? edge : street, t);
					const double y = upper ? high : low;
					const Vec3 origin = Vec3{ p.x, y, p.z } + right * range.left;
					for (const double height : { .12, 1., 4.5, kRequired - kTolerance })
					{
						context.expect(!hitsPortal(mesh, origin + Vec3{ 0, height, 0 }, right, range.width()),
							U"Neither column nor crosshead cuts across the roadbed");
					}
				}
			}
		}
		context.expect(checked > 0 && summary.onRoad == 0,
			U"Upper road has portal supports clear of traffic (gap {} m, checked {}, total {})"_fmt(gap, checked, summary.portals));
		context.expect(!geometry.girders.indices.isEmpty() && geometry.girders.vertices.all([&](const Vertex3D& v)
			{ return v.pos.y >= low + kRequired - kTolerance; }), U"Girder undersides also leave clearance");
	}

	/// @brief 共有支点を持つ異なる実支間。保存・分割と途中の交差を経ても桁と支承が連続することを実メッシュで確認。
	void bridgeSoffit(TestContext& context)
	{
		World world;
		world.reserveChunks();
		constexpr float kGround = 20;
		world.installChunkDirect({ 0, 0 }, HeightMapResult{ Grid<float>(HEIGHT_CELLS + 1, HEIGHT_CELLS + 1, kGround), kGround, kGround });
		RoadNetwork roads;
		const Vec3 a{ 400, 36, 400 }, b{ 500, 36, 400 };
		const int id = *roads.addEdge(roads.addNode(a), roads.addNode(b), a.lerp(b, 1. / 3), a.lerp(b, 2. / 3), RoadType::Arterial, 2);
		auto& edge = *roads.getEdge(id);
		edge.useElevation = true;
		edge.edgeState = EdgeState::UnderConstruction;
		for (const float arc : { 10.f, 40.f, 90.f })
		{
			RoadObject pier;
			pier.parentEdgeId = id;
			pier.arcPos = arc;
			roads.addObject(pier);
		}
		const auto original = BridgeLayout::buildIndex(roads, &world);
		const auto& layout = BridgeLayout::at(original, id);
		const auto curve = *roads.getBezier(id);
		const auto full = BridgeStructure::build(edge, curve, layout, 0, curve.totalLength);
		const auto half = BridgeStructure::build(edge, curve, layout, 0, 50);
		context.expect(layout.count >= 4 && layout.spans.size() == 4 && !full.girders.indices.isEmpty(),
			U"Wide deck carries multiple girders across four physical spans");
		context.expect(full.girders.indices.size() < 7000 && half.girders.indices.size() < full.girders.indices.size()
			&& half.girders.vertices.all([](const auto& v) { return v.pos.x <= 450.01f; }),
			U"Only erected frames and flanges are drawn, with bounded tessellation");
		context.expect(layout.seatDepth(65) > layout.seatDepth(25) + .8 && layout.seatDepth(25) > 1.8,
			U"Longer spans have a deeper section even on the same road");
		for (const int object : layout.piers)
		{
			const auto& pier = *roads.getObject(object);
			const double seat = a.y + kRoadSurfaceLift - layout.seatDepth(pier.arcPos);
			const auto mesh = BridgeStructure::support(edge, curve, pier, world, layout);
			int pads = 0;
			for (const auto& vertex : full.girders.vertices)
			{
				if (vertex.normal.y > -.99 || Abs(vertex.pos.y - seat) > .001 || Abs(vertex.pos.x - a.x - pier.arcPos) > .5) { continue; }
				++pads;
				context.expect(hitsPortal(mesh, Vec3{ vertex.pos } + Vec3{ 0, .05, 0 }, { 0, -1, 0 }, .06),
					U"Every corner of each bearing lands on the actual crosshead");
			}
			context.expectEqual(pads, layout.count * 4, U"Exactly one pad under each girder");
			context.expect(full.girders.vertices.any([&](const auto& v)
			{
				return v.normal.y < -.9 && Abs(v.pos.x - a.x - pier.arcPos) < .001 && Abs(v.pos.y - seat - BridgeLayout::kPadHeight) < .001;
			}), U"Flange meets bearing top");
		}
		const FilePath file = U"TestResults/ordinary_girders.bin";
		RoadNetwork loaded;
		const bool restored = RoadBinary::writeGlobal(file, roads) && RoadBinary::readGlobal(file, loaded);
		context.expect(restored, U"Ordinary supports survive a real save");
		if (!restored) { return; }
		const auto saved = BridgeLayout::buildIndex(loaded, &world);
		context.expect(BridgeLayout::at(saved, id) == layout, U"Restore reconstructs identical span, depth, bearing and frame data");
		const int joint = loaded.splitEdgeAt(id, 58.f);
		context.expect(joint >= 0, U"Split through the longer span");
		if (joint < 0) { return; }
		const auto children = loaded.getNode(joint)->edgeIds();
		for (const int child : children) { loaded.getEdge(child)->edgeState = EdgeState::Open; }
		const auto split = BridgeLayout::buildIndex(loaded, &world);
		size_t frames = 0;
		for (const int child : children)
		{
			const auto& part = BridgeLayout::at(split, child);
			const auto* road = loaded.getEdge(child);
			const auto path = *loaded.getBezier(child);
			frames += part.frames.size();
			const double seam = road->nodeA == joint ? 0. : path.totalLength;
			context.expectNear(part.seatDepth(seam), layout.seatDepth(58), .002, U"Both sides keep the original depth at the split");
			const auto built = BridgeStructure::build(*road, path, part, 0, path.totalLength);
			context.expect(built.girders.vertices.any([&](const auto& v)
			{
				return Abs(v.pos.x - 458.) < .005 && Abs(v.pos.y - (a.y - 2.82)) < .002;
			}), U"Both meshes reach the same flange at the new node");
		}
		context.expectEqual(frames, layout.frames.size(), U"No false transverse frame or duplicate pad at the split");

		const Vec3 p{ 465, 30, 350 }, q{ 465, 30, 450 };
		const int low = *roads.addEdge(roads.addNode(p), roads.addNode(q), p.lerp(q, 1. / 3), p.lerp(q, 2. / 3), RoadType::LocalRoad, 2);
		roads.getEdge(low)->useElevation = true;
		const auto crossing = BridgeLayout::buildIndex(roads, &world);
		const auto& shallow = BridgeLayout::at(crossing, id);
		const auto above = BridgeStructure::build(*roads.getEdge(id), curve, shallow, 0, curve.totalLength);
		context.expect(above.girders.vertices.all([&](const auto& v)
		{
			return Abs(v.pos.x - p.x) > 5 || v.pos.y >= p.y + kRoadSurfaceLift + PierLayout::kPortalClearance;
		}), U"Six metres between crossing decks leave headroom under the flange and diagonals");
		context.expect(shallow.seatDepth(25) > shallow.seatDepth(65) + .4, U"Only the crossing span is constrained");
		const auto& narrow = BridgeLayout::at(crossing, low);
		context.expect(narrow.count == 2 && narrow.frames.all([](const auto& f) { return f.support; }),
			U"Narrow twin closed sections have no open-web bracing");

		// 下道が平行で、単柱の基礎には掛からず、張り出した梁の端だけが車道に掛かる。
		const Vec3 r{ 385, 30, 407 }, s{ 515, 30, 407 };
		const int side = *roads.addEdge(roads.addNode(r), roads.addNode(s), r.lerp(s, 1. / 3), r.lerp(s, 2. / 3), RoadType::LocalRoad, 2);
		roads.getEdge(side)->useElevation = true;
		const auto parallel = BridgeLayout::buildIndex(roads, &world);
		const auto& constrained = BridgeLayout::at(parallel, id);
		for (const int object : constrained.piers)
		{
			const auto& pier = *roads.getObject(object);
			const auto mesh = BridgeStructure::support(*roads.getEdge(id), curve, pier, world, constrained);
			for (const double dz : { 4.5, 5.5, 6.5, 7.5 })
			{
				const Vec3 from{ a.x + pier.arcPos, r.y + kRoadSurfaceLift, a.z + dz };
				context.expect(!hitsPortal(mesh, from, { 0, 1, 0 }, PierLayout::kPortalClearance - .001),
					U"Flared crosshead above the adjacent lane leaves clearance at {} m"_fmt(dz));
			}
		}
	}

	/// @brief 節点の路面切り口と橋脚位置が異なる直進接続。下から見た床版と端部の支持を検証する。
	void bridgeApproachSupports(TestContext& context)
	{
		World world;
		world.reserveChunks();
		world.installChunkDirect({ 0, 0 }, HeightMapResult{ Grid<float>(HEIGHT_CELLS + 1, HEIGHT_CELLS + 1, 30.f), 30, 30 });
		RoadNetwork roads;
		const auto road = [&](int a, int b)
		{
			const auto p = roads.getNode(a)->position, q = roads.getNode(b)->position;
			const int id = *roads.addEdge(a, b, p.lerp(q, 1. / 3), p.lerp(q, 2. / 3), RoadType::Expressway, 2);
			roads.getEdge(id)->designGrade = true;
			return id;
		};
		const int a = roads.addNode({ 300, 34, 200 }), b = roads.addNode({ 340, 34, 200 });
		const int near = road(a, roads.addNode({ 200, 34, 200 }));
		const int id = road(a, b);
		const int far = road(b, roads.addNode({ 440, 34, 200 }));
		roads.getEdge(id)->useElevation = true;
		for (const int section : { near, id, far })
		{
			auto& edge = *roads.getEdge(section);
			edge.cutoffA = edge.cutoffB = 5;
		}
		const auto curve = *roads.getBezier(id);
		const auto [start, end] = BridgeStructure::limits(roads, *roads.getEdge(id), curve);
		context.expectNear(start, 0., .001, U"Straight approach reaches the near node");
		context.expectNear(end, 40., .001, U"Straight approach reaches past the road cutoff");
		for (const bool hasPier : { false, true })
		{
			if (hasPier)
			{
				RoadObject pier;
				pier.parentEdgeId = id;
				pier.arcPos = 38.6f;
				roads.addObject(pier);
			}
			const auto index = BridgeLayout::buildIndex(roads, &world);
			const auto& layout = BridgeLayout::at(index, id);
			const auto& edge = *roads.getEdge(id);
			auto mesh = BridgeStructure::build(edge, curve, layout, start, end);
			for (const int object : layout.piers)
			{
				BridgeStructure::append(mesh.deck, BridgeStructure::support(edge, curve, *roads.getObject(object), world, layout));
			}
			int missing = 0;
			for (double x = 295.125; x < 345; x += .25)
			{
				for (const double z : { 197., 200., 203. })
				{
					missing += !hitsPortal(mesh.deck, { x, 33., z }, { 0, 1, 0 }, 1.1);
				}
			}
			context.expectEqual(missing, 0, U"Slab underside continues between both ground cut mouths");
			int supported = 0, seats = 0;
			for (const auto& frame : layout.frames)
			{
				if (!frame.support) { continue; }
				++supported;
				seats += frame.abutment;
				const double seat = 34 + kRoadSurfaceLift - layout.seatDepth(frame.arc);
				int corners = 0;
				for (const auto& v : mesh.girders.vertices)
				{
					if (v.normal.y > -.99 || Abs(v.pos.y - seat) > .001 || Abs(v.pos.x - 300 - frame.arc) > .5) { continue; }
					corners += hitsPortal(mesh.deck, Vec3{ v.pos } + Vec3{ 0, .03, 0 }, { 0, -1, 0 }, .05);
				}
				context.expectEqual(corners, layout.count * 4, U"Every end bearing meets an actual seat");
			}
			context.expectEqual(supported, 2, U"Both ends supported exactly once");
			context.expectEqual(seats, hasPier ? 1 : 2, U"Reuse the support inside the road cutoff");
		}
		road(a, roads.addNode({ 300, 34, 110 }));
		roads.getEdge(id)->cutoffA = 5;
		context.expectNear(BridgeStructure::limits(roads, *roads.getEdge(id), curve).first, 5., .001,
			U"Keep the girder out of an actual intersecting road");
	}

	void bridgePortalClearance(TestContext& context)
	{
		World world;
		world.reserveChunks();
		// 海面と同じ高さでは下段の直線路も水域横断の橋になるため、通常の陸上高架を作る。
		constexpr float kGround = 20;
		world.installChunkDirect({ 0, 0 }, HeightMapResult{ Grid<float>(HEIGHT_CELLS + 1, HEIGHT_CELLS + 1, kGround), kGround, kGround });
		checkPortalClearance(context, world, 0, 6, true, RoadType::LocalRoad);
		checkPortalClearance(context, world, 10, 6, true, RoadType::LocalRoad);
		checkPortalClearance(context, world, 10, 6, false, RoadType::LocalRoad);
		checkPortalClearance(context, world, 10, 7, true, RoadType::Arterial);
		checkPortalClearance(context, world, 0, 10, true, RoadType::LocalRoad);
		checkPortalClearance(context, world, 10, 10, true, RoadType::LocalRoad);
	}
}

void registerMountainRoadTests(TestRunner& runner)
{
	runner.add(U"MountainRoad.BridgeSpans", bridgeSpans);
	runner.add(U"MountainRoad.BridgeReconstruction", bridgeReconstruction);
	runner.add(U"MountainRoad.BridgeFallback", bridgeFallback);
	runner.add(U"MountainRoad.BridgeSite", bridgeSite);
	runner.add(U"MountainRoad.BridgePortalClearance", bridgePortalClearance);
	runner.add(U"MountainRoad.BridgeSoffit", bridgeSoffit);
	runner.add(U"MountainRoad.BridgeApproachSupports", bridgeApproachSupports);
	runner.add(U"MountainRoad.CablePassingCameraGpu",[](TestContext& context)
	{
		const FilePath directory=FileSystem::CurrentDirectory();
		const FilePath shaderPath=directory+U"../../App/shaders/hlsl/city_cable.hlsl";
		const VertexShader vertexShader=ShaderAsset::vertex(shaderPath,U"Cable_VS");
		const PixelShader pixelShader=ShaderAsset::pixel(shaderPath,U"Cable_PS");
		context.expect(vertexShader && pixelShader,U"Production cable shaders load");
		const Size size{800,600};
		struct CableView { Float4 viewport; };
		ConstantBuffer<CableView> view;
		view->viewport=Float4{800,600,1.0f/800,1.0f/600};
		const Vec3 origin{33280,70,33280};
		const RenderTexture target{size,TextureFormat::R8G8B8A8_Unorm,HasDepth::Yes};
		TextWriter log{directory+U"TestResults/cable_passing_camera.csv"};
		log.writeln(U"frame,lateral,height,depth,reversed,visiblePixels,impossiblePixels");
		int invalidFrames=0,maximumInvalid=0,visibleFrames=0;
		// Both endpoint orders, slopes and offsets across the eye plane; every
		// physical segment lies strictly above and left of the camera.
		for (int frame=0;frame<480;++frame)
		{
			const Vec3 eye=origin+Vec3{0,1.2,0};
			const BasicCamera3D camera{size,80_deg,eye,eye+Vec3{0,0,10}};
			MeshData data;
			const double lateral=-.5-(frame%4)*2.0;
			const double height=2.0+((frame/4)%4)*2.0;
			const double depth=-2.0+((frame/16)%15)*.2;
			Vec3 from=origin+Vec3{lateral,height,depth};
			Vec3 to=origin+Vec3{-2,5,9};
			if (frame>=240) { std::swap(from,to); }
			const Float3 direction{(to-from).normalized()};
			for (const Vec3 endpoint : {from,to})
			{
				for (const float side : {-1.0f,1.0f})
				{
					data.vertices << Vertex3D{Float3{endpoint},direction,Float2{side,.014f}};
				}
			}
			data.indices << TriangleIndex32{0,1,2} << TriangleIndex32{2,1,3};
			const Mesh cable{data};
			{
				const ScopedRenderTarget3D rt{target.clear(Palette::White)};
				const ScopedRenderStates3D state{BlendState::Default2D,RasterizerState::SolidCullNone,DepthStencilState::DepthTest};
				Graphics3D::SetCameraTransform(camera);Graphics3D::SetVSConstantBuffer(4,view);
				const ScopedCustomShader3D shader{vertexShader,pixelShader};
				cable.draw(ColorF{1});
			}
			Graphics3D::Flush();Image capture;target.readAsImage(capture);
			int visible=0,invalid=0;
			for (int y=0;y<size.y;++y) for (int x=0;x<size.x;++x)
			{
				if (capture[{x,y}].r<250)
				{
					++visible;
					if (x>=size.x/2+4 || y>=size.y/2+4) { ++invalid; }
				}
			}
			visibleFrames+=visible>0;invalidFrames+=invalid>0;
			if (invalid>maximumInvalid || frame==0)
			{
				maximumInvalid=Max(maximumInvalid,invalid);
				capture.save(directory+U"Screenshot/cable_passing_camera_worst.png");
			}
			log.writeln(U"{},{},{},{},{},{},{}"_fmt(frame,lateral,height,depth,frame>=240,visible,invalid));
		}
		context.expect(visibleFrames>30,U"Forward cables remain visible during the drive");
		context.expectEqual(invalidFrames,0,U"Overhead left-side cables cannot produce foreground triangles below or right of the driver");
	});
	runner.add(U"MountainRoad.DesignGradePavementVisibility",[](TestContext& context)
	{
		// 樹木シェーダーは App からの相対パスで読む。出力はテストのフォルダへ残す。
		struct AppDirectory
		{
			FilePath previous = FileSystem::CurrentDirectory();
			AppDirectory() { FileSystem::ChangeCurrentDirectory(previous + U"../../App/"); }
			~AppDirectory() { FileSystem::ChangeCurrentDirectory(previous); }
		} directory;
		World world;installMountain(world,72);
		RoadNetwork roads;
		const Vec3 start{33180,70,33280},end{33380,70,33280};
		const int a=roads.addNode(start),b=roads.addNode(end);
		const int id=*roads.addEdge(a,b,start.lerp(end,1.0/3),start.lerp(end,2.0/3),RoadType::Arterial,2);
		auto& edge=*roads.getEdge(id);edge.edgeState=EdgeState::Open;edge.designGrade=true;edge.useElevation=false;edge.edgeState=EdgeState::Open;
		const Vec3 focus=(start+end)*.5;
		world.update(focus);
		WorldRenderer terrain;terrain.setAsyncTerrain(false);
		const Mesh pavement{RoadGeometry::roadbedSurface(edge,*roads.getBezier(id),world)};
		const Size size{800,300};const BasicCamera3D camera{size,40_deg,focus+Vec3{0,190,-.01},focus};
		const RenderTexture target{size,TextureFormat::R8G8B8A8_Unorm_SRGB,HasDepth::Yes};
		Array<Image> captures;
		for (int pass=0;pass<2;++pass)
		{
			{
				const ScopedRenderTarget3D rt{target.clear(ColorF{.02,.08,.2})};
				const ScopedRenderStates3D state{DepthStencilState::DepthTestWrite};
				Graphics3D::SetCameraTransform(camera);Graphics3D::SetGlobalAmbientColor(ColorF{.7});
				if (pass) { terrain.render(world,roads,camera); }
				pavement.draw(ColorF{.9,.1,.6});
			}
			Graphics3D::Flush();Image image;target.readAsImage(image);
			image.save(directory.previous + U"Screenshot/mountain_road_ground_{}.png"_fmt(pass));captures<<std::move(image);
		}
		int visible=0,checked=0;
		for (int x=-80;x<=80;x+=2) for (const double z : {-2.0,0.0,2.0})
		{
			const auto screen=camera.worldToScreenPoint(Float3{focus+Vec3{static_cast<double>(x),kRoadSurfaceLift,z}});
			const Point pixel{static_cast<int>(Round(screen.x)),static_cast<int>(Round(screen.y))};
			const Color first=captures[0][pixel],second=captures[1][pixel];
			++checked;visible+=Abs(static_cast<int>(first.r)-second.r)+Abs(static_cast<int>(first.g)-second.g)+Abs(static_cast<int>(first.b)-second.b)<8;
		}
		TextWriter{directory.previous + U"TestResults/mountain_ground.txt"}.write(U"visible={}/{}"_fmt(visible,checked));
		context.expect(visible>=checked*.99,U"Terrain must not obscure a ground road using its designed vertical alignment");
	});
	runner.add(U"MountainRoad.CurvedExcavationContinuity",[](TestContext& context)
	{
		World world;installMountain(world,74);
		RoadNetwork roads;TrainNetwork railway;
		const Vec3 a{33180,70,33280},b{33280,72,33380};
		const int start=roads.addNode(a),end=roads.addNode(b);
		const int id=*roads.addEdge(start,end,a+Vec3{55,0,0},b-Vec3{0,0,55},RoadType::Arterial,2);
		roads.getEdge(id)->useElevation=true;roads.getEdge(id)->tunnel=true;
		TunnelRenderer tunnel;tunnel.build(world,roads,railway);
		const auto curve=roads.getBezier(id);int gaps=0,checked=0;
		for (float arc=5;arc<curve->totalLength-5;arc+=.05f)
		{
			for (const double offset : {-3.0,0.0,3.0})
			{
				const Vec3 point=curve->positionAt(arc)+tangentToRight(curve->tangentAt(arc))*offset+Vec3{0,.1,0};
				bool inside=false;
				for (const auto& opening : tunnel.openings)
				{
					if (!opening.bounds.contains(Vec2{point.x,point.z})) { continue; }
					bool contained=true;
					for (const auto& plane : opening.planes) { contained&=plane.normal.dot(point)-plane.offset<.00001; }
					inside|=contained;
				}
				++checked;gaps+=!inside;
			}
		}
		TextWriter{U"TestResults/mountain_excavation.txt"}.write(U"uncutSamples={}/{} openings={}"_fmt(gaps,checked,tunnel.openings.size()));
		context.expectEqual(gaps,0,U"The complete curved carriageway must lie inside continuous excavation volumes");
	});
	runner.add(U"MountainRoad.TranslatedPortalClearance",[](TestContext& context)
	{
		int blocked=0,checked=0;
		for (const double coordinate : {0.0,33280.0,64000.0})
		{
			const Vec3 center{coordinate,70,coordinate},direction=Vec3{.6,.04,.8}.normalized(),right=tangentToRight(direction);
			const Vec3 along=Vec3{direction.x,0,direction.z}.normalized();
			const auto mesh=TunnelGeometry::portal(center,direction,4.2,5.8);
			for (double y=.15;y<5.6;y+=.2) for (double x=-4;x<=4;x+=.2)
			{
				if (y>2.2 && Square(x/4.2)+Square((y-2.2)/3.6)>.93) { continue; }
				++checked;blocked+=hitsPortal(mesh,center+right*x+Vec3{0,y,0}-along*2,along);
			}
		}
		TextWriter{U"TestResults/mountain_portal.txt"}.write(U"blockedPassageRays={}/{}"_fmt(blocked,checked));
		context.expectEqual(blocked,0,U"No residual portal faces may span the passage, including at large world coordinates");
	});

	runner.add(U"MountainRoad.CurvedSurfaceGpu",[](TestContext& context)
	{
		const FilePath directory = FileSystem::CurrentDirectory();
		struct Restore { FilePath path; ~Restore() { FileSystem::ChangeCurrentDirectory(path); } } restore{directory};
		// 単独実行でも共有樹木シェーダーと地形材質を本体のアセットから解決する。
		FileSystem::ChangeCurrentDirectory(directory + U"../../App/"); RegisterAssets();
		for (const bool tunnel : {false,true})
		{
			World world;installMountain(world,74);RoadNetwork roads;TrainNetwork railway;
			const Vec3 a{33180,70,33280},b{33280,72,33380};
			const int start=roads.addNode(a),end=roads.addNode(b);
			const int id=*roads.addEdge(start,end,a+Vec3{55,0,0},b-Vec3{0,0,55},RoadType::Arterial,2);
			auto& edge=*roads.getEdge(id);edge.edgeState=EdgeState::Open;edge.designGrade=true;edge.useElevation=tunnel;edge.tunnel=tunnel;
			const auto curve=roads.getBezier(id);const Vec3 focus=curve->positionAt(curve->totalLength*.5f);
			world.update(focus);WorldRenderer terrain;terrain.setAsyncTerrain(false);
			if (tunnel) { terrain.setTunnelOpenings(TunnelGeometry::build(*curve,world,edge.totalWidth(),false).openings); }
			const Mesh pavement{RoadGeometry::roadbedSurface(edge,*curve,world)};
			const Size size{1000,800};const BasicCamera3D camera{size,50_deg,focus+Vec3{0,170,-.01},focus};
			const RenderTexture target{size,TextureFormat::R8G8B8A8_Unorm_SRGB,HasDepth::Yes};Array<Image> images;
			for (int pass=0;pass<2;++pass)
			{
				{
					const ScopedRenderTarget3D rt{target.clear(ColorF{.02,.08,.2})};
					const ScopedRenderStates3D state{DepthStencilState::DepthTestWrite};
					Graphics3D::SetCameraTransform(camera);Graphics3D::SetGlobalAmbientColor(ColorF{.7});
					if (pass) { terrain.render(world,roads,camera); }
					pavement.draw(ColorF{.9,.1,.6});
				}
				Graphics3D::Flush();Image capture;target.readAsImage(capture);
				capture.save(directory + U"Screenshot/mountain_curve_{}_{}.png"_fmt(tunnel,pass));images<<std::move(capture);
			}
			int matched=0,checked=0;
			for (float arc=6;arc<curve->totalLength-6;arc+=.5f) for (const double offset : {-2.9,0.0,2.9})
			{
				const Vec3 point=curve->positionAt(arc)+tangentToRight(curve->tangentAt(arc))*offset+Vec3{0,kRoadSurfaceLift,0};
				const auto screen=camera.worldToScreenPoint(Float3{point});
				const Point pixel{static_cast<int>(Round(screen.x)),static_cast<int>(Round(screen.y))};
				const auto first=images[0][pixel],second=images[1][pixel];
				++checked;matched+=Abs(static_cast<int>(first.r)-second.r)+Abs(static_cast<int>(first.g)-second.g)+Abs(static_cast<int>(first.b)-second.b)<8;
			}
			TextWriter{directory + U"TestResults/mountain_curve_{}.txt"_fmt(tunnel)}.write(U"visible={}/{}"_fmt(matched,checked));
			context.expect(matched>=checked*.99,U"Curved graded pavement remains visible, including both lane edges and the excavated approach");
		}
	});
	runner.add(U"MountainRoad.ContinuousLiningAndVerge",[](TestContext& context)
	{
		World world;installMountain(world,84);
		CubicBezier curve{{33180,70,33280},{33235,70,33280},{33280,72,33325},{33280,72,33380}};
		const auto geometry=TunnelGeometry::build(curve,world,7,false);
		int holes=0,checked=0;
		for (float arc=1;arc<curve.totalLength-1;arc+=.37f)
		{
			const Vec3 center=curve.positionAt(arc),right=tangentToRight(curve.tangentAt(arc));
			for (const int side : {-1,1})
			{
				for (const double y : {-.2,1.8,4.5})
				{
					++checked;holes+=!hitsPortal(geometry.lining,center+Vec3{0,y,0},right*side,6);
				}
				++checked;holes+=!hitsPortal(geometry.lining,center+right*(side*3.8)+Vec3{0,.3,0},{0,-1,0},.4);
			}
		}
		TextWriter{U"TestResults/mountain_lining.txt"}.write(U"holes={}/{}"_fmt(holes,checked));
		context.expectEqual(holes,0,U"Walls, curved vault joints, invert skirts and paved side verges form continuous surfaces");
	});
	runner.add(U"MountainRoad.IndoorFurnitureGpu",[](TestContext& context)
	{
		const FilePath directory=FileSystem::CurrentDirectory();
		struct Restore { FilePath path;~Restore(){FileSystem::ChangeCurrentDirectory(path);} } restore{directory};
		FileSystem::ChangeCurrentDirectory(directory+U"../../App/");
		for (const bool underground : {false,true})
		{
			World world;installMountain(world,underground ? 84.0f : 70.0f);Array<Image> images;
			for (const bool furnished : {false,true})
			{
				RoadNetwork roads;const Vec3 a{33280,70,33180},b{33280,70,33380};
				const int start=roads.addNode(a),end=roads.addNode(b);
				const int id=*roads.addEdge(start,end,a.lerp(b,1.0/3),a.lerp(b,2.0/3),RoadType::Arterial,2);
				auto& edge=*roads.getEdge(id);edge.edgeState=EdgeState::Open;GeneratedStreet::apply(edge,GeneratedStreet::describe(GeneratedStreet::Role::Mountain));
				edge.useElevation=underground;edge.tunnel=underground;edge.designGrade=true;
				if (!furnished) { edge.parts.remove_if([](const RoadPart& part){return part.placement==RoadPartPlacement::RepeatAlongEdge;}); }
				else
				{
					RoadSignPlacement sign;sign.type=RoadSignType::SpeedLimit;sign.nodeEndId=start;sign.arcOffset=24;sign.lateralOffset=-3.8f;sign.auxValue=40;edge.signs<<sign;
					roads.addRoute(RoadRouteKind::NationalRoute,U"山間道路",{id},123);
					GuideSignPlacement guide;guide.parentEdgeId=id;guide.nodeEndId=start;guide.arcOffset=38;guide.lateralOffset=4.2f;roads.addGuideSign(guide);
				}
				RoadRenderer renderer;context.expect(renderer.loadAssets(),U"Street furniture assets load");
				if (furnished) { renderer.setMunicipalityLookup([](Vec2 point){return point.y<33235 ? U"山里村" : U"杉の町";}); }
				const Size size{800,500};const BasicCamera3D camera{size,60_deg,a+Vec3{.5,2.2,-3},a+Vec3{0,2.2,60}};
				const RenderTexture target{size,TextureFormat::R8G8B8A8_Unorm_SRGB,HasDepth::Yes};
				{
					const ScopedRenderTarget3D rt{target.clear(ColorF{.12,.22,.31})};
					const ScopedRenderStates3D state{DepthStencilState::DepthTestWrite};
					Graphics3D::SetCameraTransform(camera);Graphics3D::SetGlobalAmbientColor(ColorF{.7});
					renderer.render(roads,world,ViewFrustum{camera,24000},camera.getEyePosition());
				}
				Graphics3D::Flush();Image capture;target.readAsImage(capture);
				capture.save(directory+U"Screenshot/mountain_furniture_{}_{}.png"_fmt(underground,furnished));images<<std::move(capture);
			}
			int changed=0;
			for (size_t i=0;i<images[0].num_pixels();++i) { changed+=images[0].data()[i]!=images[1].data()[i]; }
			TextWriter{directory+U"TestResults/mountain_furniture_{}.txt"_fmt(underground)}.write(U"furniturePixels={}"_fmt(changed));
			context.expect(underground ? changed==0 : changed>100,U"Outdoor signs, guide signs, route/country signs, poles and wires disappear only inside the tunnel");
		}
	});
	runner.add(U"MountainRoad.SmoothWaypointJoint",[](TestContext& context)
	{
		World world;world.reserveChunks();world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		Grid<float> heights(HEIGHT_CELLS+1,HEIGHT_CELLS+1,70.0f);
		world.installChunkDirect({32,32},HeightMapResult{heights,70,70});
		// 60度と120度の折れを、前後の道の向きに接する曲線でつなぐ。
		for (const double turn : {60.0,120.0})
		{
			const Vec3 corner{33280,70,33280},enter{1,0,0};
			const Vec3 leave{Cos(Math::ToRadians(turn)),0,Sin(Math::ToRadians(turn))};
			const Vec3 start=corner-enter*200,goal=corner+leave*200;
			const auto joined=RoadAlignment::joinSmoothly(world,start,enter,goal,leave,RoadType::Arterial,20);
			context.expect(joined && !joined->curves.isEmpty(),U"A bent waypoint can be replaced by a curve");
			if (!joined || joined->curves.isEmpty()) { continue; }
			const auto& curves=joined->curves;
			context.expect(curves.front().p0.distanceFrom(start)<.01 && curves.back().p3.distanceFrom(goal)<.01,U"The curve keeps both ends");
			context.expect(curves.front().tangent(0).dot(enter)>.999 && curves.back().tangent(1).dot(leave)>.999,U"The curve follows the roads on both sides");
			for (size_t i=0;i<curves.size();++i)
			{
				context.expect(RoadAlignment::respectsLimits(curves[i],RoadType::Arterial),U"The curve keeps the design radius and grade");
				if (i>0) { context.expect(curves[i-1].tangent(1).dot(curves[i].tangent(0))>.999,U"Pieces of the curve do not bend at their joints"); }
			}
		}
		context.expect(!RoadAlignment::joinSmoothly(world,{33280,70,33280},{1,0,0},{33285,70,33285},{-1,0,0},RoadType::Arterial,20),
			U"A turn tighter than the design radius is rejected");
	});
	runner.add(U"MountainRoad.GuardRailContinuity",[](TestContext& context)
	{
		// 谷側は z=33280 から 33360 までだけ急で、その先は平ら。道は長さ 25m の短い区間に分かれている。
		World world;world.reserveChunks();world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		Grid<float> heights(HEIGHT_CELLS+1,HEIGHT_CELLS+1);
		for (int z=0;z<=HEIGHT_CELLS;++z) for (int x=0;x<=HEIGHT_CELLS;++x)
		{
			const bool steep=z*16>=512 && z*16<=592;
			heights[{x,z}]=static_cast<float>(70+(steep && x*16<512 ? Max(-40.0,(x*16-512)*.9) : 0.0));
		}
		world.installChunkDirect({32,32},HeightMapResult{heights,30,70});
		RoadNetwork roads;Array<int> edges;int previous=roads.addNode({33285,70,33080});
		for (int i=1;i<=20;++i)
		{
			const Vec3 a=roads.getNode(previous)->position,b{33285,70,33080+i*25.0};
			const int next=roads.addNode(b);
			edges << *roads.addEdge(previous,next,a.lerp(b,1.0/3),a.lerp(b,2.0/3),RoadType::Arterial,2);
			auto& edge=*roads.getEdge(edges.back());edge.edgeState=EdgeState::Open;edge.designGrade=true;
			GeneratedStreet::apply(edge,GeneratedStreet::describe(GeneratedStreet::Role::MountainPrefectural));
			previous=next;
		}
		// 柵の横梁が覆う z の範囲を集め、切れ目がないことと前後の延長を確かめる。
		Array<std::pair<double,double>> covered;size_t valleySide=0,hillSide=0;
		for (const int id : edges)
		{
			const auto& edge=*roads.getEdge(id);const auto curve=*roads.getBezier(id);
			const auto rail=MountainRoadGeometry::planGuardRail(roads,world,edge);
			const auto geometry=MountainRoadGeometry::build(edge,curve,world,rail,3,curve.totalLength-3);
			double low=Math::Inf,high=-Math::Inf;
			for (const auto& vertex : geometry.rail.vertices)
			{
				low=Min<double>(low,vertex.pos.z);high=Max<double>(high,vertex.pos.z);
				(vertex.pos.x<33285 ? valleySide : hillSide)++;
			}
			if (low<high) { covered << std::pair{low,high}; }
		}
		context.expect(!covered.isEmpty() && valleySide>0 && hillSide==0,U"Guardrail stands only on the steep side");
		if (covered.isEmpty()) { return; }
		covered.sort();
		bool continuous=true;
		for (size_t i=1;i<covered.size();++i) { continuous&=covered[i].first-covered[i-1].second<.2; }
		context.expect(continuous,U"Guardrail does not break where short road edges join");
		context.expect(covered.front().first<33280-15 && covered.back().second>33360+15,U"Guardrail extends beyond both ends of the steep section");
		context.expect(covered.front().first>33280-60 && covered.back().second<33360+60,U"Guardrail is not placed along the flat ground");
	});
	runner.add(U"MountainRoad.ForestAndHillside",[](TestContext& context)
	{
		World world;world.reserveChunks();world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		Grid<float> heights(HEIGHT_CELLS+1,HEIGHT_CELLS+1);
		for (int z=0;z<=HEIGHT_CELLS;++z) for (int x=0;x<=HEIGHT_CELLS;++x) { heights[{x,z}]=static_cast<float>(70+Clamp((x*16-512)*.6,-35.0,70.0)); }
		world.installChunkDirect({32,32},HeightMapResult{heights,35,140});
		RoadNetwork roads;const Vec3 a{33280,70,33180},b{33280,70,33580};
		const int start=roads.addNode(a),end=roads.addNode(b);
		const int id=*roads.addEdge(start,end,a.lerp(b,1.0/3),a.lerp(b,2.0/3),RoadType::Arterial,2);
		auto& edge=*roads.getEdge(id);edge.edgeState=EdgeState::Open;GeneratedStreet::apply(edge,GeneratedStreet::describe(GeneratedStreet::Role::Mountain));edge.designGrade=true;
		const auto geometry=MountainRoadGeometry::build(edge,*roads.getBezier(id),world,MountainRoadGeometry::planGuardRail(roads,world,edge),4,396);
		context.expect(!geometry.wall.indices.isEmpty() && !geometry.rail.indices.isEmpty() && !geometry.moss.indices.isEmpty() && !geometry.reflectors.indices.isEmpty(),U"Mountain cross section includes a vegetated retaining wall and a valley barrier with reflectors");
		// 山側の切土壁と谷側の盛土壁を区別する。車道幅の内側まで巻き込む小口は路面より下に限る。
		const double surface = RoadGeometry::surfaceY(edge, a, a.y);
		bool uphill = false, valley = false, clear = true;
		for (const auto& vertex : geometry.wall.vertices)
		{
			const auto& p = vertex.pos;
			if (p.x > a.x + 3) { uphill |= p.y > surface; continue; }
			const bool outside = p.x < a.x - 3;
			const bool endFace = Abs(p.z - (a.z + 4)) < .01 || Abs(p.z - (b.z - 4)) < .01;
			valley |= outside && p.y < surface;
			clear &= p.y < surface && (outside || endFace);
		}
		context.expect(uphill && valley, U"Cut and fill walls support opposite shoulders");
		context.expect(clear, U"Only buried end faces may extend under the carriageway");
		for (const auto& vertex : geometry.rail.vertices) { context.expect(vertex.pos.x<33277,U"Guardrail follows the valley side, leaving both lanes clear"); }
		context.expect(edge.lanes[0].lineRight==LineType::SolidYellow && edge.lanes[0].lineLeft==LineType::SolidWhite,U"Mountain road uses a solid yellow centre and white edge lines");
		for (const bool cedar : {false,true})
		{
			const auto tree=TreeGeometry::build(17,cedar,true);const double width=cedar ? 10 : 15,height=cedar ? 25 : 19;
			double lowest=1e9,trunkRadius=0;
			for (const auto& vertex : tree.leaves.vertices) { lowest=Min(lowest,vertex.pos.y*height); }
			// 根張りを幹の太さに含めず、地上 2 m で実際に切った断面を測る。
			for (const auto& triangle : tree.wood.indices)
			{
				const auto section = [&](uint32 i, uint32 j)
				{
					const Vec3 from{ tree.wood.vertices[i].pos }, to{ tree.wood.vertices[j].pos };
					const double y = 2. / height;
					if (Min(from.y, to.y) > y || Max(from.y, to.y) < y || Abs(to.y - from.y) < 1e-8) { return; }
					trunkRadius = Max(trunkRadius, from.lerp(to, (y - from.y) / (to.y - from.y)).xz().length() * width);
				};
				section(triangle.i0, triangle.i1);
				section(triangle.i1, triangle.i2);
				section(triangle.i2, triangle.i0);
			}
			context.expect(lowest > 5.5 && trunkRadius > 0 && trunkRadius < .40,
				U"Forest tree has a clear trunk and lifted crown (cedar={}, radius={:.3f}, lowest={:.3f})"_fmt(cedar, trunkRadius, lowest));
		}
		const FilePath directory=FileSystem::CurrentDirectory();
		struct Restore { FilePath path;~Restore(){FileSystem::ChangeCurrentDirectory(path);} } restore{directory};
		FileSystem::ChangeCurrentDirectory(directory+U"../../App/");RegisterAssets();
		WorldRenderer terrain;terrain.setAsyncTerrain(false);RoadRenderer renderer;context.expect(renderer.loadAssets(),U"Mountain scene assets load");
		CityLighting lighting;context.expect(lighting.initialize(),U"Landscape lighting shader loads");
		terrain.setBuildingShader(lighting.buildingShader());terrain.setTerrainShader(lighting.terrainShader());
		terrain.setLandscapeShaders(lighting.fieldShader(),lighting.paddyShader(),lighting.foliageShader());
		const Size size{1000,720};const BasicCamera3D camera{size,62_deg,a+Vec3{-.8,1.6,9},a+Vec3{-.8,2.0,100}};
		world.update(camera.getEyePosition());
		const RenderTexture target{size,TextureFormat::R8G8B8A8_Unorm_SRGB,HasDepth::Yes};
		const Vec3 sun=Vec3{-1,2,-.4}.normalized();
		lighting.update(camera,a+Vec3{0,0,60},sun,1,1,[](Vec3,double){});
		{
			const ScopedRenderTarget3D rt{target.clear(ColorF{.70,.76,.79})};
			const ScopedRenderStates3D state{DepthStencilState::DepthTestWrite};
			Graphics3D::SetCameraTransform(camera);Graphics3D::SetSunDirection(sun);Graphics3D::SetGlobalAmbientColor(ColorF{.4});lighting.bind();
			const ScopedCustomShader3D shader{lighting.shader()};terrain.render(world,roads,camera);
			renderer.render(roads,world,ViewFrustum{camera,24000},camera.getEyePosition());
		}
		Graphics3D::Flush();Image capture;target.readAsImage(capture);capture.save(directory+U"Screenshot/mountain_forest_reference.png");
		int green=0,dark=0,yellow=0;
		for (const auto pixel : capture) { green+=pixel.g>pixel.r*1.08 && pixel.g>pixel.b*1.1;dark+=pixel.r<100 && pixel.g<100 && pixel.b<100;yellow+=pixel.r>100 && pixel.r>pixel.g*1.1 && pixel.g>pixel.b*1.6; }
		TextWriter{directory+U"TestResults/mountain_forest.txt"}.write(U"greenPixels={} darkPixels={} yellowPixels={} wallTriangles={} railTriangles={}"_fmt(green,dark,yellow,geometry.wall.indices.size(),geometry.rail.indices.size()));
		context.expect(green>10000 && dark>10000 && yellow>100,U"First-person mountain scene includes visible layered vegetation and pavement");
		// Sweep the actual driver camera past several poles with terrain, trees,
		// road furniture and shadow passes all enabled, including a sideways view.
		const Size originalSize=Scene::Size();
		struct RestoreSize { Size size;~RestoreSize(){Scene::Resize(size);} } restoreSize{originalSize};
		Scene::Resize(size);
		GameCamera driverCamera;
		TextWriter driveLog{directory+U"TestResults/mountain_drive.csv"};
		driveLog.writeln(U"frame,z,veryDarkRoadPixels,repeatDifferencePixels");
		int repeatDifferences=0;
		for (int frame=0;frame<32;++frame)
		{
			const Vec3 position=a+Vec3{-1.5,kRoadSurfaceLift,22.0+frame*2.0};
			driverCamera.setDrivingState(position,0,0);
			driverCamera.setDrivingLook({20_deg,0});
			const auto& view=driverCamera.camera3D();
			Image first;
			int darkRoad=0,different=0;
			for (int pass=0;pass<2;++pass)
			{
				world.update(view.getEyePosition());
				lighting.update(view,position,sun,1,terrain.geometryRevision()+renderer.geometryRevision(),[&](Vec3 focus,double radius)
				{
					terrain.renderShadowCasters(focus,radius);renderer.renderShadowCasters(focus,radius);
				});
				{
					const ScopedRenderTarget3D rt{target.clear(ColorF{.70,.76,.79})};
					const ScopedRenderStates3D state{DepthStencilState::DepthTestWrite};
					Graphics3D::SetCameraTransform(view);Graphics3D::SetSunDirection(sun);Graphics3D::SetGlobalAmbientColor(ColorF{.4});
					lighting.bind();
					const ScopedRenderStates3D sampler{ScopedRenderStates3D::SamplerStateInfo{ShaderStage::Pixel,1,SamplerState::ClampNearest}};
					const ScopedCustomShader3D shader{lighting.shader()};
					terrain.render(world,roads,view);renderer.render(roads,world,ViewFrustum{view,24000},view.getEyePosition());
				}
				Graphics3D::Flush();Image image;target.readAsImage(image);
				if (pass==0)
				{
					image.save(directory+U"Screenshot/mountain_drive_{:02}.png"_fmt(frame));
					first=std::move(image);
				}
				else
				{
					for (int row=0;row<size.y;++row) for (int col=0;col<size.x;++col)
					{
						different+=image[{col,row}]!=first[{col,row}];
						const Color pixel=image[{col,row}];
						darkRoad+=row>size.y/2 && col>size.x/4 && col<size.x*3/4 && pixel.r<25 && pixel.g<25 && pixel.b<25;
					}
				}
			}
			repeatDifferences+=different;
			driveLog.writeln(U"{},{},{},{}"_fmt(frame,position.z,darkRoad,different));
		}
		context.expectEqual(repeatDifferences,0,U"The complete mountain scene remains identical when a driving pose is repeated");
	});
}
