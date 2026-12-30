#pragma once
#include "TestRunner.hpp"
#include "src/gen/ExpresswayCrossSection.hpp"
#include "src/gen/StreetProfile.hpp"
#include "src/render/RoadRenderer.hpp"
#include "src/road/JunctionGuidance.hpp"
#include "src/world/World.hpp"

/// @brief 写真と同じ種類の交差点を、通常の道路網と車線接続から組み立てる。
namespace GuidanceCases
{
	struct Scene
	{
		RoadNetwork roads;
		int center;
		Array<int> edges;

		/// @brief 横道の交差角、各枝の総車線数と中央帯幅を指定する。奇数車線は流入側に 1 本多く置く。
		Scene(double degrees, std::array<int,4> counts, std::array<float,4> medians = {}, bool local = false)
		{
			const Vec3 origin{ 500, 0, 500 };
			center = roads.addNode(origin);
			constexpr double kLength = 150;
			for (int i = 0; i < 4; ++i)
			{
				const int count = counts[i];
				if (count == 0) { continue; }
				const double angle = (i % 2 ? Math::ToRadians(degrees) : 0.) + (i >= 2 ? Math::Pi : 0.);
				const Vec3 d{ Math::Cos(angle), 0, Math::Sin(angle) };
				const int far = roads.addNode(origin + d * kLength);
				const Vec3 nearControl = origin + d * (kLength / 3), farControl = origin + d * (kLength * 2 / 3);
				const bool starts = (i % 2 && count % 2 == 0) || (local && i >= 2);
				const auto type = local ? RoadType::LocalRoad : RoadType::Arterial;
				const int id = starts ? *roads.addEdge(center, far, nearControl, farControl, type, count, false)
					: *roads.addEdge(far, center, farControl, nearControl, type, count, false);
				edges << id;
				auto& edge = *roads.getEdge(id);
				edge.edgeState = EdgeState::Open;
				if (local)
				{
					auto profile = GeneratedStreet::describe(count == 1 ? GeneratedStreet::Role::OneWay : GeneratedStreet::Role::Local);
					// 既定の一方通行と、外側線なしの生活道路を混在させる。
					GeneratedStreet::apply(edge, profile);
					continue;
				}
				const int split = (count + 1) / 2;
				if (count % 2) { edge.lanes[split-1].type = LaneType::TurnRight; }
				const float half = medians[i] * .5f;
				if (half <= 0) { continue; }
				const float seam = edge.lanes[split].offsetA_L;
				for (auto& lane : edge.lanes)
				{
					const float shift = lane.dir == LaneDir::Forward ? -half : half;
					lane.offsetA_L += shift;
					lane.offsetB_L += shift;
					lane.offsetA_R += shift;
					lane.offsetB_R += shift;
				}
				edge.lanes[split-1].lineRight = edge.lanes[split].lineLeft = LineType::SolidWhite;
				Optional<RoadPart> otherBed;
				for (auto& part : edge.parts)
				{
					part.offsetA_L = part.offsetB_L = part.offsetA_L + (part.offsetA_L < seam ? -half : half);
					part.offsetA_R = part.offsetB_R = part.offsetA_R + (part.offsetA_R < seam ? -half : half);
					if (part.type == RoadPartType::Roadbed)
					{
						otherBed = part;
						otherBed->offsetA_L = otherBed->offsetB_L = seam + half;
						part.offsetA_R = part.offsetB_R = seam - half;
					}
				}
				if (otherBed) { edge.parts << *otherBed; }
				RoadPart median;
				median.type = RoadPartType::Median;
				median.build = BuildState::Built;
				median.offsetA_L = median.offsetB_L = seam - half;
				median.offsetA_R = median.offsetB_R = seam + half;
				edge.parts << median;
			}
			roads.updateNodeCutoffs(center);
			roads.rebuildLaneConnections(center);
		}

		/// @brief 進入路を曲げ、隣接する二車線の共有境界を一端だけずらす。
		void taper()
		{
			auto& edge = *roads.getEdge(edges[0]);
			edge.ctrlB.z += 11;
			edge.ctrlA.z -= 6;
			edge.lanes[0].offsetB_R += .5f;
			edge.lanes[1].offsetB_L += .5f;
			roads.updateNodeCutoffs(center);
			roads.rebuildLaneConnections(center);
		}

		/// @brief 中央分離帯が全幅の一部を占める実際のバイパス断面を使う。
		void bypass()
		{
			for (const int id : edges)
			{
				ExpresswayCrossSection::applyBypass(*roads.getEdge(id), ExpresswayCrossSection::BypassVariant::OneOne);
			}
			roads.updateNodeCutoffs(center);
			roads.rebuildLaneConnections(center);
		}

		[[nodiscard]] const RoadNode& node() const { return *roads.getNode(center); }
		[[nodiscard]] JunctionGuidance::Plan plan() const
		{
			return JunctionGuidance::build(roads, node(), JunctionGeometry::build(roads, center));
		}
	};

	/// @brief 独立に 0.05 m 以下の間隔で全走行曲線と導流帯の塗り残しを含む輪郭を照合する。
	inline double minimumClearance(const Scene& scene, const JunctionGuidance::Plan& plan)
	{
		double closest = Math::Inf;
		for (const auto& island : plan.islands)
		{
			for (const auto& move : scene.node().laneConnections)
			{
				constexpr float kStep = .05f;
				const int count = Max(1, static_cast<int>(Ceil(move.path.totalLength / kStep)));
				for (int i = 0; i <= count; ++i)
				{
					const float arc = move.path.totalLength * i / count;
					const Vec2 p = move.path.positionAt(arc).xz();
					if (p.distanceFromSq(island.base) > Square(21.)) { continue; }
					const Vec2 forward = move.path.tangentAt(arc).xz().normalized();
					const Vec2 side = Vec2{ -forward.y, forward.x } * 1.25;
					const Vec2 front = p + forward * 6., rear = p - forward * 6.;
					const Quad body{ front-side, front+side, rear+side, rear-side };
					bool inside = true;
					for (size_t j = 0; j < island.rim.size(); ++j)
					{
						const Line edge{ island.rim[j], island.rim[(j+1)%island.rim.size()] };
						if (edge.lengthSq() <= 1e-12) { continue; }
						if (body.intersects(edge) || body.intersects(edge.begin)) { return 0; }
						closest = Min(closest, edge.closest(p).distanceFrom(p));
						inside &= (edge.end - edge.begin).cross(p - edge.begin) >= 0;
					}
					if (inside) { return 0; }
				}
			}
		}
		return closest;
	}

	/// @brief 実際に描く三角形の平面投影。未参照の頂点は検査から外す。
	inline Array<Triangle> projection(const MeshData& mesh)
	{
		Array<Triangle> triangles;
		const auto point = [&](uint32 index) { return Vec3{ mesh.vertices[index].pos }.xz(); };
		for (const auto& face : mesh.indices)
		{
			triangles << Triangle{ point(face.i0), point(face.i1), point(face.i2) };
		}
		return triangles;
	}

	/// @brief 別々の描画バッチで重なりがないか調べる。
	inline bool separate(const Array<Triangle>& a, const Array<Triangle>& b)
	{
		return !a.any([&](const Triangle& first)
		{
			return b.any([&](const Triangle& second) { return first.intersects(second); });
		});
	}

	/// @brief 実際の横断歩道・停止線の描画用三角形との干渉、塗装面積、表向きと高さを検証する。
	inline void checkProjection(TestContext& context, const Scene& scene, const JunctionGuidance::Plan& plan)
	{
		const World world;
		const auto paint = JunctionGuidance::meshes(scene.roads, scene.node(), world);
		const auto markings = RoadMarkingGenerator::collectNode(scene.roads, scene.center, true);
		auto stops = RoadRenderDetail::stopLineMeshes(scene.roads, markings.filter([](const auto& line)
		{
			return line.kind == RoadMarkingKind::StopLine;
		}), world);
		Array<Triangle> protectedPaint;
		for (const auto id : scene.edges)
		{
			const auto& edge = *scene.roads.getEdge(id);
			const auto lanes = RoadMarkingGenerator::collectEdge(scene.roads, edge);
			for (const auto& batch : RoadRenderDetail::crosswalkMeshes(scene.roads, lanes, world))
			{
				protectedPaint.append(projection(batch.mesh));
			}
		}
		for (const auto& batch : stops) { protectedPaint.append(projection(batch.mesh)); }
		Array<Triangle> previous;
		for (const auto* mesh : { &paint.outlines, &paint.dashes, &paint.waits, &paint.islands, &paint.diamond, &paint.arrows })
		{
			const auto triangles = projection(*mesh);
			context.expect(separate(triangles, protectedPaint), U"交差点の白線は横断歩道と停止線の実メッシュに重ならない");
			context.expect(separate(triangles, previous), U"待機線、指導線、外側線、導流帯は互いに独立");
			context.expect(triangles.all([](const Triangle& t)
			{
				return (t.p1 - t.p0).cross(t.p2 - t.p0) < 0;
			}), U"投影後の描画面は上向き");
			context.expect(mesh->vertices.all([](const Vertex3D& v)
			{
				return Abs(v.pos.y - kRoadLineLift) < .001;
			}), U"平地で舗装面上の既定の高さ");
			previous.append(triangles);
		}
		context.expect(plan.center.has_value() == !paint.diamond.indices.isEmpty()
			&& plan.center.has_value() == !paint.arrows.indices.isEmpty(), U"中央の斜線入りひし形と誘導矢印がともに投影される");
		context.expect(!previous.isEmpty(), U"投影後に標示が残る");
		const auto checkArea = [&](const MeshData& mesh, const Array<Line>& lines, double width)
		{
			double area = 0, expected = 0;
			for (const auto& triangle : projection(mesh)) { area += triangle.area(); }
			for (const auto& line : lines) { expected += line.length() * width; }
			context.expectNear(area, expected, .01 + expected * .005, U"切り抜きで線が欠けていない");
		};
		checkArea(paint.waits, plan.waits, .32);
		checkArea(paint.dashes, plan.dashes, .16);
		if (!plan.islands.isEmpty())
		{
			context.expect(!paint.islands.indices.isEmpty() && minimumClearance(scene, plan) >= 1.30, U"全経路で車体 12 × 2.5 m が輪郭に触れず中心から 1.3 m 以上離れる");
			context.expect(paint.islands.vertices.all([&](const Vertex3D& v)
			{
				return plan.islands.any([&](const JunctionGuidance::Island& island)
				{
					for (size_t i = 0; i < island.rim.size(); ++i)
					{
						const auto a = island.rim[i], b = island.rim[(i+1)%island.rim.size()];
						if ((b - a).cross(Vec3{ v.pos }.xz() - a) < -.001 * (b - a).length()) { return false; }
					}
					return true;
				});
			}), U"斜線と山形の全頂点は閉じた輪郭の内側");
		}
	}

	/// @brief 右折と直進が同時に青になる二方向について、別々の時刻でも12 m車の通過域が分かれるかを調べる。
	inline void checkVehicles(TestContext& context, const Scene& scene, const JunctionGuidance::Plan& plan)
	{
		const auto& node = scene.node();
		const Vec2 center = node.position.xz();
		context.expect(plan.center.has_value(), U"広い四差路の中央に標示111を採用");
		if (!plan.center) { return; }
		const auto& sign = *plan.center;
		const Quad diamond{ center + sign.a, center - sign.b, center - sign.a, center + sign.b };
		const auto extent = [](const CubicBezier& curve, float arc, Vec2 normal)
		{
			const Vec2 d = curve.tangentAt(arc).xz().normalized();
			return 6 * Abs(d.dot(normal)) + 1.25 * Abs(d.cross(normal));
		};
		for (const auto& link : node.laneConnections)
		{
			const auto& path = link.path;
			const Vec2 start = path.tangentAt(0).xz(), end = path.tangentAt(path.totalLength).xz();
			const bool right = start.cross(end) < -.707;
			const Vec2 axis = (end - start).normalized();
			const Vec2 sideAxis = Vec2{ axis.y, -axis.x };
			constexpr int kAngles = 19;
			std::array<bool, kAngles> separateAxes{};
			bool safe = true;
			for (float s = 0; s <= path.totalLength; s += .1f)
			{
				const Vec2 p = path.positionAt(s).xz(), d = path.tangentAt(s).xz().normalized();
				const Vec2 side = Vec2{ -d.y, d.x } * 1.25;
				const Quad body{ p + d*6 - side, p + d*6 + side, p - d*6 + side, p - d*6 - side };
				if (body.intersects(diamond)) { safe = false; break; }
				if (right)
				{
					for (int i = 0; i < kAngles; ++i)
					{
						if (separateAxes[i]) { continue; }
						const Vec2 candidate = (axis + sideAxis * ((i - kAngles / 2) * .08)).normalized();
						if ((p - center).dot(candidate) < extent(path, s, candidate)) { separateAxes[i] = true; }
					}
				}
			}
			if (right && std::all_of(separateAxes.begin(), separateAxes.end(), [](bool hit) { return hit; })) { safe = false; }
			context.expect(safe, U"大型車が中央ひし形に入らず、対向右折とは中心の両側を通る");
			if (!right) { continue; }
			context.expect(path.minimumHorizontalRadius() >= 7. && Abs((path.positionAt(10) - path.p0).xz().cross(start)) < 1.5,
				U"切り口から10 mは車線に沿い、急な折返しを作らない");
			const auto wait = RightTurn::waiting(node, link);
			if (link.fromEdgeId == scene.edges[0] || link.fromEdgeId == scene.edges[2])
			{
				context.expect(wait && wait->connectionId == link.id, U"対向直進との余白がある主道路の接続で待機目安を共有");
			}
			if (!wait) { continue; }
			const float at = wait->frontArc - 6.f;
			const Vec2 p = path.positionAt(at).xz();
			if (scene.roads.getEdge(link.fromEdgeId)->lanes[link.fromLaneIndex].type == LaneType::TurnRight)
			{
				const Vec2 target = path.positionAt(wait->frontArc).xz();
				context.expect(target.distanceFrom(center) < 8 && plan.waits.any([&](const Line& bar)
				{
					return target.distanceFrom(bar.closest(target)) < .25;
				}), U"出口が分かれても車両前端と横線は中心寄りで一致する");
			}
			for (const auto& opposite : node.laneConnections)
			{
				if (opposite.toEdgeId != link.fromEdgeId || opposite.path.tangentAt(0).xz().dot(start) > -.92) { continue; }
				const Vec2 normal{ start.y, -start.x };
				const double front = p.dot(normal) + extent(path, at, normal);
				bool clear = true;
				for (float s = 0; s < opposite.path.totalLength; s += .1f)
				{
					const double nearSide = opposite.path.positionAt(s).xz().dot(normal) - extent(opposite.path, s, normal);
					if (front >= nearSide) { clear = false; break; }
				}
				context.expect(clear, U"待機する大型車が対向直進の大型車に触れない");
			}
		}
	}

	inline void rightTurn(TestContext& context)
	{
		Scene scene{ 78, { 5,4,5,4 }, { 2.4f,0,2.4f,0 } };
		const auto plan = scene.plan();
		checkVehicles(context, scene, plan);
		const auto original = scene.node().laneConnections;
		scene.roads.updateLaneConnectionPaths(scene.center);
		for (size_t i = 0; i < original.size(); ++i)
		{
			const auto& updated = scene.node().laneConnections[i];
			context.expect(updated.id == original[i].id && updated.path.p1 == original[i].path.p1
				&& updated.path.p2 == original[i].path.p2 && updated.path.totalLength == original[i].path.totalLength,
				U"切り口更新と新規接続の経路とIDが一致する");
		}
		context.expectEqual(plan.waits.size(), 2, U"複数の出口へ分かれても右折専用入口ごとに待機線一本");
		context.expectEqual(plan.islands.size(), 2, U"余裕のある中央帯二つだけに斜線");
		context.expect(!plan.dashes.isEmpty() && plan.dashes.size() < 60, U"全進路を網状に塗らない");
		context.expect(plan.waits.all([&](const Line& bar)
		{
			return scene.node().laneConnections.any([&](const LaneConnection& link)
			{
				const auto& edge = *scene.roads.getEdge(link.fromEdgeId);
				if (edge.lanes[link.fromLaneIndex].type != LaneType::TurnRight) { return false; }
				for (float s = 4.6f; s < link.path.totalLength; s += .05f)
				{
					if (bar.center().distanceFrom(link.path.positionAt(s).xz()) < .03
						&& Abs((bar.end-bar.begin).normalized().dot(link.path.tangentAt(s).xz())) < .02) { return true; }
				}
				return false;
			});
		}), U"待機線は右折接続曲線上にあり接線と直交する");
		checkProjection(context, scene, plan);
		auto& node = *scene.roads.getNode(scene.center);
		auto& phases = node.signalPlacement->phases;
		const auto originalPhases = phases;
		phases.clear();
		for (const auto& move : node.laneConnections) { phases << SignalPhaseDef{ 10.f, {move.id} }; }
		context.expect(scene.plan().waits.isEmpty() && node.laneConnections.all([&](const LaneConnection& link)
		{
			return !RightTurn::waiting(node, link);
		}), U"対向直進と青を分離した専用現示には待機位置を設けない");
		phases = originalPhases;
		node.attachments.reverse();
		context.expectEqual(scene.plan().dashes.size(), plan.dashes.size(), U"枝の登録順に依存しない");
		node.laneConnections.remove_if([&](const LaneConnection& link)
		{
			return (link.toEdgeId == scene.edges[0] && link.fromEdgeId == scene.edges[2])
				|| (link.toEdgeId == scene.edges[2] && link.fromEdgeId == scene.edges[0]);
		});
		context.expect(scene.plan().waits.isEmpty(), U"対向直進のない右折には待機線を設けない");
	}

	inline void islands(TestContext& context)
	{
		const Scene wide{ 80, { 6,4,6,4 }, { 5,2,5,2 } };
		const auto plan = wide.plan();
		context.expect(plan.waits.isEmpty(), U"直進と右折の共用車線に待機線を置かない");
		context.expect(plan.islands.any([](const auto& zone) { return zone.pattern == NodeZonePattern::Zebra; })
			&& plan.islands.any([](const auto& zone) { return zone.pattern == NodeZonePattern::Chevron; }), U"中央帯の幅に応じて山形と斜線を使い分ける");
		checkProjection(context, wide, plan);
		checkVehicles(context, wide, plan);
		const Scene skew{ 55, { 6,2,4,4 }, { 2,0,3,0 } };
		const auto changed = skew.plan();
		context.expect(changed.dashes.any([](const Line& line) { return Abs(line.begin.y - line.end.y) > .04; }),
			U"斜交と車線数変化に合わせて境界がずれる");
		checkProjection(context, skew, changed);
		Scene curved{ 76, { 5,4,5,4 }, { 3,0,3,0 } };
		curved.taper();
		const auto tapered = curved.plan();
		context.expect(tapered.dashes.size() > 12 && !tapered.waits.isEmpty(), U"曲線の進入路と異幅の車線にも案内をつなぐ");
		for (const auto& link : curved.node().laneConnections)
		{
			if (curved.roads.getEdge(link.fromEdgeId)->lanes[link.fromLaneIndex].type != LaneType::TurnRight) { continue; }
			const auto wait = RightTurn::waiting(curved.node(), link);
			context.expect(wait && tapered.waits.any([&](const Line& bar)
			{
				const Vec2 front = link.path.positionAt(wait->frontArc).xz();
				return bar.closest(front).distanceFrom(front) < .25;
			}), U"曲線進入でも分岐先によらず一つの待機線に前端が届く");
		}
		checkProjection(context, curved, tapered);
		const Scene thin{ 78, { 5,4,5,4 }, { 1.8f,0,1.8f,0 } };
		const Scene tight{ 55, { 6,4,6,4 } };
		checkProjection(context, thin, thin.plan());
		context.expect(tight.plan().islands.isEmpty() && !tight.plan().center, U"車端の張り出し後に余白のない帯や強い斜交の中央標示を省く");
		const Scene split{ 68, { 8,4,4,4 } };
		context.expect(!split.plan().islands.isEmpty(), U"中央帯がなくても直進と左折の間に十分な余白があれば設ける");
		checkProjection(context, split, split.plan());
		Scene bypass{ 90, { 2,2,2,2 } };
		bypass.bypass();
		context.expectEqual(bypass.plan().islands.size(), 4, U"実際のバイパス断面でも中央分離帯を延長する");
		checkProjection(context, bypass, bypass.plan());
		// 対称な分離帯付き四差路では、反対側からの同じ右折は中心に関する点対称。
		for (const auto& link : bypass.node().laneConnections)
		{
			const auto& path = link.path;
			const Vec2 a = path.tangentAt(0).xz(), b = path.tangentAt(path.totalLength).xz();
			if (a.cross(b) >= -.707) { continue; }
			const Vec2 axis = (b - a).normalized();
			bool clear = path.minimumHorizontalRadius() >= 7;
			for (float arc = 0; clear && arc <= path.totalLength; arc += .1f)
			{
				const Vec2 d = path.tangentAt(arc).xz();
				const double body = 6 * Abs(axis.dot(d)) + 1.25 * Abs(axis.cross(d));
				clear = (path.positionAt(arc) - bypass.node().position).xz().dot(axis) > body;
			}
			context.expect(clear, U"分離帯付きの片側一車線でも大型車同士の右折を分ける");
		}
	}

	inline void corners(TestContext& context)
	{
		Scene scene{ 82, { 1,2,1,2 }, {}, true };
		const auto plan = scene.plan();
		context.expectEqual(plan.outlines.size(), 4, U"一方通行の外側線が四隅で曲がる");
		context.expect(!plan.center && plan.dashes.isEmpty() && plan.waits.isEmpty() && plan.islands.isEmpty(), U"狭い生活道路の中央は空ける");
		checkProjection(context, scene, plan);
		const World world;
		Array<Triangle> painted;
		for (const auto id : scene.edges)
		{
			const auto& edge = *scene.roads.getEdge(id);
			const auto lines = RoadMarkingGenerator::collectEdge(scene.roads, edge);
			context.expectEqual(lines.size(), edge.lanes.size() == 1 ? 2 : 0, U"外側線指定だけを有効にする");
			for (const auto& batch : RoadRenderDetail::laneLineMeshes(scene.roads, edge, *scene.roads.getBezier(id), world,
				edge.cutoffA, edge.cutoffB, lines)) { painted.append(projection(batch.mesh)); }
		}
		for (const auto& chain : plan.outlines)
		{
			context.expect(chain.size() >= 8 && painted.any([&](const Triangle& triangle)
			{
				return triangle.intersects(Circle{ chain.front(), .01 }) || triangle.intersects(Circle{ chain.back(), .01 });
			}), U"隅切りの曲線が区間の実際の外側線に接する");
			context.expect(chain.all([&](Vec2 p) { return p.distanceFrom(scene.node().position.xz()) > 2.5; }), U"隅切りで対角線を引かない");
		}
		RoadMarkingPlacement hidden;
		hidden.edgeId = scene.edges[0];
		hidden.overrideMode = RoadMarkingOverrideMode::Suppress;
		scene.roads.addManualMarking(hidden);
		context.expectEqual(scene.plan().outlines.size(), 2, U"一方の区間の抑制で、反対側の隅切りだけ残す");
		auto& farm = *scene.roads.getEdge(scene.edges[2]);
		farm.farmAccess = true;
		context.expect(scene.plan().outlines.isEmpty(), U"農道の無標示を維持");
		const Scene tee{ 90, { 1,2,1,0 }, {}, true };
		context.expectEqual(tee.plan().outlines.size(), 3, U"丁字路の背面は外側線をつなぐ");
		const Scene narrow{ 90, { 2,2,2,2 }, {}, true };
		context.expect(narrow.plan().outlines.isEmpty(), U"無標示の生活道路の隅には線が現れない");
	}

	inline void overrides(TestContext& context)
	{
		Scene scene{ 78, { 5,4,5,4 }, { 2.4f,0,2.4f,0 } };
		const auto seam = [&](bool near)
		{
			return RoadMarkingGenerator::collectNode(scene.roads, scene.center, near).any([](const RoadMarkingPlacement& m)
			{
				return m.kind == RoadMarkingKind::LaneLine && m.autoGenerated;
			});
		};
		context.expect(seam(true) && !seam(false), U"市街地の指導線は近景の標示キャッシュだけで生成");
		const auto& edge = *scene.roads.getEdge(scene.edges[0]);
		RoadMarkingPlacement crossing;
		crossing.kind = RoadMarkingKind::Crosswalk;
		crossing.edgeId = edge.id;
		crossing.nodeEndId = scene.center;
		crossing.overrideMode = RoadMarkingOverrideMode::Replace;
		crossing.autoGenerated = false;
		crossing.width = 19;
		crossing.length = 6;
		crossing.angleOffset = .12f;
		crossing.arcOffset = scene.roads.getBezier(edge.id)->totalLength - edge.cutoffB - 4.2f;
		scene.roads.addManualMarking(crossing);
		const auto applied = RoadMarkingGenerator::approachAt(scene.roads, edge, scene.center);
		context.expect(applied.crosswalk && !applied.crosswalk->autoGenerated && applied.crosswalk->angleOffset > .1, U"手動の斜め横断歩道を採用");
		checkProjection(context, scene, scene.plan());
		scene.roads.clearManualMarkings();
		RoadMarkingPlacement hidden;
		hidden.nodeId = scene.center;
		hidden.scope = RoadMarkingScope::Node;
		hidden.overrideMode = RoadMarkingOverrideMode::Suppress;
		scene.roads.addManualMarking(hidden);
		context.expect(!seam(true) && scene.plan().dashes.isEmpty() && scene.plan().islands.isEmpty(), U"ノード区画線の抑制を優先");
		scene.roads.clearManualMarkings();
		hidden.kind = RoadMarkingKind::ZebraZone;
		scene.roads.addManualMarking(hidden);
		context.expect(!scene.plan().center && scene.plan().islands.isEmpty() && !scene.plan().waits.isEmpty(), U"斜線の抑制時も待機線を維持");
		scene.roads.clearManualMarkings();
		hidden.kind = RoadMarkingKind::DirectionArrow;
		scene.roads.addManualMarking(hidden);
		context.expect(!scene.plan().center && !scene.plan().islands.isEmpty(), U"方向矢印抑制時は中央の組のみを省く");
		scene.roads.clearManualMarkings();
		hidden.kind = RoadMarkingKind::StopLine;
		scene.roads.addManualMarking(hidden);
		context.expect(scene.plan().waits.isEmpty(), U"停止線抑制時は右折待機線も追加しない");
		scene.roads.clearManualMarkings();
		auto& node = *scene.roads.getNode(scene.center);
		node.customMarkings = true;
		node.markingLines << NodeMarkingLine{ {scene.edges[0],0}, {scene.edges[2],0}, LineType::SolidWhite };
		context.expectEqual(NodeMarkings::effective(scene.roads, scene.center).lines.size(), 1, U"手動設定は保存された線だけ");
		context.expect(!scene.plan().center && scene.plan().dashes.isEmpty() && scene.plan().waits.isEmpty(), U"手動設定に自動案内を足さない");
		node.customMarkings = false;
		Scene priority{ 90, { 4,2,4,2 } };
		auto& junction = *priority.roads.getNode(priority.center);
		junction.signalPlacement = none;
		for (auto& arm : junction.attachments)
		{
			auto& road = *priority.roads.getEdge(arm.edgeId);
			const bool main = road.lanes.size() == 4;
			if (!main)
			{
				road.roadType = RoadType::LocalRoad;
				GeneratedStreet::apply(road, GeneratedStreet::describe(GeneratedStreet::Role::Local));
			}
			arm.control = main ? TrafficControl::None : TrafficControl::Stop;
		}
		priority.roads.updateNodeCutoffs(priority.center);
		priority.roads.rebuildLaneConnections(priority.center);
		context.expect(RoadPriority::through(priority.roads, junction).has_value()
			&& RoadMarkingGenerator::collectNode(priority.roads, priority.center, true).any([](const RoadMarkingPlacement& m)
			{
				return m.kind == RoadMarkingKind::LaneLine;
			}), U"無信号の優先道路には既存の貫通線を残す");
		context.expect(priority.plan().dashes.isEmpty() && priority.plan().islands.isEmpty(), U"優先道路の貫通線と自動案内は排他");
		for (int id : scene.edges) { scene.roads.getEdge(id)->roadType = RoadType::Expressway; }
		context.expect(NodeMarkings::automaticApplies(scene.roads, node) && !NodeMarkings::streetApplies(scene.roads, node),
			U"高速だけの節点は従来の分合流処理");
	}
}
