#pragma once
#include "src/gen/StationCrossings.hpp"
#include "src/gen/StreetProfile.hpp"
#include "src/pedestrian/SeparatedCrossings.hpp"
#include "src/pedestrian/PedestrianNetwork.hpp"
#include "src/render/CrossingPaint.hpp"
#include "src/save/RoadBinary.hpp"
#include "src/traffic/CrossingTraffic.hpp"

/// @brief 常設テストと独立 CPU 試験は同じケースを実行する。
namespace ScrambleCrossingTests
{
	/// @brief 信号配置に歩行者制御のバイトを含まない旧形式。意図した空の車両現示を含める。
	inline bool readLegacy(const FilePath& path)
	{
		{
			BinaryWriter writer{ path };
			if (!writer) { return false; }
			writer.write(RoadBinary::kMagic);
			writer.write(uint16{ 24 });
			for (const uint32 field : { 0u, 0u, 1u, 0u, 0u, 0u, 7u }) { writer.write(field); }
			for (const double coordinate : { 120., 0., 240. }) { writer.write(coordinate); }
			writer.write(uint8{ 0 });
			writer.write(uint32{ 0 });
			writer.write(uint8{ 1 });
			writer.write(uint16{ 0 });
			writer.write(0.f);
			writer.write(uint32{ 1 });
			writer.write(19.f);
			writer.write(uint32{ 0 });
		}
		Array<RoadNode> nodes;
		Array<RoadEdge> edges;
		if (!RoadBinary::read(path, nodes, edges) || nodes.size() != 1 || !nodes.front().signalPlacement) { return false; }
		const auto& signal = *nodes.front().signalPlacement;
		return signal.pedestrianControl == PedestrianControl::Concurrent && signal.phases.size() == 1
			&& signal.phases[0].greenConnectionIds.isEmpty() && signal.phases[0].duration == 19.f;
	}

	template <class Expect>
	void run(Expect expect, const FilePath& path)
	{
		using namespace JunctionCrossings;
		using Stage = TrafficLight::Stage;
		RoadNetwork roads;
		const Vec3 origin{ 500, 0, 500 };
		const int center = roads.addNode(origin);
		constexpr int kCount = 4;
		constexpr double kLength = 150.;
		for (int i = 0; i < kCount; ++i)
		{
			const double angle = i * Math::HalfPi + .27;
			const Vec3 outward{ Math::Cos(angle), 0, Math::Sin(angle) };
			const int tip = roads.addNode(origin + outward * kLength);
			const Vec3 a = origin + outward * (kLength / 3);
			const Vec3 b = origin + outward * (kLength * 2 / 3) + tangentToRight(outward) * 2.;
			const auto edge = i % 2 ? roads.addEdge(center, tip, a, b, RoadType::Arterial, kCount)
				: roads.addEdge(tip, center, b, a, RoadType::Arterial, kCount);
			if (!edge) { expect(false, U"道路作成"); return; }
			roads.getEdge(*edge)->edgeState = EdgeState::Open;
		}
		roads.updateNodeCutoffs(center);
		roads.rebuildLaneConnections(center);
		auto& node = *roads.getNode(center);
		if (!node.signalPlacement) { expect(false, U"信号ありの交差点"); return; }
		auto& control = node.signalPlacement->pedestrianControl;
		const auto connections = node.laneConnections;
		expect(!build(roads, node).separated(), U"通常交差点には追加しない");
		TrackNode station;
		station.id = 1;
		station.type = TrackNodeType::Station;
		station.position = origin + Vec3{ 40, 0, 60 };
		StationCrossings::install(roads, { station });
		expect(control == PedestrianControl::Concurrent, U"広場のない小駅では追加しない");
		station.stationKind = StationKind::Terminal;
		StationCrossings::install(roads, { station });
		expect(build(roads, node).diagonals.size() == 1, U"主要駅の近くでは角から一本だけ選ぶ");
		const World world;
		const auto access = std::make_unique<BuildingAccessIndex>();
		const TrainNetwork trains;
		PedestrianNetwork walk;
		for (const auto mode : { PedestrianControl::Exclusive, PedestrianControl::DiagonalA,
			PedestrianControl::DiagonalB, PedestrianControl::BothDiagonals })
		{
			control = mode;
			const auto plan = build(roads, node);
			const size_t count = mode == PedestrianControl::Exclusive ? 0 : mode == PedestrianControl::BothDiagonals ? 2 : 1;
			expect(plan.arms.size() == kCount && plan.diagonals.size() == count, U"通常横断4本と指定した対角線");
			if (!plan.separated() || plan.diagonals.size() != count) { return; }
			walk.rebuild(world, roads, *access, trains);
			size_t standard = 0, diagonal = 0;
			for (const auto& link : walk.links())
			{
				if (link.crossingNode != center) { continue; }
				const auto& a = walk.nodes()[link.a];
				const auto& b = walk.nodes()[link.b];
				if (link.crossingEdge >= 0)
				{
					++standard;
					expect(plan.arms.any([&](const Arm& arm)
					{
						return arm.edgeId == link.crossingEdge && a.position.distanceFrom(arm.atA ? arm.left : arm.right) < .01
							&& b.position.distanceFrom(arm.atA ? arm.right : arm.left) < .01;
					}), U"外周の灯器と経路が同じ両端を使う");
					continue;
				}
				++diagonal;
				expect(a.links.size() == 3 && b.links.size() == 3, U"対角線の双方で二方向の歩道に接続");
				expect(plan.diagonals.any([&](const auto& line)
				{
					return a.position == plan.corners[line.from].point() && b.position == plan.corners[line.to].point();
				}), U"標示と経路の角が一致");
				// 端点だけでなく、両側の実際の道路歩道から分岐して斜めにショートカットできることを確認。
				if (diagonal > plan.diagonals.size()) { expect(false, U"余分な斜め横断"); return; }
				const auto line = plan.diagonals[diagonal - 1];
				for (size_t side = 0; side < 2; ++side)
				{
					const auto sidewalkNode = [&](size_t corner)
					{
						const auto& arm = plan.arms[(corner + side) % plan.arms.size()];
						return walk.nearestNode(side == 0 ? arm.left : arm.right, .05);
					};
					const auto start = sidewalkNode(line.from), finish = sidewalkNode(line.to);
					const Optional<PedestrianNetwork::Route> route = start && finish ? walk.route(*start, *finish, 512) : none;
					expect(route && route->steps.any([&](int step) { return &walk.links()[Abs(step) - 1] == &link; }),
						U"両側の道路歩道から隅切りを経て対角線を選択");
				}
				const auto forward = walk.route(link.a, link.b, 256);
				const auto backward = walk.route(link.b, link.a, 256);
				expect(forward && backward && forward->steps.size() == 1 && backward->steps.size() == 1
					&& forward->steps.front() == -backward->steps.front(), U"中央で乗り換えず双方向に渡る");
				if (forward && !forward->steps.isEmpty())
				{
					const Vec3 middle = walk.position(forward->steps.front(), link.length * .5f);
					expect(Abs(middle.y - kRoadLineLift) < .001 && middle.xz().distanceFrom(origin.xz()) < .1,
						U"交差点中央では路盤上を歩く");
				}
			}
			expect(standard == kCount && diagonal == count, U"経路数が標示と一致");
			size_t bars = 0;
			bool aligned = true;
			stripes(plan, [&](Vec3 a, Vec3 b, float halfWidth)
			{
				++bars;
				aligned &= halfWidth > 0 && plan.diagonals.any([&](const auto& line)
				{
					const Vec2 start = plan.corners[line.from].point().xz();
					const Vec2 direction = (plan.corners[line.to].point().xz() - start).normalized();
					return Abs((b - a).xz().dot(direction)) < .001
						&& Abs((a.lerp(b, .5).xz() - start).cross(direction)) < .001;
				});
			});
			expect(aligned && (count ? bars > 10 * count : bars == 0), U"白帯が対角線に直交する");
		}

		control = PedestrianControl::DiagonalA;
		const auto plan = build(roads, node);
		const auto graph = SimGraph::build(roads);
		LaneVehicleIndex traffic;
		Vehicle car;
		car.id = 8;
		car.type = VehicleType::Bus;
		car.currentEdge = connections.front().fromEdgeId;
		car.location = VehicleLocation::OnConnection;
		car.connectionNodeId = center;
		car.connectionId = connections.front().id;
		traffic.rebuild({ car });
		expect(occupied(center, plan, traffic, graph, none), U"右左折・直進を問わず交差点内の残留を検出");
		traffic.rebuild({});
		car.location = VehicleLocation::OnLane;
		car.position = origin;
		expect(occupied(center, plan, traffic, graph, car), U"自由運転車は弧長が未更新でも交差点内にいる");
		car.position = origin + Vec3{ 0, 0, 100 };
		expect(!occupied(center, plan, traffic, graph, car), U"自由運転車が離れたら弧長が同じでも解除");
		constexpr float kHalfBus = 5.5f;
		for (const auto& arm : plan.arms)
		{
			const auto arc = [&](float distance) { return arm.mouthArc + (arm.atA ? distance : -distance); };
			car.currentEdge = arm.edgeId;
			const auto* edge = graph.getEdge(arm.edgeId);
			for (int lane = 0; lane < static_cast<int>(edge->lanes.size()); ++lane)
			{
				car.currentLane = lane;
				const bool incoming = TrafficCommon::isForwardLane(*edge, lane) != arm.atA;
				const float boundary = incoming ? arm.stopLine : arm.crossingEnd;
				car.arcPos = arc(boundary + kHalfBus - .1f);
				traffic.rebuild({ car });
				expect(occupied(center, plan, traffic, graph, none), U"車線索引が流入・流出の残留車体を検出");
				car.arcPos = arc(boundary + kHalfBus + .1f);
				traffic.rebuild({ car });
				expect(!occupied(center, plan, traffic, graph, none), U"車線索引が停止・退出完了を検出");
			}
			expect(!arm.occupied(arc(arm.stopLine + kHalfBus + .7f), 2 * kHalfBus, !arm.atA)
				&& arm.occupied(arc(arm.stopLine + kHalfBus - .1f), 2 * kHalfBus, !arm.atA), U"流入車は前端で停止線を判定");
			expect(arm.occupied(arc(arm.crossingEnd + kHalfBus - .1f), 2 * kHalfBus, arm.atA)
				&& !arm.occupied(arc(arm.crossingEnd + kHalfBus + .1f), 2 * kHalfBus, arm.atA), U"流出車は後端が抜けるまで待つ");
		}
		expect(!stopLimit(8, 5, 11, .7f) && Abs(stopLimit(12, 5, 11, .7f).value_or(0.f) - .8f) < .001f,
			U"停止線通過済みは退出でき、粗い更新でも新規進入を抑止");

		const int movement = connections.front().id;
		TrafficLight light{ center, { { 5.f, { movement } }, { 2.f, {} } }, plan };
		const auto admitted = [&](float distance)
		{
			return mayWalk(distance, -1, &light, &node, false, false);
		};
		light.update(0);
		expect(!admitted(0) && !mayWalk(0, -1, nullptr, &node, false, false), U"車両青・信号未構築中には斜めに入れない");
		expect(light.isGreen(movement) && !light.canStartWalking(), U"車両青では歩道待機");
		light.update(8);
		expect(!light.canStartWalking() && !light.isGreen(movement) && light.stage() == Stage::Vehicles, U"設定された全赤は歩行者青ではない");
		light.update(13);
		expect(light.stage() == Stage::ClearVehicles && !light.canStartWalking(), U"黄・全赤後に車両の退出時間を取る");
		light.update(22, true);
		expect(light.stage() == Stage::ClearVehicles, U"交差点内の車を待つ");
		light.update(23);
		expect(admitted(0) && mayWalk(0, car.currentEdge, &light, &node, true, false)
			&& !mayWalk(0, -1, &light, &node, false, true), U"停止線手前の車は妨げず、交差点内の車は待つ");
		expect(light.canStartWalking() && light.currentGreenConnections().isEmpty()
			&& connections.none([&](const auto& c) { return light.isGreen(c.id); }), U"全接続で停止してから歩行者を青にする");
		const double end = 23. + light.currentPhaseDuration();
		const auto& line = plan.diagonals.front();
		expect(end - 23. >= plan.corners[line.from].point().distanceFrom(plan.corners[line.to].point()) + 3.,
			U"横断距離に応じた歩行者青");
		light.update(end, false, true);
		expect(!admitted(0) && admitted(.001f), U"青の最後にわずかでも進入済みなら歩き続ける");
		expect(light.stage() == Stage::Flashing && !light.canStartWalking(), U"点滅では新たに渡らない");
		light.update(end + 5, false, true);
		light.update(end + 40, false, true);
		expect(!admitted(0) && admitted(2), U"赤になっても歩道まで進む");
		expect(light.stage() == Stage::ClearPedestrians && !light.isGreen(movement), U"遅い歩行者の渡り切りまで全車赤");
		light.update(end + 41);
		expect(light.isGreen(movement) && !light.canStartWalking(), U"空いたら車両現示に戻る");
		light.update(0, false, true);
		expect(light.vehiclesStopped(), U"時刻が戻っても横断中なら車両を待たせる");

		RoadNetwork restored;
		const bool loaded = RoadBinary::writeGlobal(path, roads) && RoadBinary::readGlobal(path, restored, true);
		const auto* saved = restored.getNode(center);
		expect(loaded && saved && saved->signalPlacement && saved->signalPlacement->pedestrianControl == control
			&& saved->laneConnections.size() == connections.size() && build(restored, *saved).diagonals.size() == 1,
			U"保存後に斜め一本と車両接続を再現");
		expect(readLegacy(path), U"v24 の空車両現示を読み込んでも歩車分離に変えない");
		for (size_t i = 0; i < node.attachments.size(); ++i)
		{
			using Role = GeneratedStreet::Role;
			auto& street = *roads.getEdge(node.attachments[i].edgeId);
			street.designGrade = true; // 生成した駅前の地上道路にも設計高を持たせる。
			GeneratedStreet::apply(street, GeneratedStreet::describe(i % 2 ? Role::Collector : Role::MainArterial));
		}
		control = PedestrianControl::Concurrent;
		roads.updateNodeCutoffs(center);
		roads.rebuildLaneConnections(center);
		StationCrossings::install(roads, { station });
		expect(build(roads, node).diagonals.size() == 1, U"生成用の集散道路と幹線道路の断面を組み合わせた駅前でも選択");
		const auto edgeId = node.attachments.front().edgeId;
		auto& edge = *roads.getEdge(edgeId);
		const auto originalType = edge.lanes.front().type;
		edge.lanes.front().type = LaneType::Rail;
		expect(!build(roads, node).separated(), U"軌道混在は通常制御を維持");
		edge.lanes.front().type = originalType;
		edge.parts.remove_if([](const RoadPart& part) { return part.type == RoadPartType::Sidewalk; });
		expect(!build(roads, node).separated(), U"歩道が欠けたら対角線を廃止");
	}
}
