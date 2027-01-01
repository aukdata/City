#pragma once
#include "TestRunner.hpp"
#include "src/road/RoadPlanDraft.hpp"
#include "src/road/RoadPreset.hpp"
#include "src/railway/RailTimetable.hpp"
#include "src/railway/TrainConsist.hpp"
#include "src/render/TrainRenderer.hpp"
#include "src/render/ShaderAsset.hpp"
#include "src/render/TunnelGeometry.hpp"
#include "src/save/RoadBinary.hpp"
#include "src/ui/RoadPlanToolbar.hpp"

/// @brief 実際に使用する断面・閉塞・車体・描画データを小さな直線区間で検査する。
namespace RailProfileTests
{
	inline void controls(TestContext& context)
	{
		using namespace RoadPlanToolbar;
		RailProfile rail;
		for (const auto action : {Action::Quadruple, Action::RailSlab, Action::Timber, Action::Weathered})
		{
			context.expect(selectRail(action, rail), U"鉄道の各選択項目を変更できる");
		}
		for (const auto bed : {Action::RailSlab, Action::Tram, Action::RailBallast})
		{
			selectRail(bed, rail);
			const auto buttons = railButtons(kRailWidth, rail);
			int selected = 0;
			for (size_t i = 0; i < buttons.size(); ++i)
			{
				const auto& item = buttons[i];
				selected += item.selected;
				context.expect(item.rect.x >= 0 && item.rect.y >= 30 && item.rect.x + item.rect.w <= kRailWidth
					&& item.rect.y + item.rect.h < kRailHeight, U"鉄道のボタンが既存の上段に収まる");
				for (size_t j = 0; j < i; ++j)
				{
					context.expect(!item.rect.intersects(buttons[j].rect), U"鉄道のボタンと入力範囲は重ならない");
				}
			}
			context.expectEqual(selected, bed == Action::Tram ? 3 : 4, U"併用軌道は枕木を無効にする");
			const auto edge = RoadPlanDraft::makeRoadTemplate(railPreset(rail), rail);
			context.expectEqual(edge.lanes.size(), bed == Action::Tram ? 6 : 4, U"線数と車道を断面に反映する");
			context.expect(edge.lanes[1].sleeper == SleeperMaterial::Timber
				&& edge.lanes[1].railCondition == RailCondition::Weathered, U"道床を変えても枕木と経年を保持する");
		}
	}

	/// @brief 実際の近景・遠景メッシュの軌間、位置、枕木とトンネルの余幅を測る。
	inline void geometry(TestContext& context)
	{
		const CubicBezier curve{{100,10,100}, {100,10,120}, {100,10,140}, {100,10,160}};
		World world;
		world.reserveChunks();
		world.installChunkDirect({0,0}, HeightMapResult{Grid<float>(HEIGHT_CELLS + 1, HEIGHT_CELLS + 1, 25),25,25});

		// R の経路をそのまま使い、下書き中に断面を変えてから実際の共通網へ反映する。
		RoadPlanDraft draft;
		draft.place({100,25,100});
		draft.place({100,25,300});
		const RailProfile style{RailTracks::Quadruple, RailBed::Slab, SleeperMaterial::Timber, RailCondition::Weathered};
		const auto selected = RoadPlanDraft::makeRoadTemplate(5, style);
		context.expect(draft.generate(world, RoadPlanDraft::makeRoadTemplate(4), true) && draft.rebuild(world, selected),
			U"複線で作った経路を保って複々線へ変更できる");
		RoadNetwork roads;
		const auto ids = draft.apply(roads, world, selected);
		context.expect(!ids.isEmpty(), U"鉄道計画を共通道路網へ適用する");
		for (const int id : ids)
		{
			const auto* placed = roads.getEdge(id);
			context.expect(placed && placed->lanes.size() == 4 && placed->parts.front().defId == U"roadbed_slab"
				&& placed->lanes.front().sleeper == SleeperMaterial::Timber
				&& placed->lanes.front().railCondition == RailCondition::Weathered, U"敷設時に断面が標準へ戻らない");
		}
		for (const auto tracks : {RailTracks::Single, RailTracks::Double, RailTracks::Quadruple})
		{
			const int count = static_cast<int>(tracks);
			const double width = count == 4 ? 15.6 : count == 2 ? 8.4 : 4.8;
			const auto section = RoadPlanDraft::makeRoadTemplate(4, RailProfile{tracks});
			const auto tunnel = TunnelGeometry::build(curve, world, section.totalWidth(), true);
			const auto station = TunnelGeometry::build(curve, world, section.totalWidth(), true, true);
			context.expect(!tunnel.openings.isEmpty() && !station.openings.isEmpty(), U"地下軌道に開口を作る");
			if (tunnel.openings.isEmpty() || station.openings.isEmpty()) { return; }
			context.expectNear(tunnel.openings.front().bounds.w, width + 1.56, .001, U"両側に点検路と切削余裕を確保する");
			context.expect(station.openings.front().bounds.w > width + 10.5, U"地下駅の外側にもホームの余幅がある");
			for (const auto bed : {RailBed::Ballast, RailBed::Slab, RailBed::Pavement})
			{
				for (const auto material : {SleeperMaterial::Concrete, SleeperMaterial::Timber})
				{
					for (const auto condition : {RailCondition::Standard, RailCondition::New, RailCondition::Weathered})
					{
						const RailProfile profile{tracks, bed, material, condition};
						auto edge = RoadPlanDraft::makeRoadTemplate(RoadPlanToolbar::railPreset(profile), profile);
						edge.edgeState = EdgeState::Existing;
						edge.length = curve.totalLength;
						const bool embedded = bed == RailBed::Pavement;
						context.expectNear(edge.totalWidth(), width + (embedded ? 6.4 : 0), .001, U"路盤幅を実軌道数に合わせる");
						context.expect(edge.parts.front().defId == (embedded ? U"roadbed_asphalt" : bed == RailBed::Slab
							? U"roadbed_slab" : U"roadbed_ballast"), U"共通の路盤部品に選択した道床を反映する");
						for (const auto dir : {LaneDir::Forward, LaneDir::Backward})
						{
							context.expectEqual(edge.openLanes(dir, 0, TransportMode::Rail).size(), Max(1, count / 2), U"方向別の線数");
							context.expectEqual(edge.openLanes(dir, 0).size(), embedded ? 1 : 0, U"自動車の通行は併設車道だけ");
						}
						for (const bool distant : {false, true})
						{
							const auto mesh = TrainRenderer::trackGeometry(edge, curve, distant);
							Array<float> rails;
							HashSet<int> variations;
							for (size_t i = 0; i < mesh.vertices.size(); i += 4)
							{
								const auto& v = mesh.vertices[i];
								const int tag = static_cast<int>(-v.tex.y);
								if (-v.tex.y - tag > .25f)
								{
									const int expected = (material == SleeperMaterial::Timber ? 1 : 0)
										+ (condition == RailCondition::New ? 2 : condition == RailCondition::Weathered ? 4 : 0);
									context.expectEqual(tag / 8, expected, U"枕木の材質と経年をシェーダーに渡す");
									variations.insert(tag % 8);
									continue;
								}
								if (Abs(v.pos.z - 100) < .01)
								{
									rails << (v.pos.x + mesh.vertices[i+2].pos.x) * .5f - 100;
									context.expectNear(v.pos.y - 10, embedded ? .012 : .17, .001, U"レールの埋込高さ");
								}
							}
							context.expectEqual(rails.size(), count * 2, U"1軌道ごとに2本のレールを描く");
							if (rails.size() != static_cast<size_t>(count * 2)) { return; }
							for (int i = 0; i < count; ++i)
							{
								const double center = (i - (count - 1) * .5) * 3.6;
								context.expectNear((rails[i*2] + rails[i*2+1]) * .5, center, .001, U"レール対と軌道中心が一致する");
								context.expectNear(rails[i*2+1] - rails[i*2] - .065, 1.067, .001, U"頭部内側の軌間を保つ");
							}
							context.expect(embedded || distant ? variations.empty() : variations.size() >= 4,
								U"併用・遠景は枕木なし、専用軌道の近景は枕木ごとに色調が変わる");
						}
					}
				}
			}
		}
	}

	/// @brief 地下駅の拡幅が分割点を越えてホーム端まで続き、移行後は各区間の通常幅に戻る。
	inline void undergroundSpans(TestContext& context)
	{
		World world;
		world.reserveChunks();
		world.installChunkDirect({0,0}, HeightMapResult{Grid<float>(HEIGHT_CELLS + 1, HEIGHT_CELLS + 1, 25),25,25});
		for (const auto tracks : {RailTracks::Single, RailTracks::Double, RailTracks::Quadruple})
		for (const bool through : {false, true})
		{
			TrainNetwork rail;
			const int station = rail.addStation({400,10,400}, U"地下駅");
			rail.getNode(station)->stationKind = StationKind::Underground;
			const auto link = [&](int a, int b, RailTracks count)
			{
				const auto p = rail.getNode(a)->position, q = rail.getNode(b)->position;
				const int id = rail.addEdge(a, b, p.lerp(q, 1./3.), p.lerp(q, 2./3.), 80, RailProfile{count, RailBed::Slab});
				rail.getEdge(id)->tunnel = true;
				return id;
			};
			const int end = rail.addNode({400,10,625});
			const int line = link(end, station, tracks);
			context.expect(rail.infrastructure().splitEdgeAt(line, 205) >= 0, U"駅端から20mで地下線を分割");
			rail.synchronize();
			if (through)
			{
				// 反対側は短い区間を逆向きに接続。複線の途中で複々線に広がる場合も検査する。
				int from = station;
				for (const int run : {20, 57, 83, 125, 150, 225})
				{
					const int to = rail.addNode({400,10,400.-run});
					link(to, from, tracks == RailTracks::Double && run == 57 ? RailTracks::Quadruple : tracks);
					from = to;
				}
			}
			const bool wide = tracks == RailTracks::Quadruple || (through && tracks == RailTracks::Double);
			const double half = wide ? 13.1 : 9.5;
			double minCut = Math::Inf, maxError = 0;
			bool platform = false, taper = false, normal = false;
			for (const auto& edge : rail.edges())
			{
				const auto mesh = TunnelGeometry::buildRailway(*rail.getBezier(edge.id), world, rail, edge);
				context.expect(!mesh.openings.isEmpty() && !mesh.lining.indices.isEmpty(), U"各閉塞で覆工と切削を生成する");
				for (const auto& opening : mesh.openings)
				{
					if (Abs(opening.bounds.center().y - 400) < RailwaySite::kPlatformLength)
					{
						minCut = Min(minCut, opening.bounds.w * .5);
					}
				}
				const double bore = edge.totalWidth() * .5 + .7;
				for (const auto& vertex : mesh.lining.vertices)
				{
					// 側壁下端の全測点を、分割前の駅からの距離に照らして検査する。
					if (Abs(vertex.pos.y - 9.8) > .001) { continue; }
					const double distance = Abs(vertex.pos.z - 400.);
					const double t = Clamp((distance - 100) / 50, 0., 1.);
					const double expected = Math::Lerp(half, bore, t*t*(3-2*t));
					maxError = Max(maxError, Abs(Abs(vertex.pos.x - 400.) - expected));
					platform |= distance > 20 && distance <= RailwaySite::kPlatformLength;
					taper |= distance > 100 && distance < 150;
					normal |= distance >= 150;
				}
			}
			context.expect(platform && taper && normal, U"分割後のホーム・移行区間・通常部を全て測定");
			context.expectNear(minCut, half + .08, .001, U"ホーム全長にわたって覆工の外まで地形を切削する");
			context.expectNear(maxError, 0., .001, U"終端・通り抜けともに各測点の側壁が駅からの距離に合う");
		}
	}

	/// @brief 逆向きに作図された短い区間をまたぐ編成を同時に4本発車させる。
	inline void reservations(TestContext& context)
	{
		TrainNetwork trains;
		const int a = trains.addStation({100,20,100}, U"北"), b = trains.addStation({100,20,300}, U"南");
		trains.getNode(a)->stationKind = trains.getNode(b)->stationKind = StationKind::Portal;
		const int joint = trains.addStation({100,20,125}, U"通過駅");
		const RailProfile profile{RailTracks::Quadruple};
		const int first = trains.addEdge(a, joint, {100,20,108}, {100,20,117}, 80, profile);
		const int last = trains.addEdge(b, joint, {100,20,242}, {100,20,183}, 80, profile);
		TrainManager manager;
		manager.init(&trains);
		for (int i = 0; i < 3; ++i)
		{
			trains.addSchedule(RailTimetable::makeDefault(trains, a, b));
			trains.addSchedule(RailTimetable::makeDefault(trains, b, a));
		}
		manager.update(.1, 0);
		context.expectEqual(manager.trains().size(), 4, U"各方向2本まで発車、3本目は待つ");
		HashSet<int> occupied;
		for (const auto& train : manager.trains())
		{
			const bool outbound = train.routeEdges.front() == first;
			const auto from = TransportCrossSection::reservedRailLane(*trains.getEdge(first), outbound, train.id);
			const auto to = TransportCrossSection::reservedRailLane(*trains.getEdge(last), !outbound, train.id);
			context.expect(from && to, U"各列車が両区間を正しい向きに予約する");
			if (!from || !to) { continue; }
			occupied.insert(*from);
			const double center = 100 + (*from - 1.5) * 3.6;
			context.expectEqual(*from + *to, 3, U"反転した辺でも物理的な位置を維持する");
			context.expectNear(train.position.x, center, .001, U"先頭は予約した軌道中心にある");
			if (const auto frame = RailwaySite::stationFrame(trains, joint))
			{
				const double distance = (train.position - frame->origin).dot(frame->right);
				context.expectNear(Abs(distance), Abs(center - 100), .001, U"通過駅の基準軸でも予約した内外の位置にある");
			}
			else { context.expect(false, U"駅の基準軸を取得できる"); }
			for (int car = 0; car < TrainConsist::profile(train.type).cars; ++car)
			{
				const auto pose = TrainConsist::carPose(train, trains, car);
				context.expect(pose && Abs(pose->position.x - center) < .001, U"全車両の台車は予約した同じ線を通る");
			}
		}
		context.expectEqual(occupied.size(), 4, U"内側と外側の4軌道すべてを使う");
		manager.update(40, .2);
		context.expect(manager.trains().isEmpty(), U"終着で編成を回収する");
		for (const auto& edge : trains.edges())
		{
			context.expect(edge.lanes.all([](const Lane& lane) { return lane.reservedBy < 0; }), U"終着後は全軌道を解放する");
		}

		// 最初の候補が次区間で塞がっていたら、同じ側の別の線へ発車前に取り直す。
		trains.schedules().clear();
		manager.init(&trains);
		manager.enablePassengerEvents();
		trains.getEdge(last)->lanes[3].op = OpState::Closed;
		trains.addSchedule(RailTimetable::makeDefault(trains, a, b));
		manager.update(.1, 0);
		context.expect(manager.trains().size() == 1 && trains.getEdge(first)->lanes[0].reservedBy < 0
			&& trains.getEdge(first)->lanes[1].reservedBy == 0, U"途中までの仮予約を解放し、連続する内側線を選ぶ");
		trains.getEdge(last)->lanes[3].op = OpState::Open;
		context.expect(trains.tryOccupy(last, 0, false) && trains.getEdge(last)->lanes[3].reservedBy < 0,
			U"外側が空いても同じ列車に二重予約しない");
		if (manager.trains().size() != 1) { return; }
		const auto lastPosition = manager.trains().front().position;
		trains.getEdge(last)->lanes[2].op = OpState::Closed;
		manager.update(.1, .1);
		context.expect(manager.trains().isEmpty(), U"走行中の軌道閉鎖で別の線へ飛び移らない");
		const auto events = manager.drainStopEvents();
		context.expect(events.size() == 2 && !events[0].ended && events[0].edgeId == first && events[0].lane == 1
			&& events[1].ended && events[1].stationId == -1 && events[1].edgeId == -1 && events[1].lane == -1
			&& events[1].position == lastPosition, U"運行打切りは最終位置で終了を1回だけ通知し、乗降線を付けない");
	}

	/// @brief 先読み区間を出ても自分の線を待ち、狭い区間の前では連続する内側を優先する。
	inline void continuity(TestContext& context)
	{
		TrainNetwork network;
		const int a = network.addStation({100,20,100}, U"北");
		const int mid = network.addNode({100,20,1300});
		const int b = network.addStation({100,20,1600}, U"南");
		const RailProfile quad{RailTracks::Quadruple};
		const int first = network.addEdge(a, mid, {100,20,500}, {100,20,900}, 80, quad);
		const int last = network.addEdge(mid, b, {100,20,1400}, {100,20,1500}, 80, quad);
		TrainManager manager;
		manager.init(&network);
		network.addSchedule(RailTimetable::makeDefault(network, a, b));
		context.expect(network.tryOccupy(last, 90, true), U"先読み範囲の先の外側線を先行列車が確保");
		manager.update(85, 0);
		context.expect(manager.trains().size() == 1 && manager.trains().front().state == TrainState::WaitingSignal
			&& manager.trains().front().currentEdge == first, U"内側へ飛び移らず外側の信号を待つ");
		network.releaseOccupy(last, 90);
		manager.update(1, 1);
		context.expect(manager.trains().size() == 1 && manager.trains().front().currentEdge == last
			&& network.getEdge(last)->lanes[0].reservedBy == 0, U"信号開通後も外側を走る");

		manager.init(&network);
		network.schedules().clear();
		network.getNode(a)->stationKind = StationKind::Portal;
		TransportCrossSection::railway(*network.getEdge(last), RailProfile{});
		network.addSchedule(RailTimetable::makeDefault(network, a, b));
		manager.update(.1, 0);
		context.expect(network.getEdge(first)->lanes.size() == 4 && network.getEdge(last)->lanes.size() == 2
			&& network.getEdge(first)->lanes[1].reservedBy == 0, U"複線へ連続する内側を選び既存複々線の幅を保つ");
	}

	/// @brief 始発・終着で物理的な最外線だけを使う。閉鎖線もホーム位置の判定に含める。
	inline void platformStops(TestContext& context)
	{
		for (const bool reverse : {false, true})
		{
			TrainNetwork network;
			const int a = network.addStation({100,20,100}, U"北"), b = network.addStation({100,20,400}, U"南");
			const int id = network.addEdge(b, a, {100,20,300}, {100,20,200}, 80, RailProfile{RailTracks::Quadruple});
			auto* edge = network.getEdge(id);
			// 軌道車線の配列を横位置順から外し、作図方向も反転させておく。
			std::swap(edge->lanes[0], edge->lanes[1]);
			std::swap(edge->lanes[2], edge->lanes[3]);
			const int outer = reverse ? 1 : 2;
			const int inner = reverse ? 0 : 3;
			const double center = reverse ? 105.4 : 94.6;
			auto schedule = RailTimetable::makeDefault(network, a, b);
			schedule.reverseNext = reverse;
			network.addSchedule(schedule);
			network.addSchedule(schedule);
			TrainManager manager;
			manager.init(&network);
			manager.enablePassengerEvents();
			edge->lanes[outer].op = OpState::Closed;
			manager.update(.1, 0);
			context.expect(manager.trains().isEmpty() && edge->lanes[inner].reservedBy < 0 && manager.drainStopEvents().isEmpty(),
				U"外側閉鎖時は内側に発車させず乗降通知も出さない");
			edge->lanes[outer].op = OpState::Open;
			manager.update(.1, .1);
			context.expect(manager.trains().size() == 1 && edge->lanes[outer].reservedBy == 0 && edge->lanes[inner].reservedBy < 0,
				U"復路も外側だけ発車し同方向の後続は待機する");
			if (manager.trains().size() != 1) { continue; }
			const auto& train = manager.trains().front();
			context.expectNear(train.position.x, center, .001, U"先頭は実際に予約したホーム側にいる");
			const auto departure = manager.drainStopEvents();
			context.expect(departure.size() == 1 && departure.front().edgeId == id && departure.front().lane == outer
				&& Abs(departure.front().position.x - center) < .001,
				U"始発イベントの横位置は実際のホーム線");
			manager.update(40, .2);
			const auto arrival = manager.drainStopEvents();
			context.expect(arrival.any([&](const auto& event)
			{
				return event.stationId == (reverse ? a : b) && event.edgeId == id && event.lane == outer
					&& Abs(event.position.x - center) < .001;
			}), U"終着イベントを駅中心ではなく予約した軌道位置で通知する");
		}
	}

	/// @brief 複線から複々線へ入る。先読み内外で中間駅の着発と終着の両方を検査する。
	inline void platformApproach(TestContext& context)
	{
		for (const bool distant : {false, true})
		{
			TrainNetwork network;
			const int a = network.addStation({100,20,100}, U"北");
			const double z = distant ? 1300. : 300.;
			const int joint = network.addNode({100,20,z});
			const int mid = network.addStation({100,20,z+300}, U"中");
			const int b = network.addStation({100,20,z+600}, U"南");
			const RailProfile quad{RailTracks::Quadruple};
			const int first = network.addEdge(a, joint, {100,20,170}, {100,20,z-70}, 80, true);
			int inbound = network.addEdge(mid, joint, {100,20,z+200}, {100,20,z+100}, 80, quad);
			const int outbound = network.addEdge(mid, b, {100,20,z+400}, {100,20,z+500}, 80, quad);
			if (!distant)
			{
				// 駅から20mで分割し、停止中の後部車が隣の閉塞に残るようにする。
				context.expect(network.infrastructure().splitEdgeAt(inbound, 20) >= 0, U"ホーム途中で線路を分割");
				network.synchronize();
				const auto route = network.findRoute(joint, mid);
				context.expect(route.size() == 2, U"駅の手前は2閉塞に分かれる");
				if (route.size() != 2) { continue; }
				inbound = route.back();
			}
			auto schedule = RailTimetable::makeDefault(network, a, b);
			schedule.stops = {{a,2}, {mid,60}, {b,60}};
			network.addSchedule(schedule);
			TrainManager manager;
			manager.init(&network);
			manager.enablePassengerEvents();
			if (distant)
			{
				context.expect(network.tryOccupy(inbound, 90, false, -5.4f), U"中間駅外側線を先行列車が使用中");
				manager.update(85, 0);
				context.expect(manager.trains().size() == 1 && manager.trains().front().currentEdge == first
					&& manager.trains().front().state == TrainState::WaitingSignal && network.getEdge(inbound)->lanes[2].reservedBy < 0,
					U"発車時の予約範囲外でも中間駅の内側には進まない");
				network.releaseOccupy(inbound, 90);
				network.getEdge(inbound)->lanes[3].op = OpState::Closed;
				manager.update(1, 1);
				context.expect(manager.trains().size() == 1 && manager.trains().front().state == TrainState::WaitingSignal,
					U"停止中も外側の閉鎖解除を待つ");
				network.getEdge(inbound)->lanes[3].op = OpState::Open;
			}
			manager.update(55, 2);
			context.expect(manager.trains().size() == 1, U"中間駅に到着する");
			if (manager.trains().size() != 1) { continue; }
			const auto& stopped = manager.trains().front();
			context.expect(stopped.state == TrainState::WaitingStation && stopped.currentEdge == inbound
				&& network.getEdge(inbound)->lanes[3].reservedBy == stopped.id && Abs(stopped.position.x - 94.6) < .001,
				U"複線の延長にある内側線を通り過ぎ、外側線に停車する");
			const auto pose = TrainConsist::carPose(stopped, network, 1);
			context.expect(pose && Abs(pose->position.x - 94.6) < .001, U"後部車もホーム側に停まる");
			context.expect(manager.drainStopEvents().any([&](const auto& event)
			{
				return event.stationId == mid && event.edgeId == inbound && event.lane == 3 && Abs(event.position.x - 94.6) < .001;
			}), U"中間駅の乗降位置も外側線");
			manager.update(stopped.waitRemaining + 1., 3);
			context.expect(network.getEdge(outbound)->lanes[0].reservedBy == 0, U"中間駅の発車も外側線を確保する");
			manager.update(40, 4);
			context.expect(manager.trains().size() == 1 && manager.trains().front().state == TrainState::WaitingStation
				&& manager.trains().front().currentEdge == outbound && Abs(manager.trains().front().position.x - 94.6) < .001,
				U"終着まで実際のホーム側に停車する");
		}
	}

	/// @brief 進入も予約解放も1回の更新で終えた場合に、座標が同じ単線の上下も進入辺で区別できる。
	inline void stopEventTracks(TestContext& context)
	{
		for (const auto tracks : {RailTracks::Single, RailTracks::Double, RailTracks::Quadruple})
		for (const bool reverse : {false, true})
		{
			TrainNetwork rail;
			const int a = rail.addStation({100,20,100}, U"北"), u = rail.addNode({100,20,120});
			const int mid = rail.addStation({100,20,1360}, U"中");
			const int b = rail.addStation({100,20,2620}, U"南"), v = rail.addNode({100,20,2600});
			const auto link = [&](int from, int to)
			{
				const Vec3 p = rail.getNode(from)->position, q = rail.getNode(to)->position;
				return rail.addEdge(from, to, p.lerp(q, 1./3.), p.lerp(q, 2./3.), 80, RailProfile{tracks});
			};
			// 両端の20mは編成より短く、始発時の先頭は次の辺。中間駅の両側は別の進入辺。
			const int north = link(u, a), inbound = link(u, mid), returning = link(mid, v), south = link(b, v);
			auto schedule = RailTimetable::makeDefault(rail, a, b);
			schedule.stops = {{a,2},{mid,2},{b,2}};
			schedule.reverseNext = reverse;
			rail.addSchedule(schedule);
			TrainManager manager;
			manager.init(&rail);
			manager.enablePassengerEvents();
			manager.update(300, 0);
			context.expect(manager.trains().isEmpty(), U"1回の更新で始発から終着・編成回収まで進む");
			for (const auto& edge : rail.edges())
			{
				context.expect(edge.occupiedBy < 0 && edge.lanes.all([](const Lane& lane) { return lane.reservedBy < 0; }),
					U"乗降通知を読む前に全区間の予約が解放済み");
			}
			const auto events = manager.drainStopEvents();
			context.expect(events.size() == 4 && manager.drainStopEvents().isEmpty(), U"3駅の乗降と便の終了を順に1回ずつ通知");
			if (events.size() != 4) { continue; }
			const int outer = static_cast<int>(tracks) - 1;
			const auto matches = [&](size_t i, int station, int id, int lane)
			{
				const auto& event = events[i];
				const Vec3 expected = rail.getNode(station)->position + Vec3{(reverse ? 1.8 : -1.8)*outer,0,0};
				return !event.ended && event.trainId == 0 && event.stationId == station && event.edgeId == id
					&& event.lane == lane && event.position.distanceFrom(expected) < .001;
			};
			context.expect(matches(0, reverse ? b : a, reverse ? south : north, reverse ? 0 : outer),
				U"始発は編成後端がある最初の区間を保持");
			context.expect(matches(1, mid, reverse ? returning : inbound, reverse ? outer : 0),
				U"単線の同一座標でも往路と復路の進入区間を区別");
			context.expect(matches(2, reverse ? a : b, reverse ? north : south, reverse ? 0 : outer),
				U"終着は最後の進入区間と予約線を保持");
			const auto& end = events.back();
			context.expect(end.ended && end.trainId == 0 && end.stationId == -1 && end.edgeId == -1 && end.lane == -1
				&& end.position == events[2].position, U"終了通知は最終位置を維持し乗降線を持たない");
		}
	}

	/// @brief 共通道路の分割とバイナリ保存、独立網とお気に入りの JSON を検査する。
	inline void storage(TestContext& context)
	{
		TrainNetwork trains;
		const int a = trains.addStation({100,20,100}, U"北"), b = trains.addStation({100,20,300}, U"南");
		const int c = trains.addStation({100,20,500}, U"浜");
		const RailProfile style{RailTracks::Quadruple, RailBed::Slab, SleeperMaterial::Timber, RailCondition::Weathered};
		const int main = trains.addEdge(a, b, {100,20,167}, {100,20,233}, 80, style);
		const int street = trains.addEdge(b, c, {100,20,367}, {100,20,433}, 40,
			RailProfile{RailTracks::Single, RailBed::Pavement, SleeperMaterial::Concrete, RailCondition::New});
		auto* mixed = trains.getEdge(street);
		mixed->lanes.front().canChangeLaneRight = true;
		mixed->lanes.front().op = OpState::Provisional;
		context.expect(trains.tryOccupy(street, 8, true) && !trains.tryOccupy(street, 9, false),
			U"舗装併設でも単線は両方向共用の一閉塞");
		trains.tryOccupy(main, 8, true);
		auto& roads = trains.infrastructure();
		context.expect(roads.splitEdgeAt(main, 100) >= 0, U"複々線を分割できる");
		trains.synchronize();
		context.expectEqual(trains.edges().size(), 3, U"既設の単線は敷設時に書き換えない");
		const auto check = [&](const TrainNetwork& network)
		{
			const auto* edge = network.getEdge(street);
			context.expect(edge && edge->lanes.size() == 3 && edge->lanes[1].bidirectional
				&& edge->lanes[1].railCondition == RailCondition::New && edge->lanes[0].canChangeLaneRight
				&& edge->lanes[0].op == OpState::Provisional, U"単線双方向と普通車線の運用ビットを保つ");
			for (const auto& track : network.edges())
			{
				if (track.id == street) { continue; }
				context.expect(track.parts.front().defId == U"roadbed_slab" && track.lanes.size() == 4
					&& track.lanes.all([](const Lane& lane)
					{
						return lane.sleeper == SleeperMaterial::Timber && lane.railCondition == RailCondition::Weathered
							&& !lane.bidirectional && lane.reservedBy < 0;
					}), U"分割後もスラブ・木枕木・経年・方向を保持し予約は保持しない");
			}
		};
		check(trains);
		TrainNetwork standalone;
		context.expect(standalone.restoreState(trains.saveState()), U"鉄道 JSON を再読込できる");
		check(standalone);
		const FilePath path = U"TestResults/rail_profiles.bin";
		context.expect(RoadBinary::writeGlobal(path, roads), U"共通道路の車線フラグを書き出す");
		RoadNetwork loaded;
		context.expect(RoadBinary::readGlobal(path, loaded), U"共通道路を再読込できる");
		TrainNetwork restored;
		restored.bind(&loaded);
		check(restored);
		if (const auto* edge = restored.getEdge(street))
		{
			context.expect(edge->lanes[1].reservedBy < 0 && restored.tryOccupy(street, 9, false), U"読込後は逆方向に再予約できる");
		}
		JSON legacy = RoadSectionJson::laneToJson(trains.getEdge(street)->lanes[1]);
		legacy.erase(U"sleeper");
		legacy.erase(U"railCondition");
		const Lane old = RoadSectionJson::laneFromJson(legacy);
		context.expect(old.bidirectional && old.sleeper == SleeperMaterial::Concrete && old.railCondition == RailCondition::Standard,
			U"追加項目のない従来の単線は PC・標準で復元する");
	}

	/// @brief R と X の選択ボタンを本体と同じ関数で描き、文字幅と各行の表示を検査する。
	inline void panel(TestContext& context)
	{
		using namespace RoadPlanToolbar;
		const Font font{FontMethod::MSDF, 14};
		font.preload(U"単線・双方向複々バラストスラブ車道併設PC木枕舗装埋込新設標準経年");
		for (int i = 0; i < 3; ++i) { System::Update(); }
		const RenderTexture target{Size{kRailWidth, kRailHeight}, TextureFormat::R8G8B8A8_Unorm};
		for (const auto bed : {RailBed::Slab, RailBed::Pavement})
		{
			const RailProfile profile{RailTracks::Quadruple, bed, SleeperMaterial::Timber, RailCondition::Weathered};
			{
				const ScopedRenderTarget2D scope{target.clear(ColorF{.08})};
				(void)drawRailOptions(font, kRailWidth, profile);
			}
			Graphics2D::Flush();
			Image image;
			target.readAsImage(image);
			for (const auto& button : railButtons(kRailWidth, profile))
			{
				const auto& rect = button.rect;
				context.expect(font(button.label).region().w <= rect.w - 4, U"ラベルが選択欄の幅に収まる");
				int bright = 0;
				for (int y = rect.y + 2; y < rect.y + rect.h - 2; ++y)
				{
					for (int x = rect.x + 2; x < rect.x + rect.w - 2; ++x)
					{
						bright += image[y][x].r > 130;
					}
				}
				context.expect(bright > 4, U"選択欄の文字を描画できる");
			}
			image.save(U"Screenshot/rail_profile_controls_{}.png"_fmt(railPreset(profile)));
		}
	}

#if SIV3D_PLATFORM(WINDOWS)
	/// @brief 同じカメラで枕木の材質と経年だけを変え、実際のピクセル差を調べる。
	inline void surface(TestContext& context)
	{
		const auto shader = ShaderAsset::pixel(U"../../App/shaders/hlsl/city_forward.hlsl", U"Track_PS");
		context.expect(static_cast<bool>(shader), U"軌道シェーダーを読み込める");
		if (!shader) { return; }
		const CubicBezier curve{{0,0,0},{0,0,5},{0,0,10},{0,0,15}};
		const Size size{480,320};
		const BasicCamera3D camera{size, 40_deg, Vec3{1,4,4}, Vec3{0,0,7}};
		const RenderTexture target{size, TextureFormat::R8G8B8A8_Unorm_SRGB, HasDepth::Yes};
		Array<Image> views;
		for (const auto material : {SleeperMaterial::Concrete, SleeperMaterial::Timber})
		{
			for (const auto condition : {RailCondition::New, RailCondition::Weathered})
			{
				RoadEdge edge;
				TransportCrossSection::railway(edge, RailProfile{RailTracks::Single, RailBed::Ballast, material, condition});
				const Mesh mesh{TrainRenderer::trackGeometry(edge, curve)};
				{
					const ScopedRenderTarget3D scope{target.clear(ColorF{.06})};
					const ScopedRenderStates3D depth{DepthStencilState::DepthTestWrite};
					Graphics3D::SetCameraTransform(camera);
					Graphics3D::SetGlobalAmbientColor(ColorF{.8});
					const ScopedCustomShader3D track{shader};
					mesh.draw(ColorF{.55});
				}
				Graphics3D::Flush();
				Image image;
				target.readAsImage(image);
				image.save(U"Screenshot/rail_profile_surface_{}.png"_fmt(views.size()));
				for (const auto& previous : views)
				{
					int changed = 0;
					for (int y = 0; y < size.y; ++y)
					{
						for (int x = 0; x < size.x; ++x)
						{
							if (previous[y][x] != image[0][0] && image[y][x] != image[0][0]
								&& Abs(static_cast<int>(previous[y][x].r) - image[y][x].r) > 5) { ++changed; }
						}
					}
					context.expect(changed > 100, U"背景と輪郭を除いても材質と状態による色差がある");
				}
				views << std::move(image);
			}
		}
	}
#endif
}
