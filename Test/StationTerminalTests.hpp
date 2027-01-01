#pragma once
#include "TestRunner.hpp"
#include "src/gen/UrbanFacilities.hpp"
#include "src/gen/ParcelRoadIndex.hpp"
#include "src/railway/RailTimetable.hpp"
#include "src/railway/TrainManager.hpp"
#include "src/railway/TrainConsist.hpp"
#include "src/pedestrian/PedestrianNetwork.hpp"
#include "src/render/RailFacilities.hpp"

/// @brief 実際の共通道路網と駅を、同じ地盤・同じ街路で比較する。
namespace StationTerminalTests
{
	inline void flatLand(World& world)
	{
		world.reserveChunks();
		world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		for (const int x : {0,1})
		{
			world.installChunkDirect({x,0},{Grid<float>(HEIGHT_CELLS+1,HEIGHT_CELLS+1,20),20,20});
		}
	}

	inline int street(RoadNetwork& roads, Vec3 a, Vec3 b)
	{
		const int id = *roads.addEdge(roads.addNode(a),roads.addNode(b),a.lerp(b,1./3.),a.lerp(b,2./3.),RoadType::LocalRoad,2);
		roads.getEdge(id)->edgeState = EdgeState::Existing;
		return id;
	}

	/// @brief 元の複線を内側に残し、配列順に依存せず両外側に乗車口を得る。
	inline void addOuterLanes(RoadEdge& edge)
	{
		for (const float side : {-1.f,1.f})
		{
			Lane lane = edge.lanes[side<0 ? 0 : 1];
			lane.offsetA_L = lane.offsetB_L = side*5.4f-1.6f;
			lane.offsetA_R = lane.offsetB_R = side*5.4f+1.6f;
			edge.lanes << lane;
		}
		edge.laneVehicles.resize(edge.lanes.size());
		edge.parts.front().offsetA_L = edge.parts.front().offsetB_L = -7.8f;
		edge.parts.front().offsetA_R = edge.parts.front().offsetB_R = 7.8f;
	}

	inline int terminal(TrainNetwork& network, bool elevated, int count)
	{
		const double y = elevated ? 30. : 20.5;
		const Vec3 a{450,y,500}, b{730,y,500};
		const int id = network.addStation(a,U"中央");
		network.getNode(id)->stationKind = StationKind::Terminal;
		const int edgeId = network.addEdge(id,network.addNode(b),a.lerp(b,1./3.),a.lerp(b,2./3.),90,count>1);
		auto& edge = *network.getEdge(edgeId);
		edge.useElevation = elevated;
		if (count==4) { addOuterLanes(edge); }
		return id;
	}

	/// @brief 歩道から全乗車位置まで経路があり、軌道を横切るリンクは車体高さを避ける。
	inline void verifyAccess(TestContext& context, const World& world, const TrainNetwork& network, int id)
	{
		const auto& station = *network.getNode(id);
		const auto plan = *RailwaySite::stationLayout(network,id);
		PedestrianNetwork walk;
		BuildingAccessIndex buildings;
		walk.rebuild(world,network.infrastructure(),buildings,network);
		const auto index = walk.stationIndex(id);
		context.expect(index.has_value(),U"歩道から駅へ接続");
		if (!index) { return; }
		const auto& stop = walk.stations()[*index];
		const Vec3 entrance = RailwaySite::stationEntrance(world,plan,station);
		const auto door = walk.nearestNode(entrance,1.);
		context.expect(door && !stop.boarding.isEmpty(),U"地表入口と乗車位置を持つ");
		if (!door) { return; }
		int sidewalk = -1;
		for (const auto& link : walk.links())
		{
			if (link.roadShape>=0 && walk.nodes()[link.a].component==walk.nodes()[*door].component) { sidewalk=link.a; break; }
		}
		context.expect(sidewalk>=0,U"実在する道路歩道と同じ連結成分");
		if (sidewalk<0) { return; }
		HashSet<int> sides;
		bool connected = true, clear = true;
		Vec3 blockedA{}, blockedB{};
		for (const auto& bay : stop.boarding)
		{
			for (size_t i=0; i<plan.platforms.size(); ++i)
			{
				if (plan.platforms[i].segments.any([&](const auto& segment)
					{ return segment.edgeId==bay.edgeId && segment.lane==bay.lane; })) { sides.insert(static_cast<int>(i)); }
			}
			const auto route = walk.route(sidewalk,bay.node,10000);
			if (!route) { connected=false; continue; }
			for (const int stepId : route->steps)
			{
				const auto& link = walk.links()[Abs(stepId)-1];
				const Vec3 a = walk.nodes()[link.a].position-plan.frame.origin;
				const Vec3 b = walk.nodes()[link.b].position-plan.frame.origin;
				// 歩行点が路盤面より少し低くても、歩行者の頭上まで空いていなければ横断できない。
				if (Min(a.y,b.y)>5. || Max(a.y,b.y)<-2.3) { continue; }
				const double u = a.dot(plan.frame.right), v = b.dot(plan.frame.right);
				for (const auto& track : plan.tracks)
				{
					if (Min(u,v)<track.center+1.6 && Max(u,v)>track.center-1.6)
					{
						clear=false;
						blockedA=walk.nodes()[link.a].position;
						blockedB=walk.nodes()[link.b].position;
					}
				}
			}
		}
		context.expect(connected && clear,U"歩道から乗車までの全経路が車両限界外（駅={} 線路数={} 接続={} {} → {}）"_fmt(
			id,plan.tracks.size(),connected,blockedA,blockedB));
		context.expectEqual(sides.size(),plan.platforms.size(),U"全ホームで乗降できる");
	}

	inline void terminals(TestContext& context)
	{
		World world;
		flatLand(world);
		for (const bool elevated : {false,true})
		for (const int count : {1,2,4})
		{
			RoadNetwork shared;
			TrainNetwork network;
			if (count==4) { network.bind(&shared); }
			auto& roads = network.infrastructure();
			const int id = terminal(network,elevated,count);
			street(roads,{350,20,565},{750,20,565});
			RailwaySite::prepareConcourses(network,world,roads);
			RailwaySite::prepareForecourts(network,world,roads);
			const auto plan = RailwaySite::stationLayout(network,id);
			context.expect(plan && plan->hall && plan->hall->below==elevated,U"地上は橋上改札、高架は線路下改札");
			if (!plan || !plan->hall) { continue; }
			context.expectEqual(plan->tracks.size(),count,U"実軌道数");
			context.expectEqual(plan->platforms.size(),count==1 ? 1 : 2,U"外側の乗降面だけを作る");
			context.expect(plan->platforms.front().width>RailwaySite::kLocalWidth,U"余裕のある主要駅は拡幅");
			context.expect(network.getNode(id)->forecourt.has_value() && network.getNode(id)->entrance.has_value(),U"駅舎と地表の広場を接続");
			context.expect(plan->hall->left<=plan->bedLeft && plan->hall->right>=plan->bedRight,U"路盤を覆う改札階");
			const auto mesh = RailFacilities::station(network,world,id);
			for (const auto& track : plan->tracks)
			{
				context.expect(mesh.parts[RailFacilities::StopBand].vertices.any([&](const auto& vertex)
				{
					const Vec3 delta = Vec3{vertex.pos} - plan->frame.origin;
					return delta.dot(plan->frame.along) < 0 && Abs(delta.dot(plan->frame.right) - track.center) < 1.6;
				}), U"終端の全軌道に停車位置より先の車止めがある");
			}
			bool clear = true;
			for (const auto& part : mesh.parts)
			for (const auto& vertex : part.vertices)
			{
				const Vec3 delta = Vec3{vertex.pos}-plan->frame.origin;
				if (!std::isfinite(delta.lengthSq()) || vertex.normal.lengthSq()<.9) { clear=false; }
				// 車止めに接続するレール頭部は軌道そのもの。上面より上を検査する。
				if (delta.y<TransportCrossSection::kRailTop+.001 || delta.y>4.55 || delta.dot(plan->frame.along)<0) { continue; }
				for (const auto& track : plan->tracks)
				{
					if (Abs(delta.dot(plan->frame.right)-track.center)<1.84) { clear=false; }
				}
			}
			context.expect(clear,U"全ての構造物が各軌道から離れる（高架={} 線路数={}）"_fmt(elevated,count));
			context.expect(mesh.signs.any([](const auto& sign){ return sign.text==U"中央改札"; })
				&& !mesh.parts[RailFacilities::Roof].indices.isEmpty() && !mesh.parts[RailFacilities::Tactile].indices.isEmpty(),
				U"改札・上屋・点字帯を持つ");
			verifyAccess(context,world,network,id);
			const JSON state = network.saveState();
			TrainNetwork restored;
			if (count==4) { restored.bind(&shared); }
			context.expect(restored.restoreState(state) && restored.getNode(id)->terminalSite
				&& restored.edges().front().useElevation==elevated
				&& restored.saveState().formatMinimum()==state.formatMinimum(),U"ホーム用地と駅メタデータを復元");
			JSON invalid = state;
			invalid[U"nodes"][0][U"terminalSite"] = Array<double>{-2.,44.};
			context.expect(!restored.restoreState(invalid) && restored.saveState().formatMinimum()==state.formatMinimum(),U"不正な用地寸法は状態を壊さず拒否");
		}
	}

	/// @brief 反転区間と短い閉塞を含む3駅。最初・最後の20mだけを見ても編成全体は収まらない。
	inline void platformLine(TrainNetwork& network, int count, bool reverse)
	{
		const double y = count==4 ? 30. : 20.5;
		const int a = network.addStation({250,y,500},U"西");
		const int b = network.addStation({520,y,500},U"中央");
		const int c = network.addStation({790,y,500},U"東");
		const int u = network.addNode({270,y,500}), v = network.addNode({770,y,500});
		const auto link = [&](int from, int to)
		{
			const auto p = network.getNode(from)->position, q = network.getNode(to)->position;
			auto& edge = *network.getEdge(network.addEdge(from,to,p.lerp(q,1./3.),p.lerp(q,2./3.),90,count>1));
			edge.useElevation = count==4;
			if (count==4)
			{
				addOuterLanes(edge);
				// 全方向で最初の運行線だけを選ぶ旧車両側とも共用するため、ここでは外側を先頭にする。
				std::swap(edge.lanes[0],edge.lanes[2]);
				std::swap(edge.lanes[1],edge.lanes[3]);
			}
		};
		link(a,u); link(b,u); link(b,v); link(c,v);
		for (const int id : {a,b,c}) { network.getNode(id)->stationKind = StationKind::Terminal; }
		TrainSchedule schedule;
		schedule.stops = {{a,2},{b,2},{c,2}};
		schedule.reverseNext = reverse;
		schedule.headwaySec = 600;
		network.addSchedule(schedule);
		street(network.infrastructure(),{150,20,565},{900,20,565});
	}

	/// @brief 複線上の中間駅を広げ、取付線の両端で方向と軌道中心を照合する。
	inline int islandLine(TrainNetwork& network, const World& world, bool reverse, bool inner)
	{
		const int a = network.addStation({60,20.5,500},U"西");
		const int b = network.addStation({450,20.5,500},U"中央");
		const int c = network.addStation({840,20.5,500},U"東");
		const int u = network.addNode({200,20.5,500}), v = network.addNode({700,20.5,500});
		const auto link = [&](int from, int to)
		{
			const auto p = network.getNode(from)->position, q = network.getNode(to)->position;
			network.addEdge(from,to,p.lerp(q,1./3.),p.lerp(q,2./3.),90,true);
		};
		link(a,u); link(u,b); link(b,v); link(c,v);
		street(network.infrastructure(),{150,20,415},{900,20,415});
		if (!RailwaySite::fitIslandApproaches(network,world,b)) { return -1; }
		for (const int id : {a,b,c}) { network.getNode(id)->stationKind = StationKind::Terminal; }
		network.getNode(b)->innerStop = {reverse ? inner : !inner,reverse ? !inner : inner};
		TrainSchedule schedule;
		schedule.stops = {{a,2},{b,2},{c,2}};
		schedule.reverseNext = reverse;
		schedule.headwaySec = 600;
		network.addSchedule(schedule);
		return b;
	}

	/// @brief 再読込後の予約・停車通知と歩道からの乗降面を上下各線で照合する。
	inline void islandStops(TestContext& context)
	{
		World world;
		flatLand(world);
		for (const bool reverse : {false,true})
		for (const bool inner : {false,true})
		{
			TrainNetwork original, network;
			const int id = islandLine(original,world,reverse,inner);
			if (id<0) { context.expect(false,U"地上複線に両側の取付線を敷設"); return; }
			if (reverse) { original.getNode(id)->stationKind = StationKind::Local; }
			if (!network.restoreState(original.saveState())) { context.expect(false,U"島式駅の復元"); return; }
			street(network.infrastructure(),{150,20,565},{900,20,565});
			const auto layout = RailwaySite::stationLayout(network,id);
			if (!layout || layout->platforms.size()!=4) { context.expect(false,U"両外側と島の両側で4乗降面"); return; }
			verifyAccess(context,world,network,id);
			PedestrianNetwork walk;
			walk.rebuild(world,network.infrastructure(),BuildingAccessIndex{},network);
			const auto route = RailTimetable::route(network,network.schedules().front(),reverse);
			if (route.size()!=4) { context.expect(false,U"複線と駅の接続"); return; }
			const auto& entry = *network.getEdge(route[1]);
			const bool forward = entry.nodeB==id;
			context.expect(network.tryOccupy(entry.id,81,forward) && !network.canOccupy(entry.id,82,forward)
				&& network.canOccupy(entry.id,83,!forward),U"同方向の分岐器を鎖錠し対向線を開放");
			network.releaseOccupy(entry.id,81);
			TrainManager manager;
			manager.init(&network);
			manager.enablePassengerEvents();
			int stops = 0;
			bool arrived = false, departed = false;
			Optional<Vec3> lastPosition;
			double maxStep = 0;
			for (int tick=1; tick<=1500 && stops<3; ++tick)
			{
				manager.update(.1,tick*.1);
				if (!manager.trains().isEmpty())
				{
					const auto position = manager.trains().front().position;
					if (lastPosition) { maxStep = Max(maxStep,lastPosition->distanceFrom(position)); }
					lastPosition = position;
				}
				if (arrived && !manager.trains().isEmpty())
				{
					const auto& train = manager.trains().front();
					if (train.currentEdge==route[2])
					{
						const auto& edge = *network.getEdge(train.currentEdge);
						const auto lane = TransportCrossSection::reservedRailLane(edge,train.forward,train.id);
						departed |= lane && RailwaySite::innerLane(edge,*lane)==inner;
					}
				}
				for (const auto& event : manager.drainStopEvents())
				{
					if (event.ended) { continue; }
					++stops;
					if (event.stationId!=id || manager.trains().isEmpty()) { continue; }
					const auto& train = manager.trains().front();
					arrived = true;
					const auto& station = walk.stations()[*walk.stationIndex(id)];
					const auto& edge = *network.getEdge(event.edgeId);
					const auto exit = station.arrivalNode(network,event.position,event.edgeId,event.lane);
					const auto planned = station.trainNodes(network,route,false,TrainConsist::length(train.type));
					const auto actual = station.trainNodes(network,route,false,TrainConsist::length(train.type),train.id);
					context.expect(exit && planned.contains(*exit) && actual==planned && edge.lanes[event.lane].reservedBy==train.id
						&& RailwaySite::innerLane(edge,event.lane)==inner,U"指定線の予約・降車・乗車口が一致 復路={} 島={}"_fmt(reverse,inner));
				}
			}
			context.expect(maxStep<3.,U"90km/hの列車が0.1秒で線路間を飛び移らない 最大={}m"_fmt(maxStep));
			context.expect(arrived && departed,U"入線と発車後の予約が同じ番線");
			context.expectEqual(stops,3,U"中央駅に停車して終着まで走行");
		}
	}

	/// @brief 予約者・車線・編成位置が同時に一致する乗降面だけを往復で使う。
	inline void reservedPlatforms(TestContext& context)
	{
		World world;
		flatLand(world);
		for (const int count : {1,2,4})
		for (const bool reverse : {false,true})
		{
			TrainNetwork network;
			platformLine(network,count,reverse);
			PedestrianNetwork walk;
			walk.rebuild(world,network.infrastructure(),BuildingAccessIndex{},network);
			const auto& service = network.schedules().front();
			const auto route = RailTimetable::route(network,service,reverse);
			// 東駅はホームの反対側にだけ街路がある。片面でも路盤を平面横断しない。
			if (!reverse) { verifyAccess(context,world,network,service.stops.back().stationNodeId); }
			context.expect(walk.stations().size()==3 && route.size()==4,U"3駅と短い閉塞を含む4区間が有効");
			if (walk.stations().size()!=3 || route.size()!=4) { continue; }
			TrainManager manager;
			manager.init(&network);
			manager.enablePassengerEvents();
			int stops = 0;
			for (int tick = 1; tick<=1500 && stops<3; ++tick)
			{
				manager.update(.1,tick*.1);
				for (const auto& event : manager.drainStopEvents())
				{
					if (event.ended || manager.trains().isEmpty()) { continue; }
					const auto& train = manager.trains().front();
					const auto& station = walk.stations()[*walk.stationIndex(event.stationId)];
					const bool departure = stops==0;
					const float length = TrainConsist::length(train.type);
					const auto planned = station.trainNodes(network,route,departure,length);
					const auto actual = station.trainNodes(network,train.routeEdges,departure,length,train.id);
					context.expect(!planned.isEmpty() && planned==actual && train.id==event.trainId,U"予告と予約線が一致");
					context.expect(station.trainNodes(network,route,departure,length,train.id+1).isEmpty(),U"別の編成の予約では乗れない");
					HashSet<int> sections;
					bool clear = true;
					for (const auto& bay : station.boarding)
					{
						if (!actual.contains(bay.node)) { continue; }
						const auto& edge = *network.getEdge(bay.edgeId);
						const auto& lane = edge.lanes[bay.lane];
						sections.insert(edge.id);
						const double lateral = walk.nodes()[bay.node].position.z-500;
						clear &= lane.reservedBy==train.id && bay.distance<=length;
						if (count>1) { clear &= reverse ? lateral<0 : lateral>0; }
						if (count==4) { clear &= Abs(lane.centerAt(.5f))>5.; }
						if (departure || (edge.nodeA!=station.stationId && edge.nodeB!=station.stationId)) { continue; }
						const auto curve = *network.getBezier(edge.id);
						const auto endpoint = TransportCrossSection::lanePosition(edge,curve,edge.nodeA==station.stationId ? 0.f : curve.totalLength,bay.lane);
						const auto exit = station.arrivalNode(network,endpoint);
						const bool ambiguous = count==1 && stops==1;
						clear &= ambiguous ? !exit : exit && actual.contains(*exit);
					}
					context.expect(clear && sections.size()==(stops==1 ? 1u : 2u),
						U"実編成と同じ側に全員が乗降、始終端は2区間、途中は進入側のみ（線路数={} 復路={} 停車={}）"_fmt(count,reverse,stops));
					++stops;
				}
			}
			context.expectEqual(stops,3,U"始発・途中・終着の停車通知を受信");
			if (count==4)
			{
				auto& edge = *network.getEdge(route[1]);
				for (auto& lane : edge.lanes) { lane.reservedBy=Abs(lane.centerAt(.5f))<2.f ? 77 : -1; }
				const auto& mid = walk.stations()[*walk.stationIndex(service.stops[1].stationNodeId)];
				context.expect(mid.trainNodes(network,route,false,40,77).isEmpty(),U"内側の予約に乗降口を割り当てない");
			}
		}
	}

	/// @brief 進入を観測しないまま途中・終着・予約解放まで進めても、通知の進入区間から降車できる。
	inline void releasedPlatforms(TestContext& context)
	{
		World world;
		flatLand(world);
		for (const int count : {1,2,4})
		for (const bool reverse : {false,true})
		{
			TrainNetwork network;
			platformLine(network,count,reverse);
			PedestrianNetwork walk;
			walk.rebuild(world,network.infrastructure(),BuildingAccessIndex{},network);
			const auto route = RailTimetable::route(network,network.schedules().front(),reverse);
			if (route.size()!=4 || walk.stations().size()!=3) { context.expect(false,U"3駅4区間の成立"); continue; }
			TrainManager manager;
			manager.init(&network);
			manager.enablePassengerEvents();
			manager.update(.1,0);
			const auto start = manager.drainStopEvents();
			context.expect(start.size()==1 && start.front().edgeId==route.front(),U"始発通知は編成後端の区間");
			manager.update(100,.1);
			const auto events = manager.drainStopEvents();
			context.expect(manager.trains().isEmpty() && events.size()==3,U"1回の更新で途中駅と終着を経て運行終了");
			if (events.size()!=3) { continue; }
			for (size_t i=0; i<2; ++i)
			{
				const auto& event = events[i];
				const auto index = walk.stationIndex(event.stationId);
				auto* edge = network.getEdge(event.edgeId);
				if (!index || !edge || !InRange(event.lane,0,static_cast<int>(edge->lanes.size())-1))
				{
					context.expect(false,U"実在する駅と軌道を通知");
					continue;
				}
				const auto& station = walk.stations()[*index];
				context.expect(!event.ended && event.edgeId==route[i*2+1] && edge->lanes[event.lane].reservedBy<0,
					U"予約解放後も途中・終着の進入区間を保持");
				const auto expected = station.trainNodes(network,route,false,40);
				const auto legacy = station.arrivalNode(network,event.position);
				context.expect(count==1 && i==0 ? !legacy : legacy && expected.contains(*legacy),
					U"識別情報のない旧通知は同一座標の2進入区間を推測しない");
				// 処理時には既に別の列車が使っていても、停車時の車線だけを参照する。
				edge->lanes[event.lane].reservedBy = 77;
				const auto exit = station.arrivalNode(network,event.position,event.edgeId,event.lane);
				context.expect(exit && expected.contains(*exit) && station.boarding.any([&](const auto& bay)
				{
					return bay.node==*exit && bay.edgeId==event.edgeId && bay.lane==event.lane;
				}),U"反対側や同座標の別区間を選ばない（線路数={} 復路={} 駅={}）"_fmt(count,reverse,event.stationId));
				context.expect(!station.arrivalNode(network,event.position,event.edgeId,static_cast<int>(edge->lanes.size())),
					U"照合できない明示車線を位置だけで置換しない");
			}
			const auto& end = events.back();
			context.expect(end.ended && end.stationId<0 && end.edgeId<0 && end.lane<0,U"終了通知には通常降車の番線を持たせない");

			manager.init(&network);
			network.schedules().front().lastSpawnAt = -9999;
			manager.update(.1,0);
			manager.drainStopEvents();
			if (manager.trains().isEmpty()) { context.expect(false,U"運行打切り試験の出発"); continue; }
			const auto& train = manager.trains().front();
			network.releaseOccupy(train.currentEdge,train.id);
			manager.update(.1,.1);
			const auto cancelled = manager.drainStopEvents();
			context.expect(cancelled.size()==1 && cancelled.front().ended && cancelled.front().stationId<0
				&& cancelled.front().edgeId<0 && cancelled.front().lane<0,U"予約喪失による打切りを駅到着と区別");
		}
	}

	inline void limits(TestContext& context)
	{
		World world;
		flatLand(world);
		TrainNetwork narrow;
		const int id = terminal(narrow,false,2);
		auto& roads = narrow.infrastructure();
		const int streetId = street(roads,{330,20,487.7},{780,20,487.7});
		RailwaySite::prepareConcourses(narrow,world,roads);
		const auto compact = RailwaySite::stationLayout(narrow,id);
		context.expect(roads.getEdge(streetId) && compact && compact->hall
			&& compact->platforms.front().width==RailwaySite::kLocalWidth && compact->hall->end-compact->hall->start<=20.,
			U"並行街路を残し、狭い用地でも短い橋上改札と乗降面を維持");
		if (compact) { verifyAccess(context,world,narrow,id); }
		TrainNetwork empty, busy;
		const int quietId = terminal(empty,false,2), busyId = terminal(busy,false,2);
		street(busy.infrastructure(),{50,20,570},{890,20,570});
		TrainNetwork legacy;
		context.expect(legacy.restoreState(empty.saveState()) && !legacy.getNode(quietId)->terminalSite
			&& RailwaySite::stationLayout(legacy,quietId)->hall,U"用地が未記録の既存駅を既定寸法で読み戻す");
		RailwaySite::prepareConcourses(empty,world,empty.infrastructure());
		RailwaySite::prepareConcourses(busy,world,busy.infrastructure());
		const auto quiet = empty.getNode(quietId)->terminalSite, active = busy.getNode(busyId)->terminalSite;
		context.expect(quiet && active && active->platformWidth>quiet->platformWidth && active->hallLength>quiet->hallLength,
			U"同じ複線でも駅から歩ける街路が多ければホーム幅と駅舎長が増す");
		TrainNetwork network;
		const int station = network.addStation({450,20,500},U"分割");
		const int joint = network.addNode({480,20,500});
		const int edgeId = network.addEdge(joint,station,{470,20,500},{460,20,500},90,true);
		auto* edge = network.getEdge(edgeId);
		// 駅がB端。片側だけが太く、30m先では通常幅になる。
		edge->lanes[1].offsetB_L = 2.f;
		edge->lanes[1].offsetB_R = 6.f;
		network.addEdge(joint,network.addNode({620,20,500}),{530,20,500},{570,20,500},90,true);
		const auto plan = RailwaySite::stationLayout(network,station);
		context.expect(plan && plan->platforms.size()==2,U"分割されたテーパーも二面");
		if (!plan || plan->platforms.size()!=2) { return; }
		const auto& sections = plan->platforms.front().sections;
		context.expectNear(sections.front().track.z,504.,.001,U"駅側の車線中心を使う");
		context.expectNear(sections.front().inner.z,506.25,.001,U"幅4mの軌道外端にも余裕を確保");
		context.expectNear(sections.back().inner.z,503.65,.001,U"向きが反転した次のエッジも再評価");
		context.expectNear(sections.back().inner.x,540.,.001,U"90m全区間に渡り追跡");
		context.expectNear(plan->platforms.back().sections.front().inner.z,496.35,.001,U"非対称な反対側を鏡像にしない");
		const auto opposite = network.addNode({300,20,500});
		network.addEdge(station,opposite,{400,20,500},{350,20,500},90,true);
		const auto through = RailwaySite::stationLayout(network,station);
		context.expect(through && through->platforms.size()==2 && through->platforms.front().sections.front().track.x<370.,
			U"反対端も同じ乗降面につなぎ、中間駅のホームを重複計上しない");
		network.getNode(station)->stationKind = StationKind::Portal;
		context.expect(!RailwaySite::stationLayout(network,station),U"外部接続に旅客施設を作らない");
	}

	inline void subway(TestContext& context)
	{
		World world;
		flatLand(world);
		MapGenerator::Settlement town;
		town.name = U"地下線試験";
		town.center = {1024,400};
		town.plan.scale = 0;
		town.plan.structure = UrbanStructure::Type::Metropolitan;
		town.plan.halfExtent = {940,340};
		TrainNetwork network;
		auto& roads = network.infrastructure();
		UrbanFacilities::generateSubways(world,network,{town});
		context.expect(network.nodes().isEmpty() && network.schedules().isEmpty(),U"地表への出口がない場合は路線ごと見送る");
		street(roads,{160,20,548},{1880,20,548});
		town.plan.scale = 1;
		UrbanFacilities::generateSubways(world,network,{town});
		town.plan.scale = 0;
		town.plan.structure = UrbanStructure::Type::HistoricGrid;
		UrbanFacilities::generateSubways(world,network,{town});
		context.expect(network.nodes().isEmpty(),U"規模・都市構造が条件外なら見送る");
		town.plan.structure = UrbanStructure::Type::Metropolitan;
		town.plan.halfExtent.x = 300;
		UrbanFacilities::generateSubways(world,network,{town});
		context.expect(network.nodes().isEmpty(),U"最小延長に満たない地下線を省略");
		town.plan.halfExtent.x = 940;
		UrbanFacilities::generateSubways(world,network,{town});
		context.expect(network.nodes().size()==3 && network.edges().size()==2 && network.schedules().size()==1,U"都心に三駅と二つの地下区間を生成");
		if (network.schedules().isEmpty()) { return; }
		for (const auto& node : network.nodes())
		{
			const auto plan = RailwaySite::stationLayout(network,node.id);
			context.expect(node.stationKind==StationKind::Underground && node.entrance && node.entrance->y-node.position.y>=17.9
				&& plan && !plan->hall && plan->platforms.size()==2,U"地上出入口と独立した地下の相対式ホーム");
			if (!plan) { continue; }
			const auto mesh = RailFacilities::station(network,world,node.id);
			bool clear = true;
			for (const auto& part : mesh.parts)
			for (const auto& vertex : part.vertices)
			{
				const Vec3 delta = Vec3{vertex.pos}-node.position;
				if (delta.y<0 || delta.y>4.55) { continue; }
				const double x = delta.dot(plan->frame.right);
				// TunnelGeometry の駅部半幅は9.5m。上屋を重ねず、車両と覆工の両側を空ける。
				if (Abs(x)>=9.5 || plan->tracks.any([&](const auto& track) { return Abs(x-track.center)<1.84; })) { clear=false; }
			}
			context.expect(clear,U"地下設備が両軌道・駅部覆工に入り込まない");
			for (const auto& vertex : mesh.parts[RailFacilities::Roof].vertices)
			{
				context.expect(vertex.pos.y>20,U"ホーム覆工内には地上の上屋を置かない");
			}
			verifyAccess(context,world,network,node.id);
		}
		for (const auto& edge : network.edges())
		{
			context.expect(edge.tunnel && edge.useElevation && edge.parts.front().defId==U"roadbed_slab"
				&& edge.lanes.count_if([](const Lane& lane){ return lane.type==LaneType::Rail; })==2,U"地下複線のスラブ路盤");
		}
		TrainNetwork restored;
		context.expect(restored.restoreState(network.saveState()) && restored.edges().size()==network.edges().size(),
			U"単体網でも地下駅と路線を保存復元");
		for (const auto& edge : restored.edges())
		{
			context.expect(edge.tunnel && edge.useElevation,U"単体保存で地下の構造属性を失わない");
		}
		const auto& service = network.schedules().front();
		context.expect(RailTimetable::validate(network,service).isEmpty() && service.stops.size()==3
			&& service.headwaySec==360 && RailTimetable::route(network,service,true).size()==2,U"既定6分間隔、全駅停車、往復運行可能");
		TrainManager manager;
		manager.init(&network);
		for (int i = 1; i <= 400; ++i) { manager.update(.1,i*.1); }
		context.expect(manager.trains().any([](const Train& train){ return train.arcPos>10 && train.position.y<10; }),U"地下を走行");
		RoadNetwork common;
		TrainNetwork coast;
		coast.bind(&common);
		street(common,{160,20,548},{1880,20,548});
		town.plan.structure = UrbanStructure::Type::CoastalHubs;
		town.plan.halfExtent.x = 540;
		UrbanFacilities::generateSubways(world,coast,{town});
		context.expect(coast.nodes().size()==2 && coast.edges().size()==1 && coast.schedules().size()==1,U"沿岸拠点の短い地下線は二駅");
		TrainNetwork bound;
		bound.bind(&common);
		const JSON state = coast.saveState();
		context.expect(bound.restoreState(state) && bound.edges().size()==1 && bound.edges().front().tunnel
			&& bound.getEdge(bound.edges().front().id)==common.getEdge(bound.edges().front().id)
			&& !state[U"edges"][0].contains(U"tunnel") && bound.saveState().formatMinimum()==state.formatMinimum(),
			U"本体の共通網では構造と断面を二重保存しない");
	}
}
