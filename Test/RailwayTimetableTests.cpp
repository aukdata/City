#include "TestCases.hpp"
#include "src/traffic/VehicleManager.hpp"
#include "TestRunner.hpp"
#include "RailProfileTests.hpp"
#include "StationTerminalTests.hpp"
#include "src/asset/AssetRegistrar.hpp"
#include "src/render/RoadRenderer.hpp"
#include "src/ui/TrainTimetableEditor.hpp"
#include "src/ui/KeyboardActions.hpp"
#include "src/render/TrainRenderer.hpp"
#include "src/railway/RailDepotBuilder.hpp"
#include "src/railway/TrainConsist.hpp"
#include "src/pedestrian/PedestrianNetwork.hpp"
#include "src/gen/RailwayAlignment.hpp"

namespace
{
	TrainNetwork sampleNetwork()
	{
		TrainNetwork network;
		const int a = network.addStation({100,20,200}, U"青葉"), b = network.addStation({500,20,200}, U"川原"), c = network.addStation({900,20,200}, U"御嶺");
		network.addEdge(a, b, {233,20,200}, {367,20,200}, 60);
		network.addEdge(c, b, {767,20,200}, {633,20,200}, 60);
		network.addSchedule(RailTimetable::makeDefault(network, a, c));
		return network;
	}
}
void registerRailwayTimetableTests(TestRunner& runner)
{
	runner.add(U"Railway.Profile.Controls", RailProfileTests::controls);
	runner.add(U"Railway.Profile.TrackAndTunnelGeometry", RailProfileTests::geometry);
	runner.add(U"Railway.Profile.UndergroundSpans", RailProfileTests::undergroundSpans);
	runner.add(U"Railway.Profile.Reservations", RailProfileTests::reservations);
	runner.add(U"Railway.Profile.Continuity", RailProfileTests::continuity);
	runner.add(U"Railway.Profile.PlatformStops", RailProfileTests::platformStops);
	runner.add(U"Railway.Profile.PlatformApproach", RailProfileTests::platformApproach);
	runner.add(U"Railway.Profile.StopEventTracks", RailProfileTests::stopEventTracks);
	runner.add(U"Railway.Profile.Storage", RailProfileTests::storage);
	runner.add(U"Railway.Profile.PanelGpu", RailProfileTests::panel);
#if SIV3D_PLATFORM(WINDOWS)
	runner.add(U"Railway.Profile.SurfaceGpu", RailProfileTests::surface);
#endif
	runner.add(U"Railway.DefaultDailyTimetable", [](TestContext& context)
	{
		auto network = sampleNetwork(); const auto& schedule = network.schedules().front();
		context.expect(!schedule.name.isEmpty() && RailTimetable::validate(network, schedule).isEmpty(), U"Generated rail connections receive a named and runnable default timetable");
		context.expect(schedule.headwaySec >= RailTimetable::journeySeconds(network, schedule), U"The default interval accommodates the measured route length and dwell");
		context.expectEqual(RailTimetable::departures(schedule, 0).size(), size_t{5}, U"A daily service has a useful next-departure preview");
		TrainManager manager; manager.init(&network); manager.update(0, 0);
		context.expect(manager.trains().isEmpty(), U"Paused new games do not dispatch trains");
		manager.update(.1, .1); context.expectEqual(manager.trains().size(), size_t{1}, U"The 08:00 default starts when the new game runs");
		context.expectNear(*RailTimetable::nextDeparture(network.schedules().front(), 1), schedule.headwaySec, .001, U"A frame-late departure does not shift subsequent clock times");
	});
	runner.add(U"Railway.OvernightAndNoDepartureBacklog", [](TestContext& context)
	{
		TrainSchedule schedule; schedule.firstDepartureMinute = 22 * 60; schedule.lastDepartureMinute = 2 * 60; schedule.headwaySec = 60;
		context.expect(!RailTimetable::dueDeparture(schedule, 0), U"An overnight service waits during the daytime");
		context.expectNear(*RailTimetable::nextDeparture(schedule, 0), 14 * 60, .001, U"22:00 uses the same 24-minute day as the game clock");
		context.expect(RailTimetable::dueDeparture(schedule, 16 * 60 + .2).has_value(), U"The previous day's service continues after midnight");
		schedule.lastSpawnAt = 16 * 60 + .2;
		context.expectNear(*RailTimetable::nextDeparture(schedule, 16 * 60 + .3), 17 * 60, .001, U"Midnight dispatch still keeps the hourly timetable anchored");
		context.expect(!RailTimetable::dueDeparture(schedule, 19 * 60), U"After the service window closes, missed trains do not spawn in a burst");
		context.expectNear(*RailTimetable::nextDeparture(schedule, 19 * 60), 38 * 60, .001, U"The next service restarts at 22:00 the following day");
		schedule.enabled = false; context.expect(!RailTimetable::nextDeparture(schedule, 38 * 60), U"Disabled service has no departure");
		context.expect(!RailTimetable::parseTime(U"24:10") && !RailTimetable::parseTime(U"8:80") && RailTimetable::parseTime(U"08:30") == Optional<int>{510}, U"Clock entry validates hours and minutes");
		context.expect(RailTimetable::parseTime(U"09:09")==Optional<int>{549},U"Leading zeroes never turn decimal clock entries into octal values");
		schedule.enabled=true; schedule.lastSpawnAt=-9999;
		context.expect(RailTimetable::dueDeparture(schedule,18*60+.3).has_value(),U"The final departure is not lost when a frame crosses its exact time");
	});
	runner.add(U"Railway.LiveEditKeepsCurrentService", [](TestContext& context)
	{
		auto network = sampleNetwork(); auto& original = network.schedules().front();
		original.stops = {{0,1},{1,2},{2,3}}; original.headwaySec = 1;
		TrainManager manager; manager.init(&network); manager.update(.1, 0);
		context.expectEqual(manager.trains().size(), size_t{1}, U"An editable service starts");
		TrainTimetableEditor editor; editor.select(original);
		editor.stops.remove_at(1); editor.interval.text = U"60"; editor.enabled = false;
		context.expect(editor.apply(network), U"The user can remove an intermediate stop and suspend future services");
		context.expectEqual(manager.trains().front().serviceStops.size(), size_t{3}, U"A launched train keeps its own stop list after editing");
		bool stoppedAtMiddle = false;
		for (int frame = 1; frame < 1400; ++frame)
		{
			manager.update(.1, frame * .1);
			if (!manager.trains().isEmpty())
			{
				const auto& train = manager.trains().front();
				stoppedAtMiddle |= train.state == TrainState::WaitingStation && train.nextStopIdx == 1;
			}
		}
		context.expect(stoppedAtMiddle && manager.trains().isEmpty(), U"Suspending a line lets its train serve the original intermediate stop and finish");
		for (const auto& edge : network.edges()) { context.expect(edge.occupiedBy < 0, U"Completing the old service releases the route"); }
		context.expectEqual(network.schedules().front().stops.size(), size_t{2}, U"Next departures use the edited stop list");
	});
	runner.add(U"Railway.InvalidEditsAreAtomic", [](TestContext& context)
	{
		auto network = sampleNetwork(); const auto original = network.saveState().formatMinimum();
		TrainTimetableEditor editor; editor.select(network.schedules().front());
		editor.interval.text = U"nan"; context.expect(!editor.apply(network), U"Nonfinite intervals are rejected");
		editor.interval.text = U"1441"; context.expect(!editor.apply(network), U"A daily timetable rejects intervals longer than a day");
		editor.interval.text = U"60"; editor.stops[1].station = editor.stops[0].station;
		context.expect(!editor.apply(network), U"Repeating the same station is rejected");
		context.expect(network.saveState().formatMinimum() == original, U"Invalid edits never modify the live railway");
		TrainSchedule backtrack = network.schedules().front(); backtrack.stops = {{0,1},{2,1},{1,1}};
		context.expect(!RailTimetable::validate(network, backtrack).isEmpty(), U"Intermediate turnbacks that would reserve the same track twice are rejected");
		const int remote = network.addStation({2000,20,200}, U"未接続"); backtrack.stops = {{0,1},{remote,1}};
		context.expect(!RailTimetable::validate(network, backtrack).isEmpty(), U"Disconnected stations provide an error before applying");
	});
	runner.add(U"Railway.GeneratedLocalThroughService", [](TestContext& context)
	{
		TrainNetwork network;
		const int a = network.addStation({0,20,0},U"西");
		const int b = network.addStation({500,20,0},U"中央");
		const int c = network.addStation({1000,20,0},U"東");
		const int branch = network.addStation({900,20,300},U"支線");
		network.addEdge(a,b,{150,20,0},{350,20,0});
		const int second = network.addEdge(b,c,{650,20,0},{850,20,0});
		network.addEdge(b,branch,{630,20,0},{760,20,280});

		const auto services = RailTimetable::makeLocalServices(network,{{b,c},{a,b}});
		context.expectEqual(services.size(),size_t{1},U"連続する2区間を1路線にまとめる");
		if (services.size()!=1 || services.front().stops.size()!=3) { return; }
		network.addSchedule(services.front());
		TrainManager manager;
		manager.init(&network);
		bool continued = false;
		const double start = RailTimetable::nextDeparture(services.front(),0).value_or(0);
		for (int tick=0;tick<320;++tick)
		{
			manager.update(.25,start+tick*.25);
			continued |= manager.trains().any([&](const Train& train)
			{
				return train.id==0 && train.currentEdge==second && train.nextStopIdx==2;
			});
		}
		context.expect(continued,U"中央駅に停車した最初の列車がそのまま東へ進む");
		context.expectEqual(RailTimetable::makeLocalServices(network,{{a,b},{b,c},{b,branch}}).size(),size_t{3},U"分岐で区切る");
		context.expectEqual(RailTimetable::makeLocalServices(network,{{b,c},{b,branch}}).size(),size_t{2},U"同じ側への折返しで区切る");
	});
	runner.add(U"Railway.ThroughJunctionDirection", [](TestContext& context)
	{
		TrainNetwork network;
		const int a = network.addStation({0, 20, 0}, U"西"), hub = network.addStation({500, 20, 0}, U"分岐");
		const int b = network.addStation({1000, 20, 0}, U"東"), c = network.addStation({900, 20, 300}, U"支線");
		network.addEdge(a, hub, {150, 20, 0}, {350, 20, 0});
		network.addEdge(b, hub, {850, 20, 0}, {650, 20, 0});
		network.addEdge(hub, c, {650, 20, 0}, {750, 20, 300});
		auto schedule = RailTimetable::makeDefault(network, b, c);
		context.expect(!RailTimetable::validate(network, schedule).isEmpty(), U"通過駅の同一端で別の線に折り返さない");
		schedule.stops = {{b, 0}, {hub, 1}, {c, 0}};
		context.expect(RailTimetable::route(network, schedule).isEmpty() && !RailTimetable::validate(network, schedule).isEmpty(),
			U"停車を挟んでも同じ側への折り返しを検出する");
		schedule.stops.front().stationNodeId = a;
		context.expect(RailTimetable::validate(network, schedule).isEmpty(), U"反対端から支線へ進入して終点で折り返せる");
		network.getNode(hub)->type = TrackNodeType::Joint;
		context.expect(!RailTimetable::validate(network, RailTimetable::makeDefault(network, b, c)).isEmpty(), U"駅間の分岐でも折り返さない");
	});
	runner.add(U"Railway.ReturnOnlyReversal", [](TestContext& context)
	{
		TrainNetwork network;
		const int a = network.addStation({0, 20, 0}, U"西"), b = network.addStation({800, 20, 0}, U"東");
		const int joint = network.addNode({1200, 20, 0});
		const int outward = network.addEdge(a, b, {200, 20, 0}, {600, 20, 0});
		network.getEdge(outward)->lanes.front().bidirectional = false;
		network.addEdge(b, joint, {920, 20, 0}, {1050, 20, 0});
		network.addEdge(joint, a, {950, 20, 0}, {250, 20, 0});
		const auto schedule = RailTimetable::makeDefault(network, a, b);
		context.expect(!network.findRoute(b, a).isEmpty() && !RailTimetable::route(network, schedule).isEmpty(),
			U"往路は直進、復路は接続だけなら成立する");
		context.expect(RailTimetable::route(network, schedule, true).isEmpty() && !RailTimetable::validate(network, schedule).isEmpty(),
			U"復路だけが折り返すダイヤも拒否する");
	});
	runner.add(U"Railway.LongOutsideService", [](TestContext& context)
	{
		TrainNetwork network;
		Array<int> stations;
		constexpr int kStations = 16, kSpacing = 1000;
		for (int i = 0; i < kStations; ++i)
		{
			const double x = i * kSpacing;
			stations << network.addStation({x, 20, 0}, Format(i));
			if (i > 0) { network.addEdge(stations[i - 1], stations[i], {x - 700, 20, 0}, {x - 300, 20, 0}, 80, true); }
		}
		network.getNode(stations.front())->stationKind = network.getNode(stations.back())->stationKind = StationKind::Portal;
		const auto schedule = RailTimetable::makeOutside(network, stations);
		context.expect(schedule && schedule->stops.size() == RailTimetable::kMaximumStops, U"編集上限内で直通する");
		if (!schedule || schedule->stops.size() < 4) { return; }
		const auto& stops = schedule->stops;
		context.expect(stops.front().stationNodeId == stations.front() && stops.back().stationNodeId == stations.back()
			&& stops[1].stationNodeId == stations[1] && stops[stops.size() - 2].stationNodeId == stations[stations.size() - 2],
			U"両方の発着点と最初・最後の旅客駅を保持する");
		for (const bool reverse : {false, true})
		{
			context.expectEqual(RailTimetable::route(network, *schedule, reverse).size(), stations.size() - 1, U"通過駅の線路も含め全区間を走る");
		}
	});
	runner.add(U"Railway.ThroughTrunkAtBranch", [](TestContext& context)
	{
		// 最遠の1と2は、分岐駅0の同じ端へ入る。3だけが反対端、4は別地域。
		RailThroughService::Connections links(5);
		links[0][0] << RailThroughService::End{1, 1} << RailThroughService::End{2, 0};
		links[0][1] << RailThroughService::End{3, 0};
		links[1][1] << RailThroughService::End{0, 0};
		links[2][0] << RailThroughService::End{0, 0};
		links[3][0] << RailThroughService::End{0, 1};
		const auto candidates = RailThroughService::trunks(links, {{0, 0}, {10000, 0}, {-9000, 0}, {0, 3000}, {50000, 0}});
		context.expect(!candidates.isEmpty() && candidates.front().stations.size() == 3 && candidates.front().stations.contains(3),
			U"分岐駅から反対端へ通り抜ける最長の幹線を優先する");
		for (const auto& path : candidates)
		{
			context.expect(!path.stations.contains(4) && !(path.stations.contains(1) && path.stations.contains(2)),
				U"別地域や分岐の同じ側へ直通しない");
		}
	});
	runner.add(U"Railway.TrackAndTimetableSaveRestore", [](TestContext& context)
	{
		auto network = sampleNetwork(); TrainTimetableEditor editor; editor.select(network.schedules().front());
		editor.name.text = U"山あい線"; editor.first.text = U"06:30"; editor.last.text = U"00:30";
		editor.interval.text = U"90"; editor.type = TrainType::Express; editor.stops.insert(editor.stops.begin()+1, {1,TextEditState{U"4"}});
		context.expect(editor.apply(network), U"A custom named overnight line is accepted");
		network.getEdge(0)->occupiedBy = 9;
		context.expect(network.saveState().save(U"TestResults/railway.json"), U"The railway snapshot writes to disk");
		TrainNetwork restored; const bool loaded = restored.restoreState(JSON::Load(U"TestResults/railway.json"));
		context.expect(loaded, U"User-built tracks and edited timetable restore together"); if (!loaded) { return; }
		context.expect(restored.saveState().formatMinimum() == network.saveState().formatMinimum(), U"Names, graph geometry, stop order and dispatch state round-trip exactly");
		context.expect(restored.getEdge(0)->occupiedBy < 0, U"Transient occupancy is not resurrected without a train");
		JSON bad = network.saveState(); bad[U"edges"][0][U"a"] = 9999;
		const auto prior = restored.saveState().formatMinimum();
		context.expect(!restored.restoreState(bad) && restored.saveState().formatMinimum() == prior, U"Invalid saved links leave the current railway intact");
	});
	runner.add(U"Railway.EditorVisualReview", [](TestContext& context)
	{
		auto network = sampleNetwork(); TrainManager manager; manager.init(&network);
		const Font font{FontMethod::MSDF,14}, bold{FontMethod::MSDF,14,Typeface::Bold};
		TrainTimetableEditor editor; editor.select(network.schedules().front());
		for (int variant = 0; variant < 3; ++variant)
		{
			if (variant == 1) { editor.interval.text = U"invalid"; }
			if (variant == 2)
			{
				editor.select(network.schedules().front());
				for (int i = 0; i < 10; ++i) { editor.stops << TrainTimetableEditor::StopRow{1,TextEditState{U"2"}}; }
			}
			RenderTexture target{Size{TrainTimetableEditor::kWidth,1100}};
			{
				const ScopedRenderTarget2D scope{target.clear(ColorF{.055,.075,.09})};
				editor.draw(font,bold,network,manager,0);
			}
			Graphics2D::Flush(); Image image; target.readAsImage(image);
			context.expect(image.save(U"Screenshot/rail_timetable_{}.png"_fmt(variant)), U"The production editor is rendered locally before main-game integration");
			int contrast = 0;
			for (const auto& pixel : image) { contrast += pixel.r > 100 || pixel.g > 100 || pixel.b > 100; }
			context.expect(contrast > 14000 && editor.contentHeight() < image.height(), U"Controls and validation text render with visible contrast within the scrollable content bounds");
		}
		GameInput::textInput = &editor.name; editor.name.active = true;
		context.expect(GameInput::keyboardBlocked(), U"Timetable text owns WASD and all global shortcut input");
		editor.select(network.schedules().front());
		context.expect(GameInput::textInput == nullptr, U"Switching drafts releases focus before replacing text fields");
		context.expect(font(U"現実24分で1日。終発が早い場合は翌日です").region().w < TrainTimetableEditor::kWidth-16, U"Time-scale guidance fits the panel");
	});
	runner.add(U"Railway.StationDepotGeometryAndStorage", [](TestContext& context)
	{
		World world; world.reserveChunks(); world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		Grid<float> height(HEIGHT_CELLS+1,HEIGHT_CELLS+1,10);
		world.installChunkDirect({0,0},HeightMapResult{height,10,10});
		auto network = sampleNetwork(); RoadNetwork roads; String error;
		const auto originalRoute = network.findRoute(0,2);
		context.expect(RailDepotBuilder::add(network,world,roads,0,error), U"A terminal station gains a connected depot on suitable empty land");
		context.expectEqual(network.depots().size(),size_t{1},U"Exactly one depot is created");
		if (network.depots().isEmpty()) { return; }
		context.expect(network.findRoute(0,2)==originalRoute,U"A depot siding cannot divert a passenger route");
		const auto before = network.saveState().formatMinimum();
		context.expect(!RailDepotBuilder::add(network,world,roads,0,error) && before==network.saveState().formatMinimum(),U"A second depot at the same station is rejected atomically");
		TrainNetwork restored; context.expect(restored.restoreState(network.saveState()),U"Depot throat, sidings and name survive saving");
		const auto parked = RailFacilities::parkedTrains(restored);
		context.expectEqual(parked.size(),size_t{2},U"Both sidings contain parked Japanese EMU formations");
		for (const auto& train : parked)
		{
			const auto profile = TrainConsist::profile(train.type);
			for (int car=0;car<profile.cars;++car)
			{
				context.expect(TrainConsist::behind(train,restored,(car+.5f)*20-6.75f).has_value()
					&& TrainConsist::behind(train,restored,(car+.5f)*20+6.75f).has_value(),U"Every parked bogie is on a real siding");
			}
		}
		for (const auto geometry : {RailFacilities::station(network,world,0),RailFacilities::depot(network,world,network.depots().front())})
		{
			size_t triangles=0;
			for (const auto& mesh : geometry.parts)
			{
				triangles+=mesh.indices.size();
				for (const auto& vertex : mesh.vertices)
				{
					context.expect(std::isfinite(vertex.pos.x) && std::isfinite(vertex.pos.y) && std::isfinite(vertex.pos.z)
						&& vertex.normal.lengthSq()>.9,U"Facility mesh vertices and face normals are finite");
				}
			}
			context.expect(triangles>200 && !geometry.signs.isEmpty(),U"Stations and depots have detailed solid geometry and actual names");
		}
		const auto station = RailFacilities::station(network,world,0);
		// The straight fixture runs along +X. All platform geometry must remain outside the 3.1m car width.
		for (const auto& vertex : station.parts[RailFacilities::Tactile].vertices)
		{
			context.expect(Abs(vertex.pos.z-200)>1.75,U"Tactile strips and platform edges stay outside the train body envelope");
		}
		ParcelRoadIndex sites{roads}; sites.addRailway(network);
		const auto yard = RailwaySite::depotFrame(network,network.depots().front());
		const Vec3 shed = yard->point(4,0,70);
		context.expect(sites.overlaps(ParcelGeometry::footprint({shed.x,shed.z},3,0)),U"The full depot site is reserved against procedural houses and new zoning");
	});
	runner.add(U"Railway.PlazaReservation", [](TestContext& context)
	{
		World world; world.reserveChunks(); world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		world.installChunkDirect({0,0},{Grid<float>(65,65,10),10,10});
		const auto countEdges = [](const RoadNetwork& roads) { int count = 0; for (const auto& edge : roads.edges()) { count += edge.id >= 0; } return count; };
		for (const int lanes : {2,4})
		{
			auto network = sampleNetwork(); network.getNode(0)->stationKind = StationKind::Terminal;
			const auto frame = *RailwaySite::stationFrame(network,0);
			// 駅の出口側を囲む環状の道と、広場の予定地を横切る道。
			RoadNetwork roads;
			const auto node = [&](double x,double z) { Vec3 p = frame.point(x,0,z); p.y = 10; return roads.addNode(p); };
			const auto street = [&](int from,int to,int count)
			{
				const Vec3 a = roads.getNode(from)->position, b = roads.getNode(to)->position;
				const int id = *roads.addEdge(from,to,a.lerp(b,1.0/3),a.lerp(b,2.0/3),RoadType::LocalRoad,count);
				roads.getEdge(id)->edgeState = EdgeState::Existing; return id;
			};
			const int a = node(-20,-20), b = node(-20,150), c = node(-85,150), d = node(-85,-20), west = node(-36,-20), east = node(-36,150);
			for (const auto& [from,to] : {std::pair{a,b},{b,east},{east,c},{c,d},{d,west},{west,a}}) { street(from,to,2); }
			const int crossing = street(west,east,lanes);
			const int before = countEdges(roads);
			const int reserved = RailwaySite::reserveForecourts(network,world,roads);
			const int after = countEdges(roads);
			if (lanes == 4)
			{
				context.expect(reserved == 0 && after == before,U"A four-lane street is never cut for a plaza");
				continue;
			}
			context.expect(reserved == 1 && !roads.getEdge(crossing) && after < before,U"The street across the plaza is removed");
			HashSet<int> reached{c}; Array<int> pending{c};
			while (!pending.isEmpty())
			{
				const int current = pending.back(); pending.pop_back();
				for (const auto& attachment : roads.getNode(current)->attachments)
				{
					const auto* edge = roads.getEdge(attachment.edgeId); const int next = edge->nodeA == current ? edge->nodeB : edge->nodeA;
					if (reached.insert(next).second) { pending << next; }
				}
			}
			for (const auto& remaining : roads.nodes()) { context.expect(remaining.id < 0 || reached.contains(remaining.id),U"The remaining streets stay connected"); }
			RailwaySite::prepareForecourts(network,world,roads);
			const auto& forecourt = network.getNode(0)->forecourt;
			context.expect(forecourt && RailwaySite::hasTransitCircle(*forecourt),U"The main station gets a plaza with a bus and taxi circle");
			if (forecourt)
			{
				context.expect(!ParcelRoadIndex{roads,false,false}.overlaps(RailwaySite::forecourtFootprint(frame,*forecourt)),U"No street remains under the plaza");
				const auto geometry = RailFacilities::station(network,world,0);
				context.expect(!geometry.parts[RailFacilities::Asphalt].indices.isEmpty(),U"ロータリーには車道舗装がある");
			}
		}
	});
	runner.add(U"Railway.StationHeightIsOptimised", [](TestContext& context)
	{
		// 駅の先の縦断の費用は、道路をまたぐ必要がなければ低いほど安く、またぐなら道路の上に必要な高さで最も安い。
		const auto cheapest = [](bool street)
		{
			Array<RailCostProfile::Sample> samples;
			for (int i = 0; i <= 30; ++i)
			{
				RailCostProfile::Sample sample{{i * 20.0,0},10,i <= 5 ? 10.5 : -40,60};
				if (street && i == 3) { sample.roadClearance = 17.6; sample.underpass = 0; }
				samples << sample;
			}
			const auto costs = RailCostProfile::costsByStartHeight(samples,6,none,.02);
			return *std::min_element(costs.begin(),costs.end(),[](const auto& a,const auto& b) { return a.second < b.second; });
		};
		context.expect(cheapest(false).first <= 11,U"Without anything to cross the station stays on the ground");
		const double over = cheapest(true).first;
		context.expect(over >= 17.6 && over <= 18.5,U"A street under the platform raises the station only as far as it must");
		World world; world.reserveChunks(); world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		for (int z = 0; z < 12; ++z) { for (int x = 0; x < 12; ++x) { world.installChunkDirect({x,z},{Grid<float>(65,65,10),10,10}); } }
		const auto town = [](Vec2 center,StringView name)
		{
			MapGenerator::Settlement result; result.center = center; result.name = name; result.gridAxisX = {1,0}; result.gridAxisZ = {0,1};
			result.plan = UrbanMorphology::makePlan(UrbanMorphology::Origin::Castle,0,{},42,true); return result;
		};
		TrainNetwork network; RailwayAlignment::generate(network,world,{town({3000,6000},U"西"),town({9000,6000},U"東")});
		int stations = 0;
		for (const auto& node : network.nodes())
		{
			if (!node.isPassengerStation() || node.stationKind == StationKind::Underground) { continue; }
			++stations; context.expect(node.position.y >= 10 && node.position.y < 20,U"No station is raised without a reason: {:.1f}"_fmt(node.position.y));
		}
		context.expect(stations >= 2,U"Both towns have stations");
	});
	runner.add(U"Railway.ConcourseUnderTracks", [](TestContext& context)
	{
		World world; world.reserveChunks(); world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		world.installChunkDirect({0,0},{Grid<float>(65,65,10),10,10});
		auto network = sampleNetwork(); network.getNode(0)->stationKind = StationKind::Terminal;
		const auto frame = *RailwaySite::stationFrame(network,0);
		context.expect(frame.origin.y - 10 >= 6,U"The fixture is an elevated station");
		RoadNetwork roads;
		Vec3 a = frame.point(-60,0,40), b = frame.point(60,0,40); a.y = b.y = 10;
		const int street = *roads.addEdge(roads.addNode(a),roads.addNode(b),a.lerp(b,1.0/3),a.lerp(b,2.0/3),RoadType::LocalRoad,2);
		roads.getEdge(street)->edgeState = EdgeState::Existing;
		context.expect(RailwaySite::prepareConcourses(network,world,roads) >= 1 && network.getNode(0)->concourse,U"The space under the platforms becomes the station building");
		if (!network.getNode(0)->concourse) { return; }
		const auto& concourse = *network.getNode(0)->concourse;
		const ParcelRoadIndex streets{roads,false,false};
		context.expect(concourse.spans.size() == 2,U"The building is split where a street passes under the station");
		for (const Vec2 span : concourse.spans)
		{
			context.expect(!streets.overlaps(RailwaySite::rectangle(frame,concourse.left,concourse.right,span.x,span.y)),U"The street stays open");
		}
		double highest = -Math::Inf;
		for (const auto& part : RailFacilities::station(network,world,0).parts) { for (const auto& vertex : part.vertices) { highest = Max(highest,static_cast<double>(vertex.pos.y)); } }
		context.expect(highest < frame.origin.y + 6,U"Nothing is stacked above the platform roofs");
		TrainNetwork restored;
		context.expect(restored.restoreState(network.saveState()) && restored.getNode(0)->concourse && restored.getNode(0)->concourse->spans == concourse.spans
			&& restored.getNode(0)->concourse->yards == concourse.yards,U"The station building is saved with the station");
	});
	runner.add(U"Railway.BuildingsAboveDeepTunnel", [](TestContext& context)
	{
		World world; world.reserveChunks(); world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		world.installChunkDirect({0,0},{Grid<float>(65,65,50),50,50});
		for (const double depth : {40.0,3.0})
		{
			TrainNetwork network; const Vec3 a{100,50-depth,200}, b{300,50-depth,200};
			network.addEdge(network.addNode(a),network.addNode(b),a.lerp(b,1.0/3),a.lerp(b,2.0/3));
			const auto home = ParcelGeometry::footprint({200,200},5,0);
			ParcelRoadIndex anywhere{RoadNetwork{}}; anywhere.addRailway(network);
			ParcelRoadIndex surface{RoadNetwork{}}; surface.addRailway(network,&world);
			context.expect(anywhere.overlaps(home),U"The track reserves its corridor when the ground is unknown");
			context.expect(surface.overlaps(home) == (depth < 10),U"Only a track with thin cover keeps the land above it empty");
		}
	});
	runner.add(U"Railway.ForecourtGroundAccessAndStorage", [](TestContext& context)
	{
		World world; world.reserveChunks(); world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		world.installChunkDirect({0,0},{Grid<float>(65,65,10),10,10});
		auto network = sampleNetwork(); RoadNetwork roads;
		const Vec3 a{80,10,250}, b{280,10,250};
		const int first = roads.addNode(a), last = roads.addNode(b);
		roads.addEdge(first,last,a.lerp(b,1.0/3),a.lerp(b,2.0/3),RoadType::LocalRoad,2);
		for (const auto& edge : roads.edges()) { roads.getEdge(edge.id)->edgeState = EdgeState::Existing; }
		network.getNode(0)->stationKind = StationKind::Terminal;
		RailwaySite::prepareForecourts(network,world,roads);
		const auto* station = network.getNode(0);
		context.expect(station->forecourt.has_value() && station->entrance.has_value(),U"A ground-level plaza connects the elevated station stairs to an existing street");
		if (!station->forecourt) { return; }
		const auto& site = *station->forecourt; const auto frame = *RailwaySite::stationFrame(network,0);
		context.expectNear(site.origin.y,10,.001,U"The plaza stays on the actual ground rather than the rail elevation");
		const ParcelRoadIndex roadSites{roads,false,false};
		context.expect(!roadSites.overlaps(RailwaySite::forecourtFootprint(frame,site)),U"The forecourt shrinks to fit clear land without covering the street");
		ParcelRoadIndex reserved{roads}; reserved.addRailway(network);
		const Vec3 center = site.origin + frame.right * (4 - site.size.x * .5) + frame.along * (site.size.y * .5);
		context.expect(reserved.overlaps(ParcelGeometry::footprint({center.x,center.z},1,0)),U"Homes and farm tracks cannot occupy the plaza");
		const auto geometry = RailFacilities::station(network,world,0);
		// 道路に隣接したこの小広場は歩行者用。車道につながらないロータリーを描かない。
		context.expect(!RailwaySite::hasTransitCircle(site) && geometry.parts[RailFacilities::Asphalt].indices.isEmpty(),
			U"歩道から入る小さな駅前広場に孤立した車道がない");
		for (const auto material : {RailFacilities::Paving,RailFacilities::Greenery})
		{
			context.expect(!geometry.parts[material].indices.isEmpty(),U"駅前広場の舗装と待合の植栽がある");
			for (const auto& vertex : geometry.parts[material].vertices)
			{
				context.expect(std::isfinite(vertex.pos.y) && vertex.pos.y >= 9.9 && vertex.pos.y <= (material == RailFacilities::Greenery ? 17.0 : 10.8),U"Forecourt surfaces are supported on the ground");
			}
		}
		int upperFaces = 0;
		for (const auto& vertex : geometry.parts[RailFacilities::Paving].vertices)
		{
			upperFaces += vertex.normal.y > .9;
		}
		context.expect(upperFaces > 20,U"The plaza's exposed pavement faces upward for GPU culling and lighting");
		PedestrianNetwork walking; BuildingAccessIndex access;
		walking.rebuild(world,roads,access,network);
		const auto plazaNode = walking.nearestNode(center,1), doorway = walking.nearestNode(site.origin,1);
		context.expect(plazaNode && doorway && walking.route(*plazaNode,*doorway,100).has_value(),U"Pedestrians actually traverse the plaza to reach the station doorway");
		const auto state = network.saveState(); TrainNetwork restored;
		context.expect(restored.restoreState(state) && restored.saveState().formatMinimum() == state.formatMinimum(),U"Forecourt dimensions, doorway and street access round-trip exactly");
		JSON invalid = state; invalid[U"nodes"][0][U"forecourt"][U"size"] = Array<double>{-1,24};
		context.expect(!restored.restoreState(invalid) && restored.saveState().formatMinimum() == state.formatMinimum(),U"Invalid forecourt dimensions fail atomically");
		const JSON legacy = sampleNetwork().saveState();
		TrainNetwork old;
		context.expect(old.restoreState(legacy) && !old.getNode(0)->forecourt,U"Existing saves without forecourts remain readable");
	});
	runner.add(U"Railway.DepotRejectsRoadAndTerrain", [](TestContext& context)
	{
		for (int variant=0;variant<2;++variant)
		{
			World world; world.reserveChunks(); world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
			const float ground = variant==0 ? 10.0f : 50.0f;
			Grid<float> height(HEIGHT_CELLS+1,HEIGHT_CELLS+1,ground); world.installChunkDirect({0,0},HeightMapResult{height,ground,ground});
			auto network=sampleNetwork(); RoadNetwork roads;
			if (variant==0)
			{
				for (int x=160;x<=720;x+=40)
				{
					const int a=roads.addNode({static_cast<double>(x),10,110}),b=roads.addNode({static_cast<double>(x),10,195});
					roads.addEdge(a,b,{static_cast<double>(x),10,138},{static_cast<double>(x),10,168},RoadType::LocalRoad,2);
				}
			}
			const auto original=network.saveState().formatMinimum(); String error;
			context.expect(!RailDepotBuilder::add(network,world,roads,0,error) && !error.isEmpty()
				&& network.saveState().formatMinimum()==original,U"Road or terrain conflicts leave no partial track or station mutations");
		}
	});
	runner.add(U"Railway.TerminalIslandStops",StationTerminalTests::islandStops);
	runner.add(U"Railway.TerminalClearanceAndAccess",StationTerminalTests::terminals);
	runner.add(U"Railway.TerminalSiteAndTaper",StationTerminalTests::limits);
	runner.add(U"Railway.TerminalReservedPlatforms",StationTerminalTests::reservedPlatforms);
	runner.add(U"Railway.TerminalReleasedPlatforms",StationTerminalTests::releasedPlatforms);
	runner.add(U"Railway.SubwayGenerationAndService",StationTerminalTests::subway);
	runner.add(U"Railway.LevelCrossing",[](TestContext& context)
	{
		World world;
		StationTerminalTests::flatLand(world);
		TrainNetwork network;
		auto& roads=network.infrastructure();
		const int road=StationTerminalTests::street(roads,{450,20,350},{450,20,650});
		const int a=network.addNode({250,20,500}), b=network.addNode({650,20,500});
		const int rail=network.addEdge(a,b,{380,20,500},{520,20,500},60,false);
		network.getEdge(rail)->useElevation=true;
		network.synchronize();
		context.expect(roads.levelCrossings.isEmpty(),U"高架は除外");
		network.getEdge(rail)->useElevation=false;
		context.expect(!roads.resolveIntersections(),U"道路と線路のノードを分離");
		network.synchronize();
		if (roads.levelCrossings.size()!=1) { context.expect(false,U"単線と生活道路の地上交差を検出"); return; }
		auto& gate=roads.levelCrossings.front();
		TrainManager trains;
		trains.init(&network);
		Train train;
		train.routeEdges={rail};
		train.currentEdge=rail;
		train.arcPos=100;
		train.speed=12;
		trains.addTrain(train);
		const auto graph=SimGraph::build(roads);
		VehicleManager cars;
		cars.init(graph,roads);
		cars.spawnOnEdge(road,graph,VehicleType::PassengerCar,road);
		if (cars.vehicles().isEmpty()) { context.expect(false,U"踏切に接近する車"); return; }
		auto& car=const_cast<Vehicle&>(cars.vehicles().front());
		const bool forward=roads.getEdge(road)->lanes[car.currentLane].dir==LaneDir::Forward;
		car.arcPos=gate.roadArc+(forward ? -22.f : 22.f);
		car.speed=6;
		car.routeRequested=true;
		gate.occupied=true;
		for (int i=0;i<100;++i)
		{
			trains.update(.1,i*.1);
			cars.update(.1,i*.1,graph,roads,{});
		}
		context.expect(gate.arm()==1 && !trains.trains().isEmpty() && trains.trains().front().arcPos<=190.01,
			U"残留中は列車が手前で待機");
		context.expect(!cars.vehicles().isEmpty() && cars.vehicles().front().speed<.5
			&& (gate.roadArc-cars.vehicles().front().arcPos)*(forward ? 1 : -1)>5.5,U"車が遮断機の手前で停止");
		gate.occupied=false;
		trains.update(7,10);
		context.expect(gate.closed() && !trains.trains().isEmpty() && trains.trains().front().arcPos>gate.railArc,U"列車通過中は遮断を維持");
		const Vec3 from=gate.center-gate.along*12, to=gate.center+gate.along*12;
		context.expect(Abs(gate.walk(from,to,24)-7)<.01 && gate.walk(gate.center,to,12)==12,U"歩行者は手前で待ち残留者は退出");
		RegisterAssets();
		const FilePath directory=FileSystem::CurrentDirectory();
		struct RestorePath { FilePath value; ~RestorePath(){ FileSystem::ChangeCurrentDirectory(value); } } restore{directory};
		FileSystem::ChangeCurrentDirectory(directory+U"../../App/");
		RoadRenderer renderer;
		context.expect(renderer.loadAssets(),U"道路素材");
		renderer.setCacheBuildBudget(Math::Inf);
		TrainRenderer tracks;
		const Size size{1280,720};
		const RenderTexture target{size,TextureFormat::R8G8B8A8_Unorm_SRGB,HasDepth::Yes};
		for (int view=0;view<2;++view)
		{
			const Vec3 eye=gate.center-gate.along*12+Vec3{0,1.65,0};
			const BasicCamera3D camera{size,58_deg,eye,gate.center+Vec3{0,1.55,0}};
			for (int pass=0;pass<3;++pass)
			{
				tracks.prepareFacilityTextures();
				{
					const ScopedRenderTarget3D scope{target.clear(ColorF{.50,.69,.85})};
					const ScopedRenderStates3D states{DepthStencilState::DepthTestWrite,RasterizerState::SolidCullBack};
					Graphics3D::SetCameraTransform(camera);
					Graphics3D::SetGlobalAmbientColor(ColorF{.65});
					Graphics3D::SetSunDirection(Vec3{-1,2,1}.normalized());
					Box{450,19.48,500,600,1,500}.draw(ColorF{.19,.28,.09});
					renderer.render(roads,world,ViewFrustum{camera,24000},eye);
					tracks.renderTracks(network,world,eye,roads);
					tracks.renderTrains(trains.trains(),network,eye);
				}
				Graphics3D::Flush();
			}
			Image pixels;
			target.readAsImage(pixels);
			context.expect(pixels.save(directory+U"Screenshot/crossing_{}.png"_fmt(view)),U"地上視点");
			if (view==0)
			{
				trains.update(20,17);
				context.expect(!gate.closed() && gate.walk(from,to,24)==24,U"車尾通過後に開放");
				for (int i=0;i<65;++i) { cars.update(.1,30+i*.1,graph,roads,{}); }
				context.expect(!cars.vehicles().isEmpty() && (cars.vehicles().front().arcPos-gate.roadArc)*(forward ? 1 : -1)>0,U"車が再発進して踏切を通過");
			}
		}
	});
	runner.add(U"Railway.TerminalComparisonGpuReview",[](TestContext& context)
	{
		RegisterAssets();
		const FilePath directory = FileSystem::CurrentDirectory();
		struct RestoreDirectory { FilePath path; ~RestoreDirectory() { FileSystem::ChangeCurrentDirectory(path); } } restore{directory};
		FileSystem::ChangeCurrentDirectory(directory+U"../../App/");
		World world;
		StationTerminalTests::flatLand(world);
		const Size size{1440,900};
		const RenderTexture target{size,TextureFormat::R8G8B8A8_Unorm_SRGB,HasDepth::Yes};
		for (const int kind : {0,1,2})
		{
			const bool elevated = kind==1;
			TrainNetwork network;
			auto& roads = network.infrastructure();
			const int id = kind==2 ? StationTerminalTests::islandLine(network,world,false,true) : StationTerminalTests::terminal(network,elevated,2);
			if (id<0) { context.expect(false,U"駅の取付線を生成"); return; }
			if (kind!=2) { StationTerminalTests::street(roads,{350,20,565},{750,20,565}); }
			RailwaySite::prepareConcourses(network,world,roads);
			RailwaySite::prepareForecourts(network,world,roads);
			const auto& node = *network.getNode(id);
			context.expect(node.concourse.has_value()==elevated && node.entrance && node.forecourt,U"比較する両駅で地表の広場と入口を生成");
			RoadRenderer roadRenderer;
			context.expect(roadRenderer.loadAssets(),U"共通路盤の描画素材を読み込む");
			roadRenderer.setCacheBuildBudget(Math::Inf);
			TrainRenderer renderer;
			for (const bool front : {false,true})
			{
				// 視点・注視点は地盤基準で固定し、同じ構図で高さの差と乗降端を比べる。
				const Vec3 eye = kind==2 ? (front ? Vec3{732,65,500} : Vec3{530,73,410})
					: front ? Vec3{412,35,502} : Vec3{404,56,571};
				const Vec3 look = kind==2 ? (front ? Vec3{602,21,500} : Vec3{450,22,500})
					: front ? Vec3{468,26,500} : Vec3{475,26,510};
				const BasicCamera3D camera{size,40_deg,eye,look};
				Array<Image> images;
				for (int pass=0; pass<3; ++pass)
				{
					renderer.prepareFacilityTextures();
					{
						const ScopedRenderTarget3D scope{target.clear(ColorF{.50,.69,.85})};
						const ScopedRenderStates3D states{DepthStencilState::DepthTestWrite,RasterizerState::SolidCullBack};
						Graphics3D::SetCameraTransform(camera);
						Graphics3D::SetGlobalAmbientColor(ColorF{.65});
						Graphics3D::SetSunDirection(Vec3{-1,2,1}.normalized());
						Box{500,19.5,500,550,1,500}.draw(ColorF{.26,.35,.22}.removeSRGBCurve());
						roadRenderer.render(roads,world,ViewFrustum{camera,24000},eye);
						if (pass>0) { renderer.renderTracks(network,world,eye,roads); }
					}
					Graphics3D::Flush();
					if (pass!=1)
					{
						Image pixels;
						target.readAsImage(pixels);
						images << std::move(pixels);
					}
				}
				int changed=0, tactile=0;
				for (int y=0; y<size.y; ++y)
				for (int x=0; x<size.x; ++x)
				{
					const Color pixel=images.back()[y][x];
					if (pixel==images.front()[y][x]) { continue; }
					++changed;
					if (pixel.r>pixel.b*1.8 && pixel.g>pixel.b*1.3 && pixel.r>80) { ++tactile; }
				}
				context.expect(changed>9000,U"共通路盤と地盤の上にターミナルを描画");
				if (front) { context.expect(tactile>30,U"線路方向からホームの誘導帯が見える"); }
				const FilePath name=U"terminal_{}_{}.png"_fmt(kind==2 ? U"island" : elevated ? U"elevated" : U"ground",front ? U"tracks" : U"entrance");
				context.expect(images.back().save(directory+U"Screenshot/"+name),U"同条件での地上・高架の比較画像を保存");
			}
		}
	});
	runner.add(U"Railway.StationAndDepotGpuReview", [](TestContext& context)
	{
		const FilePath directory=FileSystem::CurrentDirectory();
		struct RestoreDirectory { FilePath path; ~RestoreDirectory() { FileSystem::ChangeCurrentDirectory(path); } } restore{directory};
		FileSystem::ChangeCurrentDirectory(directory+U"../../App/");
		World world; world.reserveChunks(); world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		Grid<float> height(HEIGHT_CELLS+1,HEIGHT_CELLS+1,10); world.installChunkDirect({0,0},HeightMapResult{height,10,10});
		auto network=sampleNetwork(); RoadNetwork roads; String error;
		const Vec3 roadA{60,10,250}, roadB{300,10,250};
		const int first = roads.addNode(roadA), last = roads.addNode(roadB);
		roads.addEdge(first,last,roadA.lerp(roadB,1.0/3),roadA.lerp(roadB,2.0/3),RoadType::LocalRoad,2);
		for (const auto& edge : roads.edges()) { roads.getEdge(edge.id)->edgeState = EdgeState::Existing; }
		RailwaySite::prepareForecourts(network,world,roads);
		context.expect(network.getNode(0)->forecourt.has_value(),U"GPU review includes the real ground forecourt");
		RailDepotBuilder::add(network,world,roads,0,error);
		TrainRenderer renderer;
		for (int view=0;view<3;++view)
		{
			const Size size{1280,720}; const Color background{35,42,48};
			const Vec3 eye = view==0 ? Vec3{55,75,280} : view==1 ? Vec3{130,34,230} : Vec3{150,62,110};
			const Vec3 look = view==2 ? Vec3{255,23,178} : Vec3{135,23,205};
			const BasicCamera3D camera{size,40_deg,eye,look};
			RenderTexture target{size,TextureFormat::R8G8B8A8_Unorm_SRGB,HasDepth::Yes};
			for (int frame=0;frame<2;++frame)
			{
				renderer.prepareFacilityTextures();
				{
					const ScopedRenderTarget3D scope{target.clear(background)};
					const ScopedRenderStates3D state{DepthStencilState::DepthTestWrite};
					Graphics3D::SetCameraTransform(camera); Graphics3D::SetGlobalAmbientColor(ColorF{.6});
					renderer.renderTracks(network,world,eye,roads);
				}
				Graphics3D::Flush();
			}
			Image image; target.readAsImage(image); int pixels=0, yellow=0; const Color clear=image[0][0];
			for (const auto& pixel : image) { pixels+=pixel!=clear; yellow+=pixel.r>pixel.b*1.8 && pixel.g>pixel.b*1.3 && pixel.r>70; }
			context.expect(pixels>9000,U"Production station and depot models are visible from aerial, platform and depot approaches");
			if (view<2) { context.expect(yellow>30,U"Platform guidance remains visible in the actual GPU frame"); }
			context.expect(image.save(directory+U"Screenshot/rail_facilities_{}.png"_fmt(view)),U"Station, platform and depot views are saved locally for review");
		}
	});

	runner.add(U"Railway.BrakesBeforeLowerLimit", [](TestContext& context)
	{
		auto network=sampleNetwork(); network.getEdge(0)->speedLimit=90; network.getEdge(1)->speedLimit=20;
		TrainManager trains; trains.init(&network); bool entered=false; double speed=0;
		for (int frame=0;frame<1500 && !entered;++frame)
		{
			trains.update(.05,frame*.05);
			if (!trains.trains().isEmpty() && trains.trains().front().currentEdge==1)
			{
				entered=true; speed=trains.trains().front().speed;
			}
		}
		context.expect(entered && speed<=20/3.6+.15,U"The train brakes on the approach and reaches the lower limit before entering the next track");
	});

	runner.add(U"Railway.DepotSearchesBeyondStationFrontage", [](TestContext& context)
	{
		World world; world.reserveChunks(); world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		Grid<float> height(HEIGHT_CELLS+1,HEIGHT_CELLS+1,10); world.installChunkDirect({0,0},HeightMapResult{height,10,10});
		auto network=sampleNetwork(); RoadNetwork roads;
		const int a=roads.addNode({230,10,175}),b=roads.addNode({400,10,175});
		roads.addEdge(a,b,{285,10,175},{345,10,175},RoadType::LocalRoad,2);
		String error; context.expect(RailDepotBuilder::add(network,world,roads,0,error),U"A blocked adjacent pad triggers a search for usable land farther from the station");
	});

	runner.add(U"Railway.DepotApproachVerticalClearance", [](TestContext& context)
	{
		for (int scenario=0;scenario<2;++scenario)
		{
			World world; world.reserveChunks(); world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
			Grid<float> height(HEIGHT_CELLS+1,HEIGHT_CELLS+1,10); world.installChunkDirect({0,0},HeightMapResult{height,10,10});
			auto network=sampleNetwork(); RoadNetwork roads; const double roadHeight=scenario==0 ? 10 : 19;
			const int a=roads.addNode({140,roadHeight,80}),b=roads.addNode({140,roadHeight,240});
			const int id=*roads.addEdge(a,b,{140,roadHeight,133},{140,roadHeight,187},RoadType::LocalRoad,2);
			roads.getEdge(id)->useElevation=true; String error;
			const bool built=RailDepotBuilder::add(network,world,roads,0,error);
			context.expect(built==(scenario==0),U"An elevated depot approach may cross a road only with the required vertical clearance");
		}
	});

}
