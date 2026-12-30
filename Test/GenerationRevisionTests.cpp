#include "TestCases.hpp"
#include "TestRunner.hpp"
#include "RegionalRouteTests.hpp"
#include "src/world/World.hpp"
#include "src/gen/SettlementPlacement.hpp"
#include "src/gen/SettlementNames.hpp"
#include "src/gen/VillageConnections.hpp"
#include "src/gen/RoadHierarchy.hpp"
#include "src/gen/RoadAlignment.hpp"
#include "src/ui/StartScreenControls.hpp"
#include "src/ui/RailInfoPanel.hpp"
#include "src/ui/FrameRateGraph.hpp"
#include "src/save/SaveCatalog.hpp"
#include "src/render/SubsurfaceView.hpp"
#include "src/gen/SettlementDevelopment.hpp"
#include "src/gen/StreetProfile.hpp"
#include "src/gen/AgriculturalLayout.hpp"
#include "src/road/RoadGeometry.hpp"
#include "src/asset/AssetRegistrar.hpp"

void registerGenerationRevisionTests(TestRunner& runner)
{
	RegionalRouteTests::registerTests(runner);
	runner.add(U"GenerationRevision.Benchmark", [](TestContext& context)
	{
		World world;
		const Stopwatch timer{StartImmediately::Yes};
		world.setGenerationParams(42, WORLD_SIZE, WORLD_SIZE);
		const double setup = timer.msF();
		double checksum = 0;
		for (int z = 0; z < 16; ++z)
		{
			for (int x = 0; x < 16; ++x)
			{
				const auto result = world.buildHeightMap({x + 24, z + 24});
				checksum += result.heightMin + result.heightMax;
			}
		}
		JSON report;
		report[U"setupMs"] = setup;
		report[U"terrainMs"] = timer.msF() - setup;
		report[U"checksum"] = checksum;
		int plain = 0;
		for (int z = 0; z < 256; ++z)
		{
			for (int x = 0; x < 256; ++x)
			{
				const auto biome = world.getBiome((x + .5f) * 256, (z + .5f) * 256);
				plain += biome == BiomeType::Basin || biome == BiomeType::Plain || biome == BiomeType::CoastalPlain;
			}
		}
		report[U"plainFraction"] = plain / 65536.0;
		Array<SettlementPlacement::Candidate> candidates;
		for (int z = 2000; z < 64000; z += 1200)
		{
			for (int x = 2000; x < 64000; x += 1200)
			{
				candidates << SettlementPlacement::Candidate{{x, z}, 1};
			}
		}
		const Stopwatch placement{StartImmediately::Yes};
		const auto towns =
			SettlementPlacement::generate(42, candidates, {0, 0, WORLD_SIZE, WORLD_SIZE}, [](Vec2) { return 30.0; });
		int cities = 0;
		for (const auto& town : towns)
		{
			cities += town.kind == MapGenerator::SettlementKind::RegionalCity;
		}
		report[U"placementMs"] = placement.msF();
		report[U"cities"] = cities;
		report[U"settlements"] = towns.size();
		report.save(U"TestResults/generation_revision_benchmark.json");
		context.expect(
			std::isfinite(checksum) && !towns.isEmpty(), U"Benchmark executes terrain and settlement generation");
	});
	runner.add(U"GenerationRevision.StartAndRailUi", [](TestContext& context)
	{
		RegisterAssets();
		const auto font = FontAsset(Asset::Small16);
		GenerationOptions options;
		const Vec2 origin{24, 40};
		StartScreenControls::selectOption(origin, options, StartScreenControls::optionBounds(origin, 1).center(), true);
		context.expect(!options.enabled(GenerationOptions::Element::Roads) &&
						   !options.enabled(GenerationOptions::Element::Railway),
			U"町を外すと依存する道路と鉄道も無効");
		context.expect(
			options.enabled(GenerationOptions::Element::Rivers) && options.enabled(GenerationOptions::Element::Trees),
			U"自然は独立して選べる");
		const auto restored = GenerationOptions::load(options.save());
		context.expect(restored.selected == options.selected, U"生成要素の選択を保存・復元");
		StartScreenControls::SaveList saves;
		saves.names = {U"新しい街", U"非常に長いセーブデータの名前を使用した市街地"};
		saves.selected = 1;
		const Vec2 saveOrigin{424, 40};
		StartScreenControls::interactSaves(
			saveOrigin, saves, StartScreenControls::deleteButton(saveOrigin).center(), true);
		context.expect(saves.confirming == saves.names[1], U"削除の確認は一覧の番号ではなく名前を保持");
		context.expect(
			StartScreenControls::interactSaves(saveOrigin, saves, StartScreenControls::loadButton(saveOrigin).center(),
				true) == StartScreenControls::Action::None,
			U"削除確認中のクリックは背後へ流さない");
		TrainNetwork rails;
		Train vehicle;
		vehicle.id = 4;
		vehicle.speed = 12;
		vehicle.passengerCount = 68;
		const auto summary = RailInfoPanel::train(vehicle, rails);
		context.expect(summary.canFollow && summary.lines.size() >= 4, U"列車情報と追跡操作がある");
		for (const auto label : GenerationOptions::labels)
		{
			font.preload(label);
		}
		for (const auto& line : summary.lines)
		{
			font.preload(line);
		}
		for (const auto& name : saves.names)
		{
			font.preload(name);
		}
		font.preload(U"ロード削除するキャンセルをしますか追跡やめるダイヤ開く地下駅");
		for (int i = 0; i < 3; ++i)
		{
			System::Update();
		}
		RenderTexture target{800, 600, ColorF{.04, .06, .09}};
		{
			const ScopedRenderTarget2D render{target};
			StartScreenControls::drawOptions(origin, options, font);
			StartScreenControls::drawSaves(saveOrigin, saves, font);
			StartScreenControls::drawLayerButton({800, 600}, true, font);
			const Transformer2D transform{Mat3x2::Translate(24, 260)};
			RailInfoPanel::draw(summary, true, font);
			Graphics2D::Flush();
		}
		Image pixels;
		target.readAsImage(pixels);
		pixels.save(U"Screenshot/generation_controls_review.png");
		int text = 0;
		for (const auto& pixel : pixels)
		{
			if (pixel.r > 160 && pixel.g > 160 && pixel.b > 160)
			{
				++text;
			}
		}
		context.expect(text > 300, U"チェックボックス・保存確認・列車ウィンドウをGPUで描画");
		for (size_t i = 0; i < GenerationOptions::kCount; ++i)
		{
			const auto rect = StartScreenControls::optionBounds(origin, i);
			context.expect(rect.br().x < 400 && rect.br().y < 250, U"選択肢が左側に収まる");
		}
		JSON report;
		report[U"textPixels"] = text;
		report.save(U"TestResults/generation_ui_review.json");
	});
	runner.add(U"GenerationRevision.PlainLimitAndCityCap", [](TestContext& context)
	{
		JSON report;
		for (uint64 seed : {0ULL, 1ULL, 2ULL, 7ULL, 42ULL, 130ULL, 2026ULL})
		{
			World world;
			world.setGenerationParams(seed, WORLD_SIZE, WORLD_SIZE);
			int plain = 0;
			for (int z = 0; z < 256; ++z)
			{
				for (int x = 0; x < 256; ++x)
				{
					const auto biome = world.getBiome((x + .37f) * 256, (z + .61f) * 256);
					plain += biome == BiomeType::Basin || biome == BiomeType::Plain || biome == BiomeType::CoastalPlain;
				}
			}
			const double fraction = plain / 65536.0;
			report[Format(seed)] = fraction;
			context.expect(fraction <= .5, U"平野がマップ半分以下 seed {} fraction {}"_fmt(seed, fraction));
		}
		report.save(U"TestResults/plain_limits.json");
		Array<SettlementPlacement::Candidate> candidates;
		for (int z = 2000; z < 64000; z += 1600)
		{
			for (int x = 2000; x < 64000; x += 1600)
			{
				candidates << SettlementPlacement::Candidate{{x, z}, 1};
			}
		}
		for (uint64 seed : {1ULL, 42ULL, 2026ULL})
		{
			const auto towns = SettlementPlacement::generate(
				seed, candidates, {0, 0, WORLD_SIZE, WORLD_SIZE}, [](Vec2) { return 30.0; });
			int cities = 0;
			for (const auto& town : towns)
			{
				cities += town.kind == MapGenerator::SettlementKind::RegionalCity;
			}
			context.expect(cities <= 4 && cities > 0, U"広大な適地があっても都市は4つ以下");
		}
		MapGenerator::Settlement place;
		place.name = U"山里";
		place.reading = U"yamazato";
		context.expect(SettlementNames::reading(place) == U"Yamazato Vill.", U"村の英語接尾辞");
		place.kind = MapGenerator::SettlementKind::LocalTown;
		context.expect(SettlementNames::reading(place) == U"Yamazato Towm", U"町は指定されたTowm表記");
	});
	runner.add(U"GenerationRevision.CapitalizedPlaceReadings", [](TestContext& context)
	{
		PlaceNameGenerator generator;
		context.expect(generator.load(U"../../App/assets/placenames/placenames.toml"), U"Place name dictionary loads");
		const auto basic=generator.generate(8,42);
		const auto biomes=generator.generateWithBiomes(8,Array<BiomeType>(8,BiomeType::Plain),42);
		for (int i=0;i<8;++i)
		{
			const String a=basic.settlementReading(i),b=biomes.settlementReading(i);
			context.expect(!a.isEmpty() && a[0]>=U'A' && a[0]<=U'Z' &&
				!b.isEmpty() && b[0]>=U'A' && b[0]<=U'Z', U"Generated romanized names start with a capital");
		}
	});
	runner.add(U"GenerationRevision.VillageShortcuts", [](TestContext& context)
	{
		World world;
		world.reserveChunks();
		for (int z = 30; z <= 34; ++z)
		{
			for (int x = 30; x <= 34; ++x)
			{
				world.installChunkDirect({x, z}, {Grid<float>(HEIGHT_CELLS + 1, HEIGHT_CELLS + 1, 30), 30, 30});
			}
		}
		RoadNetwork roads;
		const int a = roads.addNode({32000, 30, 32000}), b = roads.addNode({32500, 30, 32000}),
				  c = roads.addNode({32000, 30, 33500}), d = roads.addNode({32500, 30, 33500});
		const auto join = [&](int from, int to)
		{
			const Vec3 p = roads.getNode(from)->position, q = roads.getNode(to)->position;
			roads.addEdge(from, to, p + (q - p) / 3, p + (q - p) * 2 / 3, RoadType::LocalRoad, 2);
		};
		join(a, c);
		join(c, d);
		join(d, b);
		context.expectNear(
			VillageConnections::shortestDistance(roads, a, b), 3500, 1, U"道路の最短距離は直線ではなく実長");
		Array<MapGenerator::Settlement> villages(2);
		villages[0].center = {32000, 32000};
		villages[1].center = {32500, 32000};
		const auto result = VillageConnections::improve(42, villages, world, roads);
		context.expect(
			result.trials > 0 && result.trials <= GenerationSettings::get().network_regionalRoutingAttemptLimit && result.connected > 0, U"有限候補の探索で遠回りを接続");
		context.expect(VillageConnections::shortestDistance(roads, a, b) < 750, U"追加道路は実際のネットワークを短絡");
		context.expect(result.before.cycles == 0 && result.after.cycles == 1, U"Two settlements retain their distinct direct and indirect regional corridors");
		const auto again = VillageConnections::improve(42, villages, world, roads);
		context.expect(again.connected == 0, U"既に短い経路には重複道路を作らない");
	});

	runner.add(U"GenerationRevision.RegionalTownLoop", [](TestContext& context)
	{
		World world; world.reserveChunks();
		for (int z = 30; z <= 34; ++z) for (int x = 30; x <= 34; ++x)
		{
			world.installChunkDirect({x,z}, {Grid<float>(HEIGHT_CELLS+1, HEIGHT_CELLS+1, 30), 30, 30});
		}
		RoadNetwork roads;
		const auto join = [&](int a, int b)
		{
			const Vec3 p = roads.getNode(a)->position, q = roads.getNode(b)->position;
			const int id = *roads.addEdge(a, b, p.lerp(q, 1.0/3), p.lerp(q, 2.0/3), RoadType::LocalRoad, 2);
			roads.getEdge(id)->edgeState = EdgeState::Existing; return id;
		};
		const int a = roads.addNode({32000,30,32000}), b = roads.addNode({32500,30,32000}),
			c = roads.addNode({32000,30,33500}), d = roads.addNode({32500,30,33500});
		const Array<int> trunk{join(a,c), join(c,d), join(d,b)};
		const int national = roads.addRoute(RoadRouteKind::NationalRoute, U"既存国道", trunk, 42);
		// 市街地内の小さな環状街路は地域道路の代替経路として数えない。
		const int localA = roads.addNode({31950,30,32000}), localB = roads.addNode({31950,30,31950}), localC = roads.addNode({32000,30,31950});
		join(a,localA); join(localA,localB); join(localB,localC); join(localC,a);
		// 削除スロットと横断道路により、新道のIDと交差点分割を検証する。
		const int disposable = join(roads.addNode({33000,30,32000}), roads.addNode({33100,30,32000}));
		roads.removeEdge(disposable);
		join(roads.addNode({32250,30,31900}), roads.addNode({32250,30,32100}));
		Array<MapGenerator::Settlement> places(4);
		const Array<int> nodes{a,b,c,d};
		for (size_t i = 0; i < places.size(); ++i)
		{
			const auto p = roads.getNode(nodes[i])->position; places[i].center = {p.x,p.z};
			places[i].kind = i == 0 ? MapGenerator::SettlementKind::RegionalCity : MapGenerator::SettlementKind::LocalTown;
		}
		const auto before = VillageConnections::measure(places, world, roads);
		context.expect(before.links == 3 && before.cycles == 0 && before.components == 1,
			U"Settlement compression ignores the dense town's internal street cycle");
		const auto result = VillageConnections::improve(42, places, world, roads);
		context.expect(result.connected == 1 && result.after.cycles == 1 && result.after.links == 4,
			U"A useful missing town-to-town road closes one regional loop without diagonals");
		context.expect(VillageConnections::shortestDistance(roads,a,b) < 750 && VillageConnections::shortestDistance(roads,b,a) < 750,
			U"Neighboring towns become reachable in both directions without the 3.5km detour");
		context.expect(result.after.maximumDetour < 1.8 && result.after.unreachablePairs == 0,
			U"Nearby settlement pairs have finite, useful road distances");
		const auto* retained = roads.getRoute(national);
		context.expect(retained && retained->name == U"既存国道" && retained->number == 42 && retained->edgeIds == trunk,
			U"Adding an alternative preserves the original national route identity and membership");
		int prefectural = 0;
		for (const auto& route : roads.routes())
		{
			if (route.id < 0 || route.kind != RoadRouteKind::PrefectureRoute) { continue; }
			++prefectural;
			context.expect(route.edgeIds.size() >= 2, U"The new prefectural route tracks its crossing-induced splits");
			for (const int id : route.edgeIds)
			{
				const auto* edge = roads.getEdge(id);
				context.expect(edge && edge->routeIds.contains(route.id), U"Every route reference is live and reciprocal after slot reuse");
				if (const auto curve = roads.getBezier(id))
				{
					context.expect(RoadAlignment::respectsLimits(*curve, edge->roadType), U"The completed regional geometry obeys its own design limits");
				}
			}
		}
		context.expectEqual(prefectural, 1, U"The useful alternative receives one prefectural route");
		const auto repeated = VillageConnections::improve(42, places, world, roads);
		context.expect(repeated.connected == 0 && repeated.trials == 0, U"A second pass does not add a redundant web");
		JSON report;
		report[U"beforeLinks"] = before.links; report[U"afterLinks"] = result.after.links;
		report[U"beforeCycles"] = before.cycles; report[U"afterCycles"] = result.after.cycles;
		report[U"beforeMaximumDetour"] = before.maximumDetour; report[U"afterMaximumDetour"] = result.after.maximumDetour;
		report[U"reachablePairs"] = result.after.reachablePairs; report[U"unreachablePairs"] = result.after.unreachablePairs;
		report[U"trials"] = result.trials; report[U"connected"] = result.connected;
		report.save(U"TestResults/regional_town_loop.json");
	});

	runner.add(U"GenerationRevision.RegionalDisconnectedTowns", [](TestContext& context)
	{
		World world; world.reserveChunks();
		for (int z = 30; z <= 32; ++z) for (int x = 30; x <= 32; ++x)
		{
			world.installChunkDirect({x,z}, {Grid<float>(HEIGHT_CELLS+1,HEIGHT_CELLS+1,30),30,30});
		}
		for (const bool isolated : {false, true})
		{
			RoadNetwork roads;
			const int a = roads.addNode({32000,30,32000}), b = roads.addNode({32500,30,32000});
			if (!isolated)
			{
				const int c = roads.addNode({31900,30,32000}), d = roads.addNode({32600,30,32000});
				for (const auto pair : {std::pair{a,c}, std::pair{b,d}})
				{
					const Vec3 p = roads.getNode(pair.first)->position, q = roads.getNode(pair.second)->position;
					roads.addEdge(pair.first,pair.second,p.lerp(q,1.0/3),p.lerp(q,2.0/3),RoadType::LocalRoad,2);
				}
			}
			Array<MapGenerator::Settlement> places(2);
			places[0].center = {32000,32000}; places[1].center = {32500,32000};
			for (auto& place : places) { place.kind = MapGenerator::SettlementKind::LocalTown; }
			const auto result = VillageConnections::improve(42, places, world, roads);
			context.expect(result.before.components == 2 && result.after.components == 1 && result.repairedComponents == 1,
				U"Disconnected nearby towns, including empty anchors, are joined before optional shortcuts");
			context.expect(result.before.unreachablePairs == 1 && result.after.unreachablePairs == 0 && result.after.accessNodes == 2,
				U"The repaired connection is actually reachable in both directions");
			const auto from = roads.findNodeNear({32000,30,32000},.5f), to = roads.findNodeNear({32500,30,32000},.5f);
			context.expect(from && to && VillageConnections::shortestDistance(roads,*from,*to) < 750
				&& VillageConnections::shortestDistance(roads,*to,*from) < 750, U"Original isolated node IDs stay usable after the repair");
		}
	});

	runner.add(U"GenerationRevision.RegionalDirectionAndTurns", [](TestContext& context)
	{
		World world; world.reserveChunks();
		for (int z = 30; z <= 34; ++z) for (int x = 30; x <= 34; ++x)
		{
			world.installChunkDirect({x,z}, {Grid<float>(HEIGHT_CELLS+1,HEIGHT_CELLS+1,30),30,30});
		}
		RoadNetwork roads;
		const int a = roads.addNode({32000,30,32000}), c = roads.addNode({32000,30,33500}),
			d = roads.addNode({32500,30,33500}), b = roads.addNode({32500,30,32000});
		Array<int> edges;
		for (const auto pair : {std::pair{a,c},std::pair{c,d},std::pair{d,b}})
		{
			const Vec3 p = roads.getNode(pair.first)->position, q = roads.getNode(pair.second)->position;
			edges << *roads.addEdge(pair.first,pair.second,p.lerp(q,1.0/3),p.lerp(q,2.0/3),RoadType::LocalRoad,1);
		}
		context.expectNear(VillageConnections::shortestDistance(roads,a,b),3500,1,U"Forward-only road distance follows the existing lane chain");
		context.expect(!std::isfinite(VillageConnections::shortestDistance(roads,b,a)),U"One-way roads do not falsely connect the reverse direction");
		roads.getNode(c)->laneConnections.clear();
		context.expect(!std::isfinite(VillageConnections::shortestDistance(roads,a,b)),U"An absent turn connection is not bypassed by a node-only path");
		roads.rebuildLaneConnections(c);
		roads.getEdge(edges[1])->lanes[0].op = OpState::Closed;
		context.expect(!std::isfinite(VillageConnections::shortestDistance(roads,a,b)),U"Closed lanes are excluded from generation distance audits");
		roads.getEdge(edges[1])->lanes[0].op = OpState::Open;
		Array<MapGenerator::Settlement> places(2);
		places[0].center = {32000,32000}; places[1].center = {32500,32000};
		for (auto& place : places) { place.kind = MapGenerator::SettlementKind::LocalTown; }
		const auto result = VillageConnections::improve(42,places,world,roads);
		context.expect(result.connected == 1 && result.before.unreachablePairs == 1 && result.after.unreachablePairs == 0,
			U"The missing reverse journey triggers a real two-way alternative");
		context.expect(VillageConnections::shortestDistance(roads,a,b) < 750 && VillageConnections::shortestDistance(roads,b,a) < 750,
			U"Both journeys are verified after intersection insertion");
	});

	runner.add(U"GenerationRevision.RegionalTerrainCostAndFailure", [](TestContext& context)
	{
		World world; world.reserveChunks();
		Grid<float> terrain(HEIGHT_CELLS+1,HEIGHT_CELLS+1,20);
		for (int z = 0; z <= HEIGHT_CELLS; ++z) for (int x = 25; x <= 39; ++x) { terrain[{x,z}] = 100; }
		world.installChunkDirect({0,0},{terrain,20,100});
		RoadNetwork roads;
		Array<MapGenerator::Settlement> places(3);
		places[0].center = {200,512}; places[1].center = {824,512}; places[2].center = {200,912};
		for (auto& place : places) { place.kind = MapGenerator::SettlementKind::LocalTown; }
		const auto result = VillageConnections::improve(42,places,world,roads);
		context.expect(result.connected == 1 && result.failed > 0 && result.after.components == 2,
			U"An affordable valley neighbor connects while the blocked ridge corridor is reported honestly");
		context.expect(result.trials <= GenerationSettings::get().network_regionalRoutingAttemptLimit,
			U"Terrain failures cannot exhaust an unbounded number of route searches");
		const auto a = roads.findNodeNear({200,20,512},.5f), c = roads.findNodeNear({200,20,912},.5f);
		context.expect(a && c && std::isfinite(VillageConnections::shortestDistance(roads,*a,*c)),U"The accepted valley route is a functioning road");
		for (const auto& edge : roads.edges())
		{
			if (edge.id < 0) { continue; }
			const auto curve = roads.getBezier(edge.id);
			context.expect(curve && RoadAlignment::respectsLimits(*curve,edge.roadType),U"No forced ridge geometry violates the road's grade or curvature");
			if (curve)
			{
				context.expect(RoadAlignment::maximumClearance(world,{*curve}) <= GenerationSettings::get().roads_maximumGeneratedViaductHeight,
					U"Generated alternatives retain the bridge-height limit");
			}
		}
		RoadNetwork blocked;
		Array<MapGenerator::Settlement> ridge{places[0],places[1]};
		const int nextNode = blocked.nextNodeId(), nextEdge = blocked.nextEdgeId();
		const auto failed = VillageConnections::improve(42,ridge,world,blocked);
		context.expect(failed.connected == 0 && failed.failed > 0 && blocked.nextNodeId() == nextNode && blocked.nextEdgeId() == nextEdge,
			U"Rejected terrain proposals leave no phantom anchors, partial roads or consumed IDs");
		JSON report;
		report[U"trials"] = result.trials; report[U"connected"] = result.connected; report[U"failed"] = result.failed;
		report[U"beforeComponents"] = result.before.components; report[U"afterComponents"] = result.after.components;
		report[U"reachablePairs"] = result.after.reachablePairs; report[U"unreachablePairs"] = result.after.unreachablePairs;
		report.save(U"TestResults/regional_terrain_connections.json");
	});

	runner.add(U"GenerationRevision.RegionalCrossingRollback", [](TestContext& context)
	{
		World world; world.reserveChunks();
		for (int z = 30; z <= 32; ++z) for (int x = 30; x <= 32; ++x)
		{
			world.installChunkDirect({x,z},{Grid<float>(HEIGHT_CELLS+1,HEIGHT_CELLS+1,30),30,30});
		}
		RoadNetwork roads;
		const auto join = [&](Vec3 p, Vec3 q)
		{
			const int a = roads.addNode(p), b = roads.addNode(q);
			return *roads.addEdge(a,b,p.lerp(q,1.0/3),p.lerp(q,2.0/3),RoadType::LocalRoad,2);
		};
		join({32000,30,32000},{31980,30,32000}); join({32360,30,32000},{32380,30,32000});
		const int existing = join({32180,30.9,31999},{32180,30.9,32100});
		const int national = roads.addRoute(RoadRouteKind::NationalRoute,U"高さを保つ国道",{existing},42);
		const int nextNode = roads.nextNodeId(), nextEdge = roads.nextEdgeId();
		Array<MapGenerator::Settlement> places(2);
		places[0].center = {32000,32000}; places[1].center = {32360,32000};
		for (auto& place : places) { place.kind = MapGenerator::SettlementKind::LocalTown; }
		const auto result = VillageConnections::improve(42,places,world,roads);
		context.expect(result.connected == 0 && result.failed > 0,
			U"A crossing that would tilt a short existing road child is rejected, even when the new road itself is legal");
		context.expect(roads.nextNodeId() == nextNode && roads.nextEdgeId() == nextEdge && roads.getEdge(existing),
			U"Rejected intersection proposals preserve all original road IDs");
		const auto* route = roads.getRoute(national);
		context.expect(route && route->edgeIds == Array<int>{existing},U"Rollback preserves the national route's original membership");
	});

	runner.add(U"GenerationRevision.RegionalTownCandidateCoverage", [](TestContext& context)
	{
		World world; world.reserveChunks();
		for (int z = 30; z <= 32; ++z) for (int x = 30; x <= 32; ++x)
		{
			world.installChunkDirect({x,z},{Grid<float>(HEIGHT_CELLS+1,HEIGHT_CELLS+1,30),30,30});
		}
		RoadNetwork roads;
		Array<MapGenerator::Settlement> places(2);
		places[0].center = {32000,32000}; places[1].center = {32500,32000};
		Array<int> towns;
		for (int i = 0; i < 2; ++i)
		{
			places[i].kind = MapGenerator::SettlementKind::LocalTown;
			const Vec3 center{places[i].center.x,30,places[i].center.y};
			const int town = roads.addNode(center); towns << town;
			for (int village = 0; village < 5; ++village)
			{
				const double angle = .2 + village * Math::TwoPi / 5;
				const Vec3 point = center + Vec3{100*Cos(angle),0,100*Sin(angle)};
				const int node = roads.addNode(point);
				roads.addEdge(town,node,center.lerp(point,1.0/3),center.lerp(point,2.0/3),RoadType::LocalRoad,2);
				MapGenerator::Settlement place; place.center = {point.x,point.z}; places << place;
			}
		}
		context.expect(!std::isfinite(VillageConnections::shortestDistance(roads,towns[0],towns[1])),U"The two dense village clusters start disconnected");
		const auto result = VillageConnections::improve(42,places,world,roads);
		context.expect(result.repairedComponents >= 1 && result.before.components == 2 && result.after.components == 1,
			U"Closer village peers cannot consume every candidate slot and hide the nearby disconnected town");
		context.expect(VillageConnections::shortestDistance(roads,towns[0],towns[1]) < 750
			&& VillageConnections::shortestDistance(roads,towns[1],towns[0]) < 750,U"Reserved town-peer candidates create a useful bidirectional connection");
		context.expect(result.before.nearbyPairs == result.after.nearbyPairs,U"Before and after audit exactly the same bounded neighbor pairs");
	});

	runner.add(U"GenerationRevision.SaveDelete", [](TestContext& context)
	{
		const FilePath root = U"TestResults/delete_fixture";
		FileSystem::CreateDirectories(root + U"/街1");
		FileSystem::CreateDirectories(root + U"/街2");
		JSON meta;
		meta[U"seed"] = 42;
		meta.save(root + U"/街1/meta.json");
		meta.save(root + U"/街2/meta.json");
		context.expect(SaveCatalog::list(root).size() == 2, U"完成したセーブだけを列挙");
		context.expect(!SaveCatalog::remove(root, U"../街1").success && !SaveCatalog::remove(root, U".").success,
			U"親・ルート・パス入りの削除を拒否");
		context.expect(SaveCatalog::remove(root, U"街1").success, U"指定したセーブを削除");
		context.expect(SaveCatalog::list(root) == Array<String>{U"街2"}, U"隣のセーブを残す");
		context.expect(!SaveCatalog::remove(root, U"街1").success, U"既に無い保存の削除失敗を返す");
		context.expect(SaveCatalog::remove(root, U"街2").success, U"テスト保存を片付ける");
	});

	runner.add(U"GenerationRevision.UndergroundGeometry", [](TestContext& context)
	{
		World world;
		world.reserveChunks();
		for (int z = 30; z <= 33; ++z)
		{
			for (int x = 30; x <= 33; ++x)
			{
				world.installChunkDirect({x, z}, {Grid<float>(HEIGHT_CELLS + 1, HEIGHT_CELLS + 1, 30), 30, 30});
			}
		}
		RoadNetwork roads;
		const auto addRoad = [&](double height)
		{
			const Vec3 from{32500, height, 32600}, to{32900, height, 32600};
			const int a = roads.addNode(from), b = roads.addNode(to);
			const auto id =
				roads.addEdge(a, b, from + (to - from) / 3, from + (to - from) * 2 / 3, RoadType::LocalRoad, 2);
			auto* edge = roads.getEdge(*id);
			edge->edgeState = EdgeState::Existing;
			edge->useElevation = height < 30;
			edge->tunnel = height < 30;
			return *id;
		};
		const int surface = addRoad(30), tunnel = addRoad(10);
		TrainNetwork railway;
		railway.bind(&roads);
		const int station = railway.addStation({32700, 10, 32700}, U"谷中");
		railway.getNode(station)->stationKind = StationKind::Underground;
		railway.getNode(station)->entrance = Vec3{32712, 30, 32708};
		const int before = railway.addNode({32400, 10, 32700}), after = railway.addNode({33000, 10, 32700});
		for (const auto pair : {std::pair<int, int>{before, station}, {station, after}})
		{
			const Vec3 a = railway.getNode(pair.first)->position, b = railway.getNode(pair.second)->position;
			const int id = railway.addEdge(pair.first, pair.second, a + (b - a) / 3, a + (b - a) * 2 / 3, 80, true);
			auto* edge = railway.getEdge(id);
			edge->edgeState = EdgeState::Existing;
			edge->tunnel = true;
			edge->useElevation = true;
		}
		SubsurfaceView view;
		view.prepare(world, roads, railway);
		context.expect(
			!view.containsEdge(surface) && view.containsEdge(tunnel), U"地上の道を除外し、同じXZの地下道路を表示");
		const Ray ray{Vec3{32700, 100, 32600}, Vec3{0, -1, 0}};
		const auto hit = view.hit(ray);
		context.expect(hit && hit->edge == tunnel && hit->position.y < 11, U"見えている地下路盤を同じメッシュで選択");
		const auto stationParts = SubsurfaceView::stationGeometry(world, railway, station, true);
		context.expect(!stationParts.isEmpty(), U"地下駅のプラットホームを表示");
		for (const auto& part : stationParts)
		{
			for (const auto& vertex : part.vertices)
			{
				context.expect(vertex.pos.y <= 29.501f, U"地上の入口・屋根を地下表示に混ぜない");
			}
		}
		const auto frame = RailwaySite::stationFrame(railway, station);
		const Vec3 platform = frame->point(-5.8, 1.1, 8);
		const auto stationHit =
			SubsurfaceView::stationHit(world, railway, Ray{platform + Vec3{0, 80, 0}, Vec3{0, -1, 0}}, true);
		context.expect(stationHit && stationHit->station == station, U"実際の駅形状をクリックして選択できる");
		const auto summary = RailInfoPanel::station(station, railway);
		context.expect(summary.title == U"谷中駅" && !summary.canFollow, U"駅情報は列車追跡と混同しない");
		RenderTexture target{640, 360, TextureFormat::R8G8B8A8_Unorm, HasDepth::Yes};
		{
			const ScopedRenderTarget3D render{target.clear(ColorF{.02})};
			const ScopedRenderStates3D depth{DepthStencilState::DepthTestWrite};
			Graphics3D::SetCameraTransform(BasicCamera3D{{640, 360}, 40_deg, {32700, 420, 32300}, {32700, 10, 32700}});
			Graphics3D::SetGlobalAmbientColor(ColorF{.8});
			view.draw({32700, 420, 32300});
			Graphics3D::Flush();
		}
		Image image;
		target.readAsImage(image);
		image.save(U"Screenshot/underground_geometry.png");
		int changed = 0;
		for (const auto pixel : image)
		{
			changed += pixel.r > 30 || pixel.g > 30 || pixel.b > 30;
		}
		context.expect(changed > 400, U"地下交通網と駅の断面をGPUで描画");
		JSON metrics;
		metrics[U"pixels"] = changed;
		metrics[U"stationParts"] = stationParts.size();
		metrics.save(U"TestResults/underground_review.json");
	});
	runner.add(U"GenerationRevision.DisabledElements", [](TestContext& context)
	{
		World world;
		world.reserveChunks();
		for (int z = 31; z <= 32; ++z)
		{
			for (int x = 31; x <= 32; ++x)
			{
				world.installChunkDirect({x, z}, {Grid<float>(HEIGHT_CELLS + 1, HEIGHT_CELLS + 1, 30), 30, 30});
			}
		}
		RoadNetwork roads;
		TrainNetwork rail;
		rail.bind(&roads);
		const int a = roads.addNode({32200, 30, 32700}), b = roads.addNode({33000, 30, 32700});
		const int id = *roads.addEdge(a, b, {32466, 30, 32700}, {32733, 30, 32700}, RoadType::LocalRoad, 2);
		roads.getEdge(id)->edgeState = EdgeState::Existing;
		MapGenerator::Settlement village;
		village.center = {32600, 32700};
		village.radius = 300;
		village.plan = UrbanMorphology::makePlan(UrbanMorphology::Origin::Rural, 2, {}, 42, false);
		const Array<MapGenerator::Settlement> places{village};
		GenerationOptions options;
		options.selected[static_cast<size_t>(GenerationOptions::Element::Farms)] = false;
		SettlementDevelopment development{world, roads, rail, places, 42, options};
		development.applyZonesGlobal();
		development.placeInitialBuildings();
		int fields = 0, access = 0;
		for (const auto& edge : roads.edges())
		{
			access += edge.farmAccess;
		}
		for (int z = 31; z <= 32; ++z)
		{
			for (int x = 31; x <= 32; ++x)
			{
				for (const auto zone : world.getChunk({x, z})->zoneMap)
				{
					fields += zone == ZoneType::Agriculture;
				}
				for (const auto& patch : world.getChunk({x, z})->landPatches)
				{
					fields += patch.type == LandPatchType::FarmField || patch.type == LandPatchType::PaddyField;
				}
			}
		}
		context.expect(fields == 0 && access == 0, U"田畑を外すと農業用途・畦道・ほ場を生成しない");
	});

	runner.add(U"GenerationRevision.MountainVillages", [](TestContext& context)
	{
		Array<SettlementPlacement::Candidate> sites;
		for (int z = 5000; z < 58000; z += 3000)
		{
			sites << SettlementPlacement::Candidate{{32768, z}, .2f};
		}
		const auto valley = [](Vec2 p) { return 450 + Max(0.0, Abs(p.x - 32768) - 50) * .3; };
		int villages = 0;
		for (uint64 seed : {1ULL, 42ULL, 2026ULL})
		{
			const auto towns = SettlementPlacement::generate(seed, sites, {24000, 0, 16000, 64000}, valley);
			for (const auto& town : towns)
			{
				context.expect(town.kind == MapGenerator::SettlementKind::RuralSettlement && valley(town.center) >= 450,
					U"山間の狭い谷には都市ではなく村が成立");
				++villages;
			}
		}
		context.expect(villages > 0, U"耕地が2方向にしかない谷底にも山村を生成");
	});
	runner.add(U"RoadHierarchy.WideRoadReachesArterial", [](TestContext& context)
	{
		using Role = GeneratedStreet::Role;
		// 西の幹線から4車線が東へ延び、生活道路だけにつながる。先に別の幹線があれば中央線のある道で結び、なければ細くする。
		for (const bool arterialAhead : {true, false})
		{
			RoadNetwork roads;
			const auto road = [&](int a, int b, Role role)
			{
				const Vec3 from = roads.getNode(a)->position, to = roads.getNode(b)->position;
				const int id = *roads.addEdge(a, b, from.lerp(to, 1.0 / 3), from.lerp(to, 2.0 / 3));
				GeneratedStreet::apply(*roads.getEdge(id), GeneratedStreet::describe(role));
				return id;
			};
			const auto node = [&](double x, double z) { return roads.addNode({32000 + x, 30, 32000 + z}); };
			const int north = node(0, -300), west = node(0, 0), south = node(0, 300);
			const int middle = node(1000, 0), side = node(1000, 120), east = node(1120, 0), farNorth = node(1120, -300), farSouth = node(1120, 300);
			// 両側の幹線は行き止まりにせず、輪にして閉じる。
			const int westRing = node(-300, 0), eastRing = node(1420, 0);
			road(north, west, Role::Collector); road(west, south, Role::Collector); road(south, westRing, Role::Collector); road(westRing, north, Role::Collector);
			const int wide = road(west, middle, Role::MainArterial);
			const int ahead = road(middle, east, Role::Local), branch = road(middle, side, Role::Local);
			const Role crossing = arterialAhead ? Role::Regional : Role::Local;
			road(farNorth, east, crossing); road(east, farSouth, crossing); road(farSouth, eastRing, crossing); road(eastRing, farNorth, crossing);
			const auto report = RoadHierarchy::connect({}, roads, true);
			context.expect(report.danglingWide == 1, U"細い道だけにつながる4車線の端を見つける");
			context.expect(RoadHierarchy::rank(*roads.getEdge(branch)) == 1, U"関係のない生活道路は広げない");
			context.expect(RoadHierarchy::rank(*roads.getEdge(wide)) == (arterialAhead ? 3 : 1), U"先に幹線があるときだけ4車線を残す");
			context.expect(RoadHierarchy::rank(*roads.getEdge(ahead)) == (arterialAhead ? 2 : 1), U"幹線までの間は中央線のある道で結ぶ");
		}
	});
	runner.add(U"RoadHierarchy.MountainCenterLine", [](TestContext& context)
	{
		using Role = GeneratedStreet::Role;
		for (const bool steep : {true, false})
		{
			World world;
			world.reserveChunks();
			for (int z = 30; z <= 33; ++z) for (int x = 30; x <= 33; ++x)
			{
				Grid<float> heights(65, 65, 30);
				if (steep) { for (const Point p : step(heights.size())) { heights[p] = 30 + static_cast<float>(((z - 30) * 64 + p.y) * 16 * .35); } }
				const auto [low, high] = std::minmax_element(heights.begin(), heights.end());
				const float minimum = *low, maximum = *high;
				world.installChunkDirect({x, z}, {std::move(heights), minimum, maximum});
			}
			RoadNetwork roads;
			const auto line = [&](double z, Role role)
			{
				Array<int> edges; int previous = roads.addNode({31800, 100, z});
				for (int i = 1; i <= 8; ++i)
				{
					const Vec3 from = roads.getNode(previous)->position, to{31800 + i * 200.0, 100, z};
					const int next = roads.addNode(to);
					edges << *roads.addEdge(previous, next, from.lerp(to, 1.0 / 3), from.lerp(to, 2.0 / 3));
					GeneratedStreet::apply(*roads.getEdge(edges.back()), GeneratedStreet::describe(role));
					previous = next;
				}
				return edges;
			};
			const auto national = line(32200, Role::Regional), prefectural = line(32800, Role::Regional), village = line(33400, Role::Village);
			roads.addRoute(RoadRouteKind::NationalRoute, U"国道1号", Array<int>(national), 1);
			roads.addRoute(RoadRouteKind::PrefectureRoute, U"県道1号", Array<int>(prefectural), 1);
			(void)RoadHierarchy::applyRuralStandards({}, world, roads);
			for (size_t i = 0; i < national.size(); ++i)
			{
				context.expect(RoadHierarchy::rank(*roads.getEdge(national[i])) == 2, U"国道は山でも中央線を引く");
				context.expect(RoadHierarchy::rank(*roads.getEdge(prefectural[i])) == (steep ? 1 : 2), U"山間の県道だけ中央線をなくす");
				const auto& lane = roads.getEdge(village[i])->lanes[0];
				context.expect(RoadHierarchy::rank(*roads.getEdge(village[i])) == 1 && lane.nominalWidth == (steep ? 2.0f : 2.5f), U"山間の市町村道は車道4m");
			}
			// 中央線を引く道は、設置基準の車道幅5.5m以上を満たす。
			for (const auto& edge : roads.edges())
			{
				double width = 0; for (const auto& lane : edge.lanes) { width += lane.nominalWidth; }
				context.expect(RoadHierarchy::rank(edge) < 2 || width >= 5.5, U"中央線のある道の車道は5.5m以上");
			}
		}
	});
	runner.add(U"GenerationRevision.FarmDeadEnd", [](TestContext& context)
	{
		World world;
		world.reserveChunks();
		for (int z = 31; z <= 32; ++z)
		{
			for (int x = 31; x <= 32; ++x)
			{
				world.installChunkDirect({x, z}, {Grid<float>(65, 65, 30), 30, 30});
			}
		}
		RoadNetwork roads;
		const auto line = [&](Vec3 a, Vec3 b, bool farm)
		{
			const int first = roads.addNode(a), last = roads.addNode(b);
			const int edge =
				*roads.addEdge(first, last, a.lerp(b, 1.0 / 3), a.lerp(b, 2.0 / 3), RoadType::LocalRoad, 2);
			GeneratedStreet::apply(*roads.getEdge(edge),
				GeneratedStreet::describe(farm ? GeneratedStreet::Role::FarmAccess : GeneratedStreet::Role::Local));
			roads.getEdge(edge)->farmAccess = farm;
			roads.getEdge(edge)->edgeState = EdgeState::Existing;
			return last;
		};
		const int deadEnd = line({32000, 30, 32300}, {32300, 30, 32300}, true);
		line({32450, 30, 32100}, {32450, 30, 32500}, false);
		const auto stats = AgriculturalLayout::prepare(world, roads, 42);
		context.expect(stats.connections >= 1 && roads.getNode(deadEnd)->attachments.size() == 2,
			U"150m先の道へ既存畦道の行き止まりを接続");
		JSON report;
		report[U"connections"] = stats.connections;
		report.save(U"TestResults/farm_dead_end.json");
	});
	runner.add(U"GenerationRevision.TrainFollow", [](TestContext& context)
	{
		TrainNetwork rails;
		const int a = rails.addStation({100, 30, 100}, U"東駅"), b = rails.addStation({1000, 45, 100}, U"西");
		const int edge = rails.addEdge(a, b, {400, 35, 100}, {700, 40, 100}, 80);
		Train train;
		train.currentEdge = edge;
		train.routeEdges = {edge};
		train.forward = true;
		train.arcPos = 300;
		const auto first = RailInfoPanel::followPosition(train, rails);
		train.arcPos = 400;
		const auto second = RailInfoPanel::followPosition(train, rails);
		context.expect(first.distanceFrom(second) > 99 && first.distanceFrom(second) < 101,
			U"追跡先は走行中の車体と同じ距離だけ進む");
		context.expect(RailInfoPanel::station(a, rails).title == U"東駅", U"入力済みの駅接尾辞を二重に付けない");
	});
	runner.add(U"GenerationRevision.LayerAndFpsLayout", [](TestContext& context)
	{
		for (const Size size : {Size{800, 600}, Size{1280, 768}})
		{
			const auto button = StartScreenControls::layerButton(size, true);
			const FrameRateGraph graph;
			context.expect(!button.intersects(graph.bounds(size)), U"FPSグラフの上に地下切替を重ねない");
			const RenderTexture target{size};
			{
				const ScopedRenderTarget2D render{target.clear(ColorF{0})};
				StartScreenControls::drawLayerButton(size, true, FontAsset(Asset::Small16), true);
			}
			Graphics2D::Flush();
			Image pixels;
			target.readAsImage(pixels);
			int occupied = 0;
			for (int y = static_cast<int>(button.y); y < button.br().y; ++y)
			{
				for (int x = static_cast<int>(button.x); x < button.br().x; ++x)
				{
					occupied += pixels[y][x].b > 30;
				}
			}
			context.expect(occupied > 2000, U"FPS表示時の移動先にも切替ボタンを描画");
		}
	});
	runner.add(U"GenerationRevision.FlatFarmBlocks", [](TestContext& context)
	{
		World world;
		world.reserveChunks();
		for (int z = 31; z <= 33; ++z)
		{
			for (int x = 31; x <= 33; ++x)
			{
				world.installChunkDirect({x, z}, {Grid<float>(65, 65, 30), 30, 30});
				world.getChunk({x, z})->zoneMap.fill(ZoneType::Agriculture);
			}
		}
		RoadNetwork roads;
		const Vec3 a{31900, 30, 33000}, b{34400, 30, 33000};
		const int first = roads.addNode(a), last = roads.addNode(b);
		const int edge = *roads.addEdge(first, last, a.lerp(b, 1.0 / 3), a.lerp(b, 2.0 / 3), RoadType::LocalRoad, 2);
		roads.getEdge(edge)->edgeState = EdgeState::Existing;
		AgriculturalLayout::Frame frame;
		frame.center = {33150, 33000};
		const auto stats = AgriculturalLayout::prepare(world, roads, 42, {frame});
		int dangling = 0; double parallel = 0, total = 0;
		for (const auto& road : roads.edges())
		{
			if (road.id < 0 || !road.farmAccess) { continue; }
			const auto curve = *roads.getBezier(road.id);
			total += curve.totalLength;
			if (Abs(curve.p3.x - curve.p0.x) > Abs(curve.p3.z - curve.p0.z) * 3) { parallel += curve.totalLength; }
			dangling += roads.getNode(road.nodeA)->attachments.size() == 1 || roads.getNode(road.nodeB)->attachments.size() == 1;
		}
		context.expect(stats.tracks > 0 && dangling == 0 && parallel > total * .65,
			U"平野の農道は耕区の長辺に沿って並行し、両端が接続する");
		JSON report; report[U"parallelLength"] = parallel; report[U"totalLength"] = total;
		report[U"dangling"] = dangling; report[U"tracks"] = stats.tracks; report[U"connections"] = stats.connections;
		report.save(U"TestResults/flat_farm_blocks.json");
		TrainNetwork rail;
		const int n0 = rail.addStation({32000, 10, 32800}, U"西"), n1 = rail.addStation({33000, 10, 32800}, U"東");
		const int track = rail.addEdge(n0, n1, {32333, 10, 32800}, {32666, 10, 32800}, 60);
		Train train;
		train.currentEdge = track;
		train.routeEdges = {track};
		train.arcPos = 500;
		train.forward = true;
		const auto pose = TrainConsist::carPose(train, rail, 0);
		const Ray ray{pose->position + Vec3{0, 50, 0}, Vec3{0, -1, 0}};
		context.expect(TrainConsist::hitDistance(train, rail, ray).has_value() &&
						   !TrainConsist::hitDistance(train, rail, ray, [](Vec3) { return false; }),
			U"非表示車両を選択候補に残さない");
	});
}
