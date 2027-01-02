#include "TestCases.hpp"
#include "TestRunner.hpp"
#include "src/road/PierLayout.hpp"
#include "src/road/RoadGeometry.hpp"
#include "src/render/BridgeStructure.hpp"
#include "src/road/RoadPlanConstruction.hpp"
#include "src/save/RoadBinary.hpp"
#include "src/road/NodeMarkings.hpp"
#include <cstring>
#include "src/gen/AgriculturalLayout.hpp"
#include "src/ui/Camera.hpp"
#include "src/gen/RoadTerrainFit.hpp"
#include "src/gen/RoadHierarchy.hpp"
#include "src/gen/RoadDesignLimits.hpp"
#include "src/gen/RoadConstructionCost.hpp"
#include "src/road/RoadConstructionStart.hpp"
#include "src/ui/WorldMapView.hpp"
#include "src/ui/MapTerrainLayer.hpp"
#include "src/ui/TownBillboards.hpp"
#include "src/ui/CommandPalette.hpp"
#include "src/ui/LocationTooltip.hpp"
#include "src/debug/CommandExecution.hpp"
#include "src/gen/SettlementNames.hpp"
#include "src/gen/SettlementPlacement.hpp"
#include "src/ui/LocalMapView.hpp"
#include "src/render/RoadRenderer.hpp"
#include "src/render/VegetationProfile.hpp"
#include "src/render/CityLighting.hpp"
#include "src/render/RegionalTerrain.hpp"
#include "src/render/WorldRenderer.hpp"
#include "src/render/RenderDistance.hpp"
#include "src/render/MinimapRenderer.hpp"
#include "src/asset/AssetRegistrar.hpp"

namespace
{
	void flatWorld(World& world,float height=30)
	{
		world.reserveChunks();world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		for (int z=31;z<=33;++z) { for (int x=31;x<=33;++x) { world.installChunkDirect({x,z},HeightMapResult{Grid<float>(HEIGHT_CELLS+1,HEIGHT_CELLS+1,height),height,height});world.getChunk({x,z})->zoneMap.fill(ZoneType::Agriculture); } }
	}
}

void registerComprehensiveTests(TestRunner& runner)
{
	// Opt-in diagnostic for a freshly generated, unauthored snapshot, never a normal-suite fixture.
	const auto arguments = System::GetCommandLineArgs();
	for (size_t argument = 0; argument + 1 < arguments.size(); ++argument)
	{
		if (arguments[argument] != U"--generated-signal-snapshot") { continue; }
		const FilePath snapshot = arguments[argument + 1];
		runner.add(U"Comprehensive.GeneratedSignalSnapshotDiagnostics",[snapshot](TestContext& context)
		{
			RoadNetwork roads;
			const bool loaded = RoadBinary::readGlobal(snapshot,roads,true);
			context.expect(loaded,U"Load the actual newly generated road snapshot through production code");
			if (!loaded) { return; }
			int signals=0, movements=0, missing=0, stale=0, automaticPrograms=0;
			JSON report; report[U"examples"] = Array<JSON>{};
			for (const auto& node : roads.nodes())
			{
				if (node.id<0 || !node.signalPlacement) { continue; }
				++signals;
				const bool automatic=node.signalPlacement->phases.isEmpty();
				automaticPrograms+=automatic;
				const auto phases=automatic ? roads.buildDefaultSignalPhases(node.id) : node.signalPlacement->phases;
				HashSet<int> currentIds, greenIds;
				for (const auto& connection:node.laneConnections) { currentIds.insert(connection.id); }
				for (const auto& phase:phases)
				{
					for (const int id:phase.greenConnectionIds)
					{
						greenIds.insert(id); stale+=!currentIds.contains(id);
					}
				}
				for (const auto& connection:node.laneConnections)
				{
					++movements;
					if (greenIds.contains(connection.id)) { continue; }
					++missing;
					if (report[U"examples"].size()<20)
					{
						JSON example; example[U"node"]=node.id; example[U"connection"]=connection.id;
						example[U"fromEdge"]=connection.fromEdgeId; example[U"toEdge"]=connection.toEdgeId;
						example[U"fromLane"]=connection.fromLaneIndex; example[U"toLane"]=connection.toLaneIndex;
						report[U"examples"].push_back(example);
					}
				}
			}
			report[U"signals"]=signals; report[U"movements"]=movements;
			report[U"unservedMovements"]=missing; report[U"staleGreenReferences"]=stale;
			report[U"automaticPrograms"]=automaticPrograms;
			String saveReason;
			report[U"saveable"]=RoadBinary::writeGlobal(U"TestResults/generated_signal_resave.bin",roads,&saveReason);
			report[U"saveFailureReason"]=saveReason;
			report.save(U"TestResults/generated_signal_snapshot.json");
			context.expect(signals>0 && movements>0,U"The generated snapshot actually contains signal-controlled movements");
			context.expectEqual(missing,0,U"Every newly generated movement remains served after production snapshot load");
			context.expectEqual(stale,0,U"Generated signal plans contain no references to absent loaded movements");
		});
		break;
	}
	runner.add(U"Comprehensive.RepeatedRoadGeneration",[](TestContext& context)
	{
		World world;flatWorld(world);RoadNetwork network;RoadPlanDraft draft;const auto road=RoadPlanDraft::makeRoadTemplate(0);int attempts=0,failed=0;JSON report;report[U"failures"]=Array<JSON>{};
		for (int round=0;round<3;++round) { for (const double length:{12.0,45.0,85.0,180.0,350.0}) { for (const double angle:{0.0,.43,.785,1.22})
		{
			draft.clear();const Vec3 start{33000,30,33000},end=start+Vec3{Cos(angle)*length,0,Sin(angle)*length};draft.place(start);draft.place(end);++attempts;
			if (!draft.generate(world,road)) { ++failed;JSON row;row[U"round"]=round;row[U"length"]=length;row[U"angle"]=angle;report[U"failures"].push_back(row); }
			if (round==0 && angle==0 && length==350 && draft.valid()) { const auto result=RoadPlanConstruction::commit(network,world,draft,road,{},100,0);context.expect(std::holds_alternative<RoadPlanConstruction::Receipt>(result),U"First road can be committed before generating further candidates"); }
		} } }
		report[U"attempts"]=attempts;report[U"failed"]=failed;report.save(U"TestResults/repeated_road_generation.json");context.expectEqual(failed,0,U"Every repeated request across headings and lengths finds the obvious flat route");
	});
	// ほ場の仕上げで撤去される平面交差を接道先にせず、高架下の農道は残す。
	runner.add(U"Comprehensive.FarmRoadFrontageBeforeHomes", [](TestContext& context)
	{
		World world;
		flatWorld(world);
		RoadNetwork roads;
		const auto segment = [&](Vec3 a, Vec3 b, RoadType type)
		{
			const int id = *roads.addEdge(roads.addNode(a), roads.addNode(b), a.lerp(b, 1.0 / 3), a.lerp(b, 2.0 / 3), type, 2);
			auto* edge = roads.getEdge(id);
			edge->edgeState = EdgeState::Existing;
			edge->farmAccess = type == RoadType::LocalRoad;
			return id;
		};
		segment({ 32950, 30, 33000 }, { 33050, 30, 33000 }, RoadType::Expressway);
		const int ground = segment({ 33000, 30, 32950 }, { 33000, 30, 33050 }, RoadType::LocalRoad);
		const int bridge = segment({ 33250, 40, 33000 }, { 33350, 40, 33000 }, RoadType::Expressway);
		roads.getEdge(bridge)->useElevation = true;
		const int under = segment({ 33300, 30, 32950 }, { 33300, 30, 33050 }, RoadType::LocalRoad);
		AgriculturalLayout::prepare(world, roads, 42);
		context.expect(!roads.getEdge(ground), U"Remove the conflicting road before it serves any houses");
		context.expect(roads.getEdge(under) != nullptr, U"Farm access remains under an elevated expressway");
	});
	runner.add(U"Comprehensive.GeneratedFarmRoadsOpen",[](TestContext& context)
	{
		World world;flatWorld(world);RoadNetwork roads;const Vec3 a{31900,30,33000},b{34200,30,33000};const int id=*roads.addEdge(roads.addNode(a),roads.addNode(b),a.lerp(b,1.0/3),a.lerp(b,2.0/3));roads.getEdge(id)->edgeState=EdgeState::Existing;
		const auto stats=AgriculturalLayout::prepare(world,roads,42);int planned=0,closed=0;
		for (const auto& edge:roads.edges()) { if (edge.id>=0 && edge.farmAccess) { planned+=edge.edgeState==EdgeState::Planned;closed+=!edge.isRoadbedBuilt() || (edge.edgeState!=EdgeState::Existing && edge.edgeState!=EdgeState::Open); } }
		JSON report;report[U"roads"]=stats.tracks;report[U"planned"]=planned;report[U"closed"]=closed;report.save(U"TestResults/farm_initial_status.json");context.expect(stats.tracks>10 && planned==0 && closed==0,U"Every initially generated farm road is built and open");
	});
	runner.add(U"Comprehensive.OverviewTerrainHeight",[](TestContext& context)
	{
		Array<double> clearance;
		for (const float height:{30.0f,1400.0f}) { World world;flatWorld(world,height);GameCamera camera;camera.setState({33000,0,33000},600,0,.7f);camera.setBlockInput(true);camera.setKeyboardBlocked(true);camera.update(0,world);clearance << camera.eyePosition().y-height; }
		JSON report;report[U"clearance"]=clearance;report.save(U"TestResults/overview_height.json");context.expectNear(clearance[0],clearance[1],.01,U"The overview preserves its ground clearance on high terrain");context.expect(clearance[1]>300,U"High mountains do not push the overview down to a 3 m ground clamp");
	});
	runner.add(U"Comprehensive.AfterConstructionTerrain",[](TestContext& context)
	{
		World world;flatWorld(world);RoadNetwork roads;const auto road=RoadPlanDraft::makeRoadTemplate(0);
		for (int z=31;z<=33;++z) { for (int x=31;x<=33;++x)
		{
			auto* chunk=world.getChunk({x,z});
			for (int row=0;row<=HEIGHT_CELLS;++row) { for (int col=0;col<=HEIGHT_CELLS;++col)
			{
				const double px=x*CHUNK_SIZE+col*(static_cast<double>(CHUNK_SIZE)/HEIGHT_CELLS),pz=z*CHUNK_SIZE+row*(static_cast<double>(CHUNK_SIZE)/HEIGHT_CELLS);
				chunk->heightMap[row][col]=static_cast<float>(30+(px-33000)*.02+3*Sin(pz/220));
			} }
		}
		}
		int attempts=0,failed=0;JSON report;report[U"failures"]=Array<JSON>{};
		for (int round=0;round<3;++round)
		{
			for (const double length:{45.0,130.0,350.0,700.0}) { for (const double angle:{0.0,.43,.785,1.22,1.8,2.5})
			{
				RoadPlanDraft draft;Vec3 a{33000,0,33000},b=a+Vec3{Cos(angle)*length,0,Sin(angle)*length};
				a.y=world.sampleHeight(static_cast<float>(a.x),static_cast<float>(a.z));b.y=world.sampleHeight(static_cast<float>(b.x),static_cast<float>(b.z));
				draft.place(a);draft.place(b);++attempts;
				if (!draft.generate(world,road)) { ++failed;JSON row;row[U"round"]=round;row[U"length"]=length;row[U"angle"]=angle;report[U"failures"].push_back(row); }
				if (round==0 && length==700 && angle==0 && draft.valid())
				{
					const auto result=RoadPlanConstruction::commit(roads,world,draft,road,{},100,0);
					if (const auto* receipt=std::get_if<RoadPlanConstruction::Receipt>(&result)) { RoadTerrainFit::apply(roads,world,HashSet<int>{receipt->edgeIds.begin(),receipt->edgeIds.end()}); }
					else { context.expect(false,U"The first construction must complete before further route generation"); }
				}
			} }
		}
		report[U"attempts"]=attempts;report[U"failed"]=failed;report.save(U"TestResults/after_construction_routes.json");
		context.expectEqual(failed,0,U"Obvious gentle hillside routes remain available after road earthworks");
	});
	runner.add(U"Comprehensive.OverviewZoom",[](TestContext& context)
	{
		GameCamera batched,individual;batched.zoom(5);for(int i=0;i<5;++i) { individual.zoom(1); }
		context.expectNear(batched.distance(),individual.distance(),.001,U"Wheel event batching does not change zoom distance");
		batched.zoom(-5);context.expectNear(batched.distance(),600,.001,U"Opposite notch counts exactly undo zoom");
		batched.zoom(200);context.expectNear(batched.distance(),60000,.01,U"Overview zooms out to 60 km");
	});
	runner.add(U"Comprehensive.SandboxConstruction",[](TestContext& context)
	{
		World world;flatWorld(world);RoadNetwork roads;RoadPlanDraft draft;const auto road=RoadPlanDraft::makeRoadTemplate(0);draft.place({33000,30,33000});draft.place({33300,30,33000});context.expect(draft.generate(world,road),U"Construction fixture generated");
		const auto normal=RoadPlanConstruction::commit(roads,world,draft,road,{},0,0);context.expect(std::holds_alternative<RoadPlanConstruction::Error>(normal),U"Economy mode rejects an unaffordable new road");
		RoadPlanConstruction::Request request;request.sandbox=true;
		const auto sandbox=RoadPlanConstruction::commit(roads,world,draft,road,request,0,0);context.expect(std::holds_alternative<RoadPlanConstruction::Receipt>(sandbox),U"Sandbox builds a new road with zero funds");
		RoadNetwork planned;const int a=planned.addNode({33000,30,33000}),b=planned.addNode({33300,30,33000});const int id=*planned.addEdge(a,b,{33100,30,33000},{33200,30,33000});
		context.expect(!RoadConstructionStart::start(planned,{id},0,0),U"Economy mode checks existing planned road funds");
		context.expect(RoadConstructionStart::start(planned,{id},0,0,true).has_value(),U"Sandbox starts existing planned roads with zero funds");
	});
	runner.add(U"Comprehensive.ShortViaductPiers",[](TestContext& context)
	{
		World world;flatWorld(world);RoadNetwork roads;
		for (const double length:{12.0,24.0,45.0,60.0,120.0})
		{
			const Vec3 a{33000,50,33000},b=a+Vec3{length,0,0};const int id=*roads.addEdge(roads.addNode(a),roads.addNode(b),a.lerp(b,1.0/3),a.lerp(b,2.0/3));roads.getEdge(id)->useElevation=true;
			roads.generatePiersForEdge(id,world);int piers=0;for(const auto& object:roads.objects()) { piers+=object.id>=0 && object.parentEdgeId==id && object.type==RoadObjectType::Pier; }
			context.expect(piers>0,U"Even a {} m viaduct segment has a support"_fmt(length));
		}
	});
	runner.add(U"Comprehensive.PiersAvoidRoadsBelow",[](TestContext& context)
	{
		// 直交する道は支間を伸ばしてまたぎ、真下を並んで走る道は門型でまたぐ。どちらも車道に柱を立てない。
		const auto addRoad=[](RoadNetwork& roads,Vec3 a,Vec3 b) { return *roads.addEdge(roads.addNode(a),roads.addNode(b),a.lerp(b,1.0/3),a.lerp(b,2.0/3)); };
		for (const bool parallel:{false,true})
		{
			World world;flatWorld(world);RoadNetwork roads;
			const double ground=world.sampleHeight(33000,33000);
			const Vec3 a{33000,ground+10,33000},b=a+Vec3{299,0,0};
			const int viaduct=addRoad(roads,a,b);roads.getEdge(viaduct)->useElevation=true;
			const int street=parallel ? addRoad(roads,{32950,ground,33001},{33350,ground,33001}) : addRoad(roads,{33105,ground,32900},{33105,ground,33100});
			const auto summary=PierLayout::placeAll(roads,world);
			context.expect(summary.onRoadRegular>0,U"The even spacing would put columns on the road (parallel={})"_fmt(parallel));
			context.expect(summary.onRoad==0,U"No column stands on the road (parallel={} piers={} portals={})"_fmt(parallel,summary.piers,summary.portals));
			context.expect(parallel ? summary.portals==summary.piers : summary.portals==0,U"Portal frames are used only above the parallel road (parallel={} portals={}/{})"_fmt(parallel,summary.portals,summary.piers));
			context.expect(summary.longestSpan<=50,U"Spans stay realistic ({:.1f} m)"_fmt(summary.longestSpan));
			const auto roadbed=RoadGeometry::roadbedRangeAt(*roads.getEdge(street),.5f);const auto curve=roads.getBezier(viaduct);
			int overlaps=0,columns=0;
			for (const auto& object:roads.objects())
			{
				if (object.id<0 || object.parentEdgeId!=viaduct) { continue; }
				for (const auto& column:PierLayout::columnsOf(*roads.getEdge(viaduct),*curve,object))
				{
					const double lateral=parallel ? 33001-column.position.z : column.position.x-33105;
					++columns;overlaps+=lateral+column.footingHalf>roadbed.left && lateral-column.footingHalf<roadbed.right;
				}
			}
			context.expect(columns>0 && overlaps==0,U"Column bases stay outside the roadbed ({}/{} overlap)"_fmt(overlaps,columns));
			// 梁の下に車の通れる高さが残り、面の向きは外側。
			if (parallel)
			{
				for (const auto& object:roads.objects())
				{
					if (object.id<0 || !PierLayout::isPortal(object)) { continue; }
					const auto mesh=BridgeStructure::support(*roads.getEdge(viaduct),*curve,object,world,ground+10-1.05);
					const double middle=(object.columnLeft+object.columnRight)*.5;const Vec3 centre=PierLayout::deckCentre(*roads.getEdge(viaduct),*curve,object.arcPos);
					double soffit=Math::Inf;
					for (const auto& v:mesh.vertices) { if (v.pos.y>ground+1 && Abs(v.normal.y+1)<.01) { soffit=Min<double>(soffit,v.pos.y); } }
					context.expect(soffit-ground>=4.7-.01,U"The beam leaves road clearance ({:.2f} m, middle {:.1f})"_fmt(soffit-ground,middle));
					context.expect(mesh.vertices.count_if([&](const Vertex3D& v) { return v.pos.y>ground+8.9 && v.normal.y>.9; })>=4,U"The beam top faces up at {:.0f}"_fmt(centre.x));
					break;
				}
			}
		}
	});
	runner.add(U"Comprehensive.ExpandedMapLocations",[](TestContext& context)
	{
		const Size size{800,600};const Font font{14};MapTerrainLayer terrain;WorldMapView map;const RenderTexture target{size};int failed=0,frames=0;JSON observations;observations[U"frames"]=Array<JSON>{};
		for (const double zoom:{1.0,4.0,32.0,128.0,512.0}) { for (const Vec2 center:{Vec2{1024,1024},Vec2{31000.125,27000.375},Vec2{32768,32768},Vec2{64000,64000}})
		{
			map.center=center;map.zoom=zoom;
			const Vec2 a=map.toWorld(map.body(size).tl(),size),b=map.toWorld(map.body(size).br(),size);
			const RectF visible{Vec2{Min(a.x,b.x),Min(a.y,b.y)},Vec2{Abs(a.x-b.x),Abs(a.y-b.y)}};
			if (terrain.update(visible,{512,384},[](Vec2){return 100.0f;})) { map.invalidateCartography(); }
			{ const ScopedRenderTarget2D scope{target.clear(Palette::Black)};map.draw(size,terrain.texture,font,{-100000,-100000},terrain.bounds); }
			Graphics2D::Flush();Image pixels;target.readAsImage(pixels);int wrong=0;
			for (int y=90;y<500;++y) { for (int x=40;x<680;++x)
			{
				const Vec2 world=map.toWorld({x+.5,y+.5},size);if (world.x<32 || world.y<32 || world.x>65504 || world.y>65504) { continue; }
				const auto color=pixels[y][x];wrong+=color.g<90 || color.g>210 || color.a<250;
			} }
			failed+=wrong>0;++frames;JSON observation;observation[U"zoom"]=zoom;observation[U"center"]=Array<double>{center.x,center.y};observation[U"wrong"]=wrong;observations[U"frames"].push_back(observation);
		}
		}
		observations[U"count"]=frames;observations[U"failed"]=failed;observations.save(U"TestResults/expanded_map_locations.json");context.expectEqual(failed,0,U"Every magnification/location keeps terrain opaque and correctly colored");
	});

	runner.add(U"Comprehensive.MapTunnelAndReading",[](TestContext& context)
	{
		const Font font{14};const Size size{800,600};WorldMapView map;map.center={32768,32768};map.zoom=128;
		map.labels << WorldMapView::Label{map.center,U"山里村",false,1,U"Yamazato-mura"};
		const Texture terrain{Image{32,32,Color{100,140,100}}};const RenderTexture target{size};Array<int> white;
		for (bool tunnel:{false,true})
		{
			map.streets={WorldMapView::Stroke{{{30000,32868},{35000,32868}},{30000,32860,5000,16},6,0,tunnel}};map.invalidateCartography();
			{const ScopedRenderTarget2D scope{target.clear(Palette::Black)};map.draw(size,terrain,font,{-100000,-100000});}Graphics2D::Flush();Image pixels;target.readAsImage(pixels);
			const int row=static_cast<int>(map.toScreen({32768,32868},size).y);int count=0;
			for(int x=50;x<680;++x) { count+=pixels[row][x].r>230 && pixels[row][x].g>230; }white << count;pixels.save(U"Screenshot/map_tunnel_{}.png"_fmt(tunnel));
		}
		JSON strokeReport;strokeReport[U"whitePixels"]=white;strokeReport.save(U"TestResults/tunnel_strokes.json");
		context.expect(white[0]>600 && white[1]>200 && white[1]<white[0]*.8,U"Tunnel routes have visible repeated gaps across the map");
		GameCamera camera;camera.setState({32768,30,32768},1000,0,.8f);
		const auto labels=TownBillboards::layout({{{32768,50,32768},U"山里村",1,U"Yamazato-mura"}},camera,size,font);
		context.expect(labels.size()==1 && labels.front().bounds.h>=45,U"Overview labels reserve a separate romanized line");
		{const ScopedRenderTarget2D scope{target.clear(ColorF{.1})};TownBillboards::draw(labels,font);}Graphics2D::Flush();Image pixels;target.readAsImage(pixels);int reading=0;
		if (!labels.isEmpty()) { const auto bounds=labels.front().bounds;for(int y=static_cast<int>(bounds.y+27);y<bounds.bottomY();++y) { for(int x=static_cast<int>(bounds.x);x<bounds.rightX();++x) { reading+=pixels[y][x].r>120; } } }
		context.expect(reading>30,U"Romanized place names appear in the lower line on the GPU");
	});
	runner.add(U"Comprehensive.BlueGuideApproach",[](TestContext& context)
	{
		const FilePath directory=FileSystem::CurrentDirectory();struct Restore { FilePath value;~Restore(){FileSystem::ChangeCurrentDirectory(value);} } restore{directory};FileSystem::ChangeCurrentDirectory(directory+U"../../App/");RegisterAssets();
		World world;flatWorld(world);RoadNetwork roads;const Vec3 a{33000,30,33000},b{33000,30,33400};const int id=*roads.addEdge(roads.addNode(a),roads.addNode(b),a.lerp(b,1.0/3),a.lerp(b,2.0/3));auto* edge=roads.getEdge(id);edge->edgeState=EdgeState::Existing;for(auto& part:edge->parts) { part.build=BuildState::Built; }
		GuideSignPlacement sign;sign.parentEdgeId=id;sign.nodeEndId=edge->nodeA;sign.arcOffset=200;sign.lateralOffset=-5;sign.widthOverride=4;sign.heightOverride=2;SignElement text;text.kind=SignElementKind::Text;text.text=U"山里";text.posX=.5f;text.posY=.5f;sign.elements << text;roads.addGuideSign(sign);
		RoadRenderer renderer;renderer.loadAssets();renderer.setCacheBuildBudget(1000);renderer.prepareGuideSignTextures(roads);Graphics2D::Flush();const Size size{400,300};const RenderTexture target{size,TextureFormat::R8G8B8A8_Unorm_SRGB,HasDepth::Yes};Array<int> visible;
		for(int side:{-1,1})
		{
			const Vec3 focus{33000,33.3,33200},eye{33000,33.3,33200+side*15.0};const BasicCamera3D camera{size,60_deg,eye,focus};
			{const ScopedRenderTarget3D scope{target.clear(ColorF{.1})};const ScopedRenderStates3D state{DepthStencilState::DepthTestWrite,RasterizerState::SolidCullBack};Graphics3D::SetCameraTransform(camera);Graphics3D::SetGlobalAmbientColor(ColorF{1});Graphics3D::SetSunColor(ColorF{0});renderer.render(roads,world,ViewFrustum{camera,1000},eye);}Graphics3D::Flush();Image pixels;target.readAsImage(pixels);int blue=0;for(const auto pixel:pixels) { blue+=pixel.b>pixel.r+40 && pixel.b>pixel.g+20; }visible << blue;
		}
		Graphics3D::SetSunColor(ColorF{1});Graphics3D::SetGlobalAmbientColor(ColorF{.5});JSON report;report[U"bluePixels"]=visible;report.save(directory+U"TestResults/guide_approach.json");context.expect(visible[0]>100 && visible[1]==0,U"Blue guide boards face vehicles departing from their reference end and show metal backs to opposite traffic");
	});

	runner.add(U"Comprehensive.CommandParserAndPalette",[](TestContext& context)
	{
		for (const String line:{U"/time set 13 46",U"/day set 1 4 2",U"/road status set 1446 planned",U"/camera goto 33000 32000",U"/camera zoom 60000",U"/speed set 4",U"/fps on"})
		{ context.expect(GameCommands::parse(line).command.has_value(),U"Valid command parses: "+line); }
		for (const String line:{U"/time set 24 00",U"/day set 1 2 31",U"/road status set -1 open",U"/money set nan",U"/speed set 3",U"/camera goto inf 0",U"/time set 1 2 extra"})
		{ context.expect(!GameCommands::parse(line).command,U"Invalid input is rejected without effects: "+line); }
		const auto suggestions=GameCommands::suggest(U"/road status set 1446 p");
		context.expect(suggestions.size()==1 && suggestions.front().completion==U"/road status set 1446 planned",U"Completion preserves the typed road ID");
		CommandPalette palette;palette.open();context.expect(GameInput::keyboardBlocked(),U"Opening the palette owns keyboard input immediately");palette.input=U"/road status set 1446 p";palette.report(U"道路の状態を変更しました",false);
		const Size size{800,600};const Font font{16};const RenderTexture target{size};
		{const ScopedRenderTarget2D scope{target.clear(ColorF{.3})};palette.draw(size,font);}Graphics2D::Flush();Image pixels;target.readAsImage(pixels);pixels.save(U"Screenshot/command_palette.png");int glyphs=0,stray=0;
		for(int y=0;y<size.y;++y) { for(int x=0;x<size.x;++x) { if(pixels[y][x].r>160) { if(palette.bounds(size).contains(Vec2{x,y})) { ++glyphs; } else { ++stray; } } } }
		context.expect(glyphs>150 && stray==0,U"Command text, suggestions and result stay inside the bottom-left palette");palette.close();GameInput::textOwnedFrame=false;
	});

	runner.add(U"RenderDistance.CommandPaletteReadback",[](TestContext& context)
	{
		for (const String line : {U"/render distance",U"/render distance 0",U"/render distance 100",U"/render distance 20000"})
		{
			context.expect(GameCommands::parse(line).command.has_value(),U"Distance command parses: "+line);
		}
		for (const String line : {U"/render distance -1",U"/render distance 99",U"/render distance 20001",U"/render distance nan",U"/render distance 500m",U"/render distance 1e3m",U"/render distance 500e",U"/render distance inf",U"/render distance 500 extra"})
		{
			context.expect(!GameCommands::parse(line).command,U"Invalid distance command is rejected: "+line);
		}
		const auto suggestions=GameCommands::suggest(U"/render d");
		context.expect(!suggestions.isEmpty() && suggestions.front().completion==U"/render distance",U"Tab completion discovers the runtime distance query");
		CommandPalette palette;palette.open();palette.input=U"/render distance";
		palette.report(U"描画距離: 1500 m · /render distance 100～20000 · 0:既定へ戻す",false);
		const Size size{800,600};const Font font{16};const RenderTexture target{size};
		{const ScopedRenderTarget2D scope{target.clear(ColorF{.3})};palette.draw(size,font);}Graphics2D::Flush();Image pixels;target.readAsImage(pixels);
		int glyphs=0,stray=0;
		for (int y=0;y<size.y;++y)
		{
			for (int x=0;x<size.x;++x)
			{
				if (pixels[y][x].r>160) { if (palette.bounds(size).contains(Vec2{x,y})) { ++glyphs; } else { ++stray; } }
			}
		}
		context.expect(glyphs>150 && stray==0,U"Distance settings, units, range and reset guidance remain inside the existing palette");
		pixels.save(U"Screenshot/render_distance_palette.png");palette.close();GameInput::textOwnedFrame=false;
	});

	runner.add(U"Comprehensive.CommandExecution",[](TestContext& context)
	{
		World world;flatWorld(world);RoadNetwork roads;GameClock clock;GameCamera camera;double funds=0,renderDistance=RenderDistance::kDefault;bool fps=false;
		const auto run=[&](StringView line)
		{
			const auto parsed=GameCommands::parse(line);if(!parsed.command) { return CommandExecution::Result{false,parsed.message,{},false}; }
			return CommandExecution::execute(*parsed.command,{clock,roads,world,camera,funds,fps,renderDistance});
		};
		context.expect(run(U"/render distance").success && renderDistance==0,U"Querying render distance reports the default without mutation");
		context.expect(run(U"/render distance 1500").success && renderDistance==1500,U"The runtime command changes the shared setting");
		context.expect(!run(U"/render distance 99").success && renderDistance==1500,U"A bad runtime value leaves the setting unchanged");
		context.expect(run(U"/render distance 0").success && renderDistance==0,U"Zero restores the existing draw range");
		context.expect(run(U"/time set 13 46").success && clock.timeString().ends_with(U"13:46"),U"Time command sets hour and minute");
		context.expect(run(U"/day set 1 4 2").success && clock.day==2 && clock.month==4 && clock.timeString().ends_with(U"13:46"),U"Date command preserves time of day");
		context.expect(run(U"/day set 1 1 1").success && clock.day==1 && clock.month==1,U"Calendar dates before the initial April date work");
		context.expect(run(U"/time set 0 0").success && clock.hour==0,U"Midnight is representable");
		const int a=roads.addNode({33000,30,33000}),b=roads.addNode({33300,30,33000});const int id=*roads.addEdge(a,b,{33100,30,33000},{33200,30,33000});
		for (const String state:{U"open",U"closed",U"planned",U"construction"})
		{
			const auto result=run(U"/road status set {} {}"_fmt(id,state));context.expect(result.success && result.changedEdges==Array<int>{id},U"Road status produces the targeted renderer/network invalidation");
			const auto* edge=roads.getEdge(id);context.expect(edge->isRoadbedBuilt()==(state==U"open" || state==U"closed"),U"Physical road parts match the requested road status");
		}
		context.expect(!run(U"/road status set 999999 open").success,U"Unknown road IDs do not mutate the network");
		context.expect(run(U"/money set 25.5").success && funds==25.5,U"Money command updates funds");context.expect(run(U"/fps on").success && fps,U"FPS command updates the actual flag");
		camera.setDrivingState({33000,30,33000},0,0);run(U"/camera goto 33200 33400");context.expect(camera.mode()==CameraMode::Overview && camera.focusPoint().x==33200,U"Teleport exits the camera's driving state");
	});
	runner.add(U"Comprehensive.SettlementNames",[](TestContext& context)
	{
		MapGenerator::Settlement town;town.name=U"山里";town.reading=U"yamazato";
		town.kind = MapGenerator::SettlementKind::RegionalCity;
		context.expect(SettlementNames::name(town) == U"山里市" && SettlementNames::reading(town) == U"Yamazato City",
			U"City labels have city suffixes and romanization");
		town.kind=MapGenerator::SettlementKind::LocalTown;context.expect(SettlementNames::name(town)==U"山里町",U"Market towns use machi");
		town.kind = MapGenerator::SettlementKind::RuralSettlement;
		context.expect(SettlementNames::name(town) == U"山里村", U"Villages use mura");
		town.name = U"松村";
		town.reading = U"matsumura";
		context.expect(SettlementNames::name(town) == U"松村" && SettlementNames::reading(town) == U"Matsumura Vill.",
			U"Generated roots already ending in mura do not duplicate the suffix");
	});

	runner.add(U"Comprehensive.VegetationTransitions",[](TestContext& context)
	{
		const auto low=VegetationProfile::at(300),middle=VegetationProfile::at(1300),high=VegetationProfile::at(1800),snow=VegetationProfile::at(2300);
		context.expect(low.trees==1 && middle.trees>0 && middle.trees<1 && high.trees==0,U"Forest becomes gradually sparse toward the tree line");
		context.expect(high.alpine>0 && snow.alpine==0 && snow.snow==1,U"Alpine shrubs yield to full snow cover");
		const auto habitat=[](Vec2 point){return point.x>=0;};
		const VegetationProfile::BoundaryField left{{-1024,0,1024,1024},habitat},right{{0,0,1024,1024},habitat};
		context.expect(right.density({25,300})<.1 && right.density({200,300})>.2 && right.density({200,300})<.7 && right.density({500,300})>.98,U"Forest density fades over approximately 500 metres");
		for(int y=0;y<=1024;y+=64) { context.expectNear(left.density({0,y}),right.density({0,y}),1e-6,U"The boundary field is continuous across terrain chunks"); }
	});
	runner.add(U"Comprehensive.AltitudeTerrainPixels",[](TestContext& context)
	{
		CityLighting lighting;context.expect(lighting.initialize(U"../../App/shaders/hlsl/city_forward.hlsl"),U"Altitude terrain shader compiles");
		const Size size{240,180};const RenderTexture target{size,TextureFormat::R8G8B8A8_Unorm_SRGB,HasDepth::Yes};const Texture grass{Image{8,8,Color{90,125,70}}};Array<double> brightness;JSON report;
		for(const double height:{300.0,1500.0,1850.0,2300.0})
		{
			const Vec3 center{33000,height,33000};const BasicCamera3D camera{size,60_deg,center+Vec3{0,30,-20},center};
			{const ScopedRenderTarget3D scope{target.clear(Palette::Black)};const ScopedRenderStates3D states{DepthStencilState::DepthTestWrite,RasterizerState::SolidCullNone};const ScopedCustomShader3D shader{lighting.terrainShader()};Graphics3D::SetCameraTransform(camera);Graphics3D::SetGlobalAmbientColor(ColorF{1});Graphics3D::SetSunColor(ColorF{0});lighting.bind();Box{center,120,1,120}.draw(grass);}
			Graphics3D::Flush();Image pixels;target.readAsImage(pixels);double sum=0;for(int y=60;y<120;++y) { for(int x=80;x<160;++x) { const auto c=pixels[y][x];sum+=(c.r+c.g+c.b)/3.0; } }brightness << sum/4800;pixels.save(U"Screenshot/terrain_altitude_{}.png"_fmt(static_cast<int>(height)));
		}
		Graphics3D::SetSunColor(ColorF{1});Graphics3D::SetGlobalAmbientColor(ColorF{.5});report[U"brightness"]=brightness;report.save(U"TestResults/altitude_terrain.json");
		context.expect(brightness.back()>brightness.front()+70 && brightness.back()>200,U"High altitude snow is visibly distinct from lowland ground on the GPU");
	});

	runner.add(U"Comprehensive.OverviewLocationTooltip",[](TestContext& context)
	{
		const Font font{FontMethod::MSDF,32};const Texture shield{U"../../App/assets/signs/guide/national_route.png"};
		const LocationTooltip::Content content{U"山里村",U"Yamazato-mura",U"木曽街道",19};
		for(const Size size:{Size{800,600},Size{1280,800},Size{320,480}})
		{
			const RenderTexture target{size};
			for(const double bottomInset:{12.0,192.0})
			{
				const RectF box=LocationTooltip::bounds(size,content,bottomInset);
				context.expect(box.x==12 && box.h<=48 && box.bottomY()==size.y-bottomInset && box.rightX()<=size.x-12,U"Compact address stays at bottom left and above an open FPS graph");
				{const ScopedRenderTarget2D scope{target.clear(Color{51,51,51})};LocationTooltip::draw(size,content,font,shield,bottomInset);}Graphics2D::Flush();Image pixels;target.readAsImage(pixels);int blue=0,text=0,untouched=0,outside=0;
				for(int y=0;y<size.y;++y) { for(int x=0;x<size.x;++x)
				{
					const auto c=pixels[y][x];const bool changed=c.r!=51 || c.g!=51 || c.b!=51;
					if(!box.stretched(2).contains(Vec2{x,y})) { outside+=changed;continue; }
					blue+=c.b>c.r+50 && c.b>c.g+25;text+=c.r>160;untouched+=!changed;
				} }
				context.expect(blue>40 && text>70 && untouched>box.area()*.55 && outside==0,U"Route shield and text render without a panel or stray pixels");
				pixels.save(U"Screenshot/compact_location_{}_{}.png"_fmt(size.x,static_cast<int>(bottomInset)));
			}
		}
		RoadNetwork roads;const int id=*roads.addEdge(roads.addNode({33000,50,33000}),roads.addNode({33500,50,33000}),{33166,50,33000},{33333,50,33000});RoadPlanSnapIndex index;index.rebuild(roads);
		const auto hover=index.find(roads,{33200,30,33003},12,Math::Inf,false);context.expect(hover.edgeId==id,U"Overview lookup finds the road above the pointed terrain");
		context.expect(!index.find(roads,{33200,30,33003}).connected,U"Construction snapping still rejects a different road height");
	});

	runner.add(U"Comprehensive.NextRoadAllowedGrade",[](TestContext& context)
	{
		World world;flatWorld(world);RoadNetwork roads;const auto road=RoadPlanDraft::makeRoadTemplate(0);RoadPlanDraft first;
		first.place({32900,30,33000});first.place({33000,30,33000});context.expect(first.generate(world,road),U"First road is available");
		const auto built=first.apply(roads,world,road);context.expect(!built.isEmpty(),U"First road has been placed before the next draft");
		RoadPlanDraft next;const double grade=RoadDesignLimits::forType(road.roadType).maximumGrade*.999;
		next.place({33000,30,33000});next.place({33100,30+100*grade,33000});
		context.expect(next.generate(world,road),U"A second road with an allowed grade must survive preview generation");
		if(next.valid()) { context.expect(next.propose(roads,world,road).has_value(),U"Confirmed geometry matches the generated preview"); }
	});

	runner.add(U"Comprehensive.FarmRoadConnections",[](TestContext& context)
	{
		World world;flatWorld(world);RoadNetwork roads;
		for(double z:{33000.0,33160.0})
		{
			const Vec3 a{31900,30,z},b{34200,30,z};const int id=*roads.addEdge(roads.addNode(a),roads.addNode(b),a.lerp(b,1.0/3),a.lerp(b,2.0/3));auto* edge=roads.getEdge(id);edge->edgeState=EdgeState::Existing;for(auto& part:edge->parts) { part.build=BuildState::Built; }
		}
		const auto stats=AgriculturalLayout::prepare(world,roads,42);context.expect(stats.connections>0,U"Farm tracks join a nearby parallel public road instead of stopping short");
		JSON report;report[U"tracks"]=stats.tracks;report[U"connections"]=stats.connections;report.save(U"TestResults/farm_connections.json");
		for(const auto& node:roads.nodes()) { if(node.id<0 || node.attachments.size()<3) { continue; }bool farm=false;for(int id:node.edgeIds()) { farm|=roads.getEdge(id)->farmAccess; }if(farm) { context.expect(!node.laneConnections.isEmpty(),U"Joined farm junctions include vehicle connections"); } }
	});

	runner.add(U"Comprehensive.PlainMapLabels",[](TestContext& context)
	{
		const Font font{FontMethod::MSDF,16};const Size size{800,600};const Texture terrain{Image{16,16,Color{85,120,95}}};const RenderTexture target{size};
		for(bool local:{false,true})
		{
			WorldMapView map;map.visible=true;map.center={32768,32768};map.zoom=16;LocalMapView minimap;minimap.center=map.center;
			const RectF rect{0,0,800,600};const Vec2 place{32768,32600};Array<Image> frames;
			for(bool labels:{false,true})
			{
				if(labels) { map.labels << WorldMapView::Label{place,U"山里村",false,1,U"Yamazato-mura"}; }
				{const ScopedRenderTarget2D scope{target.clear(Palette::Black)};if(local) { minimap.draw(rect,terrain,font,map); } else { map.draw(size,terrain,font,map.center); }}
				Graphics2D::Flush();Image image;target.readAsImage(image);frames << image;
			}
			const Vec2 anchor=local ? minimap.toScreen(place,rect) : map.toScreen(place,size);
			const RectF box{anchor+Vec2{6,local ? -8 : -10},Max(font(U"山里村").region().w,font(U"Yamazato-mura").region(local ? 10 : 11).w)+(local ? 6 : 12),local ? 35 : 40};
			int changed=0,emptyCorners=0,reading=0;
			for(int y=static_cast<int>(box.y);y<box.bottomY();++y) { for(int x=static_cast<int>(box.x);x<box.rightX();++x)
			{
				const bool different=frames[0][y][x]!=frames[1][y][x];changed+=different;
				if(x<box.x+2 || x>box.rightX()-2) { emptyCorners+=different; }
				if(y>box.y+24) { reading+=different; }
			} }
			context.expect(changed>70 && changed<box.area()*.55 && emptyCorners==0 && reading>20,U"Map labels retain Japanese and romanized text with transparent surroundings");
			frames[1].save(U"Screenshot/plain_{}_labels.png"_fmt(local ? U"local" : U"full"));
		}
	});
	runner.add(U"Comprehensive.MinorRoadSignals",[](TestContext& context)
	{
		for(const int scenario:{0,1,2,3})
		{
			RoadNetwork roads;const Vec3 center{500,30,500};const int node=roads.addNode(center);
			for(int arm=0;arm<4;++arm)
			{
				const double angle=arm*Math::HalfPi;const Vec3 end=center+Vec3{Cos(angle)*100,0,Sin(angle)*100};
				const RoadType type=scenario==2 && arm%2==0 ? RoadType::Arterial : RoadType::LocalRoad;
				const int lanes=scenario==3 && arm%2==0 ? 4 : 2;
				const int edge=*roads.addEdge(node,roads.addNode(end),center.lerp(end,1.0/3),center.lerp(end,2.0/3),type,lanes);
				if(scenario==1 && arm%2==0) { roads.getEdge(edge)->farmAccess=true; }
			}
			roads.rebuildNodeConnectivity(node,node);const auto* crossing=roads.getNode(node);
			context.expect(crossing->laneConnections.size()>8,U"Signal policy is exercised on a connected four-way junction");
			if (scenario == 2) { RoadHierarchy::setSideStreetStops(roads); }
			context.expect(crossing->signalPlacement.has_value() == (scenario == 3), U"細い脇道だけが交わる幹線を自動信号で分断しない");
			for (const auto& arm : crossing->attachments)
			{
				if (scenario == 2)
				{
					const bool main = roads.getEdge(arm.edgeId)->roadType == RoadType::Arterial;
					context.expect(arm.control == (main ? TrafficControl::None : TrafficControl::Stop), U"直進する幹線は優先し、生活道路だけ一時停止");
				}
				else if (scenario < 2) { context.expect(arm.control != TrafficControl::Signal, U"細い道路だけなら無信号"); }
			}
			if(scenario==0)
			{
				roads.getNode(node)->signalPlacement=SignalPlacement{U"signal_3lamp"};roads.rebuildNodeConnectivity(node,node);
				context.expect(roads.getNode(node)->signalPlacement.has_value(),U"An explicitly placed player signal is preserved");
			}
		}
	});

	runner.add(U"Comprehensive.SignalTopologyGrowth",[](TestContext& context)
	{
		for (const bool authored : { false, true })
		for (const int direction : { -1, 0, 1 })
		{
			RoadNetwork roads; const Vec3 center{500,30,500}; const int node=roads.addNode(center);
			const auto addArm=[&](int arm)
			{
				const double angle=arm*Math::HalfPi; const Vec3 end=center+Vec3{Cos(angle)*100,0,Sin(angle)*100};
				return *roads.addEdge(node,roads.addNode(end),center.lerp(end,1.0/3),center.lerp(end,2.0/3),RoadType::Arterial,4);
			};
			for (int arm=0;arm<3;++arm) { addArm(arm); }
			auto* crossing=roads.getNode(node);
			context.expect(crossing->signalPlacement.has_value(),U"Three major approaches install a signal before the fourth exists");
			if (!crossing->signalPlacement) { continue; }
			if (authored)
			{
				crossing->signalPlacement->phases=roads.buildDefaultSignalPhases(node);
				for (auto& phase:crossing->signalPlacement->phases) { phase.duration=37; }
				crossing->signalPlacement->yawOffset=.25f;
			}
			const auto before=crossing->signalPlacement->phases;
			roads.rebuildNodeConnectivity(node,node); crossing=roads.getNode(node);
			context.expect(crossing->signalPlacement->phases.size()==before.size(),U"Unchanged topology retains the authored phase count");
			for (size_t i=0;i<before.size();++i)
			{
				context.expect(crossing->signalPlacement->phases[i].duration==before[i].duration && crossing->signalPlacement->phases[i].greenConnectionIds==before[i].greenConnectionIds,U"Unchanged topology retains phase durations and movement IDs");
			}
			const int fourth=addArm(3);
			if (direction>=0)
			{
				for (auto& lane:roads.getEdge(fourth)->lanes) { lane.dir=direction==0 ? LaneDir::Forward : LaneDir::Backward; }
				roads.rebuildNodeConnectivity(node,node);
			}
			crossing=roads.getNode(node);
			for (const auto& att:crossing->attachments) { context.expect(att.control==TrafficControl::Signal,U"Every approach including the new arm obeys the existing signal"); }
			const auto phases=crossing->signalPlacement->phases.isEmpty() ? roads.buildDefaultSignalPhases(node) : crossing->signalPlacement->phases;
			HashSet<int> covered; for (const auto& phase:phases) { for (const int id:phase.greenConnectionIds) { covered.insert(id); } }
			int newIncoming=0,newOutgoing=0;
			for (const auto& conn:crossing->laneConnections)
			{
				newIncoming+=conn.fromEdgeId==fourth; newOutgoing+=conn.toEdgeId==fourth;
				context.expect(covered.contains(conn.id),U"All current movements receive a green phase after adding the fourth arm");
			}
			context.expect((direction==0 ? newIncoming==0 : newIncoming>0) && (direction==1 ? newOutgoing==0 : newOutgoing>0),U"Endpoint direction distinguishes incoming-only, outgoing-only, and bidirectional new arms");
			if (authored)
			{
				context.expect(crossing->signalPlacement->yawOffset==.25f,U"Authored placement survives topology change");
				for (size_t i=0;i<before.size();++i) { context.expect(crossing->signalPlacement->phases[i].duration==37,U"Compatible authored timing survives topology growth"); }
			}
			roads.removeEdge(fourth); crossing=roads.getNode(node);
			HashSet<int> surviving;
			for (const auto& connection:crossing->laneConnections) { surviving.insert(connection.id); }
			for (const auto& phase:crossing->signalPlacement->phases)
			{
				for (const int id:phase.greenConnectionIds) { context.expect(surviving.contains(id),U"Removing an arm leaves no deleted movement IDs in the signal plan"); }
			}
		}
	});

	runner.add(U"Comprehensive.SignalAuthoredApproachControls",[](TestContext& context)
	{
		RoadNetwork roads; const Vec3 center{500,30,500}; const int node=roads.addNode(center);
		const auto addArm=[&](int arm)
		{
			const double angle=arm*Math::HalfPi; const Vec3 end=center+Vec3{Cos(angle)*100,0,Sin(angle)*100};
			return *roads.addEdge(node,roads.addNode(end),center.lerp(end,1.0/3),center.lerp(end,2.0/3),RoadType::Arterial,4);
		};
		const int controlled=addArm(0); addArm(1); addArm(2);
		const auto originalLanes=roads.getEdge(controlled)->lanes;
		context.expect(roads.getNode(node)->signalPlacement.has_value(),U"Authored control fixture starts with a signal");
		for (const auto control:{TrafficControl::None,TrafficControl::Yield,TrafficControl::Stop})
		{
			roads.getNode(node)->getAttachment(controlled)->control=control;
			roads.rebuildNodeConnectivity(node,node);
			context.expect(roads.getNode(node)->getAttachment(controlled)->control==control,U"An unchanged rebuild preserves the deliberately authored approach control");
			for (auto& lane:roads.getEdge(controlled)->lanes) { lane.dir=LaneDir::Forward; }
			roads.rebuildNodeConnectivity(node,node);
			context.expect(roads.getNode(node)->getAttachment(controlled)->control==control,U"Changing an existing approach to outgoing-only preserves its authored control");
			for (auto& lane:roads.getEdge(controlled)->lanes) { lane.dir=LaneDir::Backward; }
			roads.rebuildNodeConnectivity(node,node);
			context.expect(roads.getNode(node)->getAttachment(controlled)->control==control,U"An outgoing-only edge is still recognized when switched to incoming-only");
			roads.getEdge(controlled)->lanes=originalLanes; roads.rebuildNodeConnectivity(node,node);
			const int added=addArm(3);
			context.expect(roads.getNode(node)->getAttachment(controlled)->control==control,U"Adding a new arm preserves existing authored approach controls");
			context.expect(roads.getNode(node)->getAttachment(added)->control==TrafficControl::Signal,U"The genuinely new arm obeys the existing signal");
			roads.removeEdge(added);
		}
	});

	runner.add(U"Comprehensive.NodeMarkingsRoundTrip",[](TestContext& context)
	{
		// 交差点の区画線・導流帯を手で設定したノードは、保存・読込で線の端・線種・導流帯の形がそのまま残る。
		RoadNetwork source; const Vec3 center{500,30,500}; const int node=source.addNode(center);
		Array<int> edges;
		for (const double angle:{0.0,Math::HalfPi,Math::Pi})
		{
			const Vec3 end=center+Vec3{Cos(angle)*100,0,Sin(angle)*100};
			edges << *source.addEdge(node,source.addNode(end),center.lerp(end,1.0/3),center.lerp(end,2.0/3),RoadType::Arterial,4);
		}
		auto* authored=source.getNode(node);
		NodeMarkings::Set edited;
		edited.lines={NodeMarkingLine{{edges[0],-3.5f},{edges[2],1.75f},LineType::SolidWhite},NodeMarkingLine{{edges[0],0.0f},{edges[1],-1.75f},LineType::DashedWhiteThick}};
		edited.zones={NodeMarkingZone{0,1,NodeZonePattern::Zebra}};
		NodeMarkings::setCustom(*authored,edited);
		const FilePath path=U"TestResults/node_markings.bin";
		context.expect(RoadBinary::writeGlobal(path,source),U"Write a node with authored markings");
		for (const bool preserve:{false,true})
		{
			RoadNetwork restored;
			context.expect(RoadBinary::readGlobal(path,restored,preserve),U"Load authored node markings");
			const auto* node2=restored.getNode(node);
			const auto loaded=node2 && node2->customMarkings ? NodeMarkings::curves(*node2->customMarkings) : NodeMarkings::Set{};
			context.expect(node2 && node2->customMarkings && loaded.lines.size()==2 && loaded.zones.size()==1,U"Authored node markings survive save and load");
			if (!node2 || loaded.lines.size()!=2 || loaded.zones.size()!=1) { continue; }
			context.expect(loaded.lines[1].from.edgeId==edges[0] && loaded.lines[1].to.edgeId==edges[1] && loaded.lines[1].to.lateral==-1.75f
				&& loaded.lines[1].type==LineType::DashedWhiteThick,U"Line ends and line type are exact");
			context.expect(loaded.zones[0].leftLine==0 && loaded.zones[0].rightLine==1 && loaded.zones[0].pattern==NodeZonePattern::Zebra,U"Zone boundaries and pattern are exact");
			const auto set=NodeMarkings::effective(restored,node);
			context.expect(set.lines.size()==2 && set.zones.size()==1,U"Authored markings replace the automatic ones");
		}
	});

	runner.add(U"Comprehensive.SignalMovementIdentityRoundTrip",[](TestContext& context)
	{
		RoadNetwork source; const Vec3 center{500,30,500}; const int node=source.addNode(center);
		for (const double angle:{0.0,.32,Math::Pi,Math::Pi+.21,Math::HalfPi})
		{
			const Vec3 end=center+Vec3{Cos(angle)*100,0,Sin(angle)*100};
			source.addEdge(node,source.addNode(end),center.lerp(end,1.0/3),center.lerp(end,2.0/3),RoadType::Arterial,4);
		}
		const int retired=source.addNode({900,30,900}); source.getNode(retired)->nextConnectionId=97;
		auto* original=source.getNode(node); original->attachments.reverse(); source.rebuildLaneConnections(node);
		context.expect(original->laneConnections.size()>4,U"Roundtrip fixture has several distinct logical movements");
		if (original->laneConnections.size()<5) { return; }
		SignalPlacement authored{U"signal_3lamp"}; authored.yawOffset=.75f;
		SignalPhaseDef first,second; first.duration=37; second.duration=11;
		for (size_t index=0;index<original->laneConnections.size();++index)
		{
			original->laneConnections[index].id=2000+static_cast<int>(index)*3;
			if (index+1<original->laneConnections.size())
			{
				(index%2==0 ? first : second).greenConnectionIds << original->laneConnections[index].id;
			}
		}
		SignalPhaseDef allRed; allRed.duration=19; first.greenConnectionIds.reverse();
		second.greenConnectionIds << first.greenConnectionIds.front();
		authored.phases={second,allRed,first}; original->signalPlacement=authored; original->nextConnectionId=10000;
		original->attachments.front().control=TrafficControl::Stop;
		const int omitted=original->laneConnections.back().id;
		const FilePath path=U"TestResults/signal_movement_identity.bin";
		context.expect(RoadBinary::writeGlobal(path,source),U"Write authored movement identities and retired-ID counter");
		const auto bytes=[](const FilePath& file)
		{
			BinaryReader reader{file}; Array<uint8> result(static_cast<size_t>(reader.size()));
			reader.read(result.data(),reader.size()); return result;
		};
		const auto originalBytes=bytes(path);
		for (const bool preserve:{false,true})
		{
			RoadNetwork restored; const bool loaded=RoadBinary::readGlobal(path,restored,preserve);
			context.expect(loaded,U"Load a signal snapshot in both global-load modes"); if (!loaded) { continue; }
			const auto* current=restored.getNode(node);
			context.expect(current && current->signalPlacement.has_value(),U"Authored signal is retained"); if (!current || !current->signalPlacement) { continue; }
			context.expectEqual(current->nextConnectionId,10000,U"Retired movement IDs are never reused after load");
			context.expectEqual(restored.getNode(retired)->nextConnectionId,97,U"Zero-connection nodes also retain retired-ID history");
			context.expectEqual(current->laneConnections.size(),original->laneConnections.size(),U"Saved attachment ordering reconstructs the same movement set");
			for (const auto& before:original->laneConnections)
			{
				const auto it=std::find_if(current->laneConnections.begin(),current->laneConnections.end(),[&](const LaneConnection& after)
				{
					return before.fromEdgeId==after.fromEdgeId && before.fromLaneIndex==after.fromLaneIndex && before.toEdgeId==after.toEdgeId && before.toLaneIndex==after.toLaneIndex;
				});
				context.expect(it!=current->laneConnections.end() && it->id==before.id,U"Each full logical movement retains its exact persisted ID");
			}
			const auto& signal=*current->signalPlacement;
			context.expect(signal.yawOffset==authored.yawOffset && signal.phases.size()==authored.phases.size(),U"Placement and authored phase count survive without defaults replacing them");
			for (size_t phase=0;phase<Min(signal.phases.size(),authored.phases.size());++phase)
			{
				context.expect(signal.phases[phase].duration==authored.phases[phase].duration && signal.phases[phase].greenConnectionIds==authored.phases[phase].greenConnectionIds,U"Custom timings and selected movements remain exact");
				context.expect(!signal.phases[phase].greenConnectionIds.includes(omitted),U"An intentionally unserved movement is not silently assigned green");
			}
			context.expect(current->attachments.front().control==TrafficControl::Stop,U"Authored approach control survives identity restoration");
			if (preserve)
			{
				const FilePath again=U"TestResults/signal_movement_identity_again.bin";
				context.expect(RoadBinary::writeGlobal(again,restored),U"Re-save the exact restored signal snapshot");
				context.expect(bytes(again)==originalBytes,U"Movement ordering, allocation history, phases and road state re-save byte exactly");
			}
			const Vec3 end{400,30,430}; const int newEndpoint=restored.addNode(end);
			restored.addEdge(node,newEndpoint,center.lerp(end,1.0/3),center.lerp(end,2.0/3),RoadType::Arterial,4);
			HashSet<int> originalIds; for (const auto& connection:original->laneConnections) { originalIds.insert(connection.id); }
			for (const auto& connection:restored.getNode(node)->laneConnections)
			{
				context.expect(originalIds.contains(connection.id) || connection.id>=10000,U"Post-load edits cannot reuse retired movement IDs");
			}
		}
		const uint32 magic=0x4449434Cu; size_t trailer=originalBytes.size();
		for (size_t index=0;index+sizeof(magic)<=originalBytes.size();++index)
		{
			uint32 value=0; std::memcpy(&value,originalBytes.data()+index,sizeof(value)); if (value==magic) { trailer=index; }
		}
		context.expect(trailer<originalBytes.size(),U"Current global snapshots have the required tagged identity trailer");
		if (trailer==originalBytes.size()) { return; }
		Array<uint8> legacyBytes=originalBytes; legacyBytes.resize(trailer); const uint16 legacyVersion=19;
		// v19 はこの交差点にある唯一の信号の yawOffset の直後にフェーズ数が続く。
		const auto signalId=authored.signalDefId.toUTF8();
		const auto idPos=std::search(legacyBytes.begin(),legacyBytes.end(),signalId.begin(),signalId.end());
		const size_t controlOffset=static_cast<size_t>(idPos-legacyBytes.begin())+signalId.size()+sizeof(authored.yawOffset);
		context.expect(controlOffset<legacyBytes.size(),U"Locate the signal record before removing its v25 pedestrian control byte");
		if (controlOffset>=legacyBytes.size()) { return; }
		legacyBytes.erase(legacyBytes.begin()+controlOffset);
		std::memcpy(legacyBytes.data()+sizeof(uint32),&legacyVersion,sizeof(legacyVersion));
		const FilePath legacyPath=U"TestResults/signal_identity_legacy.bin";
		{ BinaryWriter writer{legacyPath}; writer.write(legacyBytes.data(),static_cast<int64>(legacyBytes.size())); }
		RoadNetwork legacy; context.expect(RoadBinary::readGlobal(legacyPath,legacy,true),U"Legacy missing-identity fixture still loads for inspection");
		String legacyReason;
		context.expect(!RoadBinary::writeGlobal(path,legacy,&legacyReason),U"Legacy missing signal identities are refused rather than guessed or reset");
		context.expect(legacyReason.contains(U"旧形式") && legacyReason.contains(U"新規生成"),U"Legacy refusal explains the supported recovery path");
		context.expect(bytes(path)==originalBytes && bytes(legacyPath)==legacyBytes,U"Rejected legacy save preserves both original source and existing destination");
		const auto* legacyNode=legacy.getNode(node);
		context.expect(legacyNode && legacyNode->signalPlacement && legacyNode->signalPlacement->phases.size()==authored.phases.size(),U"Refusal does not replace legacy authored phases");
		if (legacyNode && legacyNode->signalPlacement && legacyNode->signalPlacement->phases.size()==authored.phases.size())
		{
			for (size_t phase=0;phase<authored.phases.size();++phase)
			{
				context.expect(legacyNode->signalPlacement->phases[phase].duration==authored.phases[phase].duration && legacyNode->signalPlacement->phases[phase].greenConnectionIds==authored.phases[phase].greenConnectionIds,U"Rejected save leaves custom timings and raw legacy references untouched");
			}
		}
		const FilePath malformed=U"TestResults/signal_identity_malformed.bin";
		const auto reject=[&](const Array<uint8>& data)
		{
			{ BinaryWriter writer{malformed}; writer.write(data.data(),static_cast<int64>(data.size())); }
			RoadNetwork rejected; context.expect(!RoadBinary::readGlobal(malformed,rejected,true),U"Malformed identity trailer fails rather than silently defaulting or remapping");
		};
		for (const size_t length:{trailer,trailer+4,trailer+6,trailer+10,trailer+14,trailer+18,trailer+22,originalBytes.size()-1})
		{
			Array<uint8> truncated=originalBytes; truncated.resize(length); reject(truncated);
		}
		const auto corrupt=[&](size_t offset,int32 value)
		{
			Array<uint8> data=originalBytes; std::memcpy(data.data()+offset,&value,sizeof(value)); reject(data);
		};
		corrupt(trailer,0); corrupt(trailer+4,99); corrupt(trailer+6,0); corrupt(trailer+14,0); corrupt(trailer+18,0);
		const size_t firstMovement=trailer+22;
		for (const size_t offset:{size_t{0},size_t{4},size_t{8},size_t{12},size_t{16}}) { corrupt(firstMovement+offset,-1); }
		int32 firstId=0; std::memcpy(&firstId,originalBytes.data()+firstMovement,sizeof(firstId)); corrupt(firstMovement+20,firstId);
		Array<uint8> duplicateKey=originalBytes; std::memcpy(duplicateKey.data()+firstMovement+24,duplicateKey.data()+firstMovement+4,16); reject(duplicateKey);
		Array<uint8> trailing=originalBytes; trailing << uint8{1}; reject(trailing);
		corrupt(30,-1); corrupt(30,1);
		Array<uint8> substituted=originalBytes; const int32 unrelatedId=999;
		std::memcpy(substituted.data()+substituted.size()-12,&unrelatedId,sizeof(unrelatedId));
		{ BinaryWriter writer{malformed}; writer.write(substituted.data(),static_cast<int64>(substituted.size())); }
		RoadNetwork appended; RoadNode unrelated; unrelated.id=unrelatedId; unrelated.position={1000,30,1000}; unrelated.nextConnectionId=51;
		appended.addNodeRaw(unrelated);
		context.expect(!RoadBinary::readGlobal(malformed,appended,true),U"A trailer cannot substitute an unrelated preexisting node for a saved empty node");
		context.expectEqual(appended.getNode(unrelatedId)->nextConnectionId,51,U"Rejected identity trailer cannot overwrite an unrelated node counter");
		original->signalPlacement->phases.front().greenConnectionIds << 999999;
		String reason;
		context.expect(!RoadBinary::writeGlobal(path,source,&reason),U"Writer rejects stale green references before truncating the destination");
		context.expect(reason.contains(U"交差点 0") && reason.contains(U"フェーズ 1") && reason.contains(U"接続 999999"),U"Failure identifies the exact node, phase and absent connection rather than a generic file error");
		context.expect(reason.contains(U"旧形式") && reason.contains(U"新規生成"),U"Failure gives conditional legacy guidance without inventing a phase remap");
		context.expect(bytes(path)==originalBytes,U"Rejected snapshot write leaves the previously valid file intact");
		RoadNetwork empty; const FilePath emptyPath=U"TestResults/signal_identity_empty.bin";
		context.expect(RoadBinary::writeGlobal(emptyPath,empty,&reason),U"Empty graphs still write the required v20 trailer");
		context.expect(reason.isEmpty(),U"Successful retry clears a previous failure reason");
		RoadNetwork emptyRestored; context.expect(RoadBinary::readGlobal(emptyPath,emptyRestored,true),U"Empty v20 snapshot loads with an empty identity table");
		Array<uint8> truncatedEmpty=bytes(emptyPath); truncatedEmpty.pop_back(); reject(truncatedEmpty);
	});

	runner.add(U"Comprehensive.SignalDeadEndSave",[](TestContext& context)
	{
		RoadNetwork roads; const Vec3 center{500,30,500}; const int node=roads.addNode(center); Array<int> edges;
		for (int arm=0;arm<4;++arm)
		{
			const double angle=arm*Math::HalfPi; const Vec3 end=center+Vec3{Cos(angle)*100,0,Sin(angle)*100};
			edges << *roads.addEdge(node,roads.addNode(end),center.lerp(end,1.0/3),center.lerp(end,2.0/3),RoadType::Arterial,4);
		}
		context.expect(roads.getNode(node)->signalPlacement.has_value(),U"Deletion fixture begins with a signal");
		SignalPhaseDef allRed; allRed.duration=23; roads.getNode(node)->signalPlacement->phases << allRed;
		for (const int edge:edges)
		{
			roads.removeEdge(edge);
			context.expect(RoadBinary::writeGlobal(U"TestResults/signal_dead_end.bin",roads),U"Deleting signal approaches down to one or zero roads remains saveable");
		}
		const auto* empty=roads.getNode(node);
		context.expect(empty->laneConnections.isEmpty(),U"The junction no longer has movements");
		context.expect(empty->signalPlacement->phases.size()==1 && empty->signalPlacement->phases.front().greenConnectionIds.isEmpty() && empty->signalPlacement->phases.front().duration==23,U"Intentional empty all-red phase and its timing are retained");
	});

	runner.add(U"Comprehensive.SignalHighEdgeIdentity",[](TestContext& context)
	{
		RoadNetwork roads; const Vec3 center{500,30,500}; const int node=roads.addNode(center); int first=-1;
		for (int arm=0;arm<3;++arm)
		{
			const double angle=arm*Math::HalfPi; const Vec3 end=center+Vec3{Cos(angle)*100,0,Sin(angle)*100};
			const int edge=*roads.addEdge(node,roads.addNode(end),center.lerp(end,1.0/3),center.lerp(end,2.0/3),RoadType::Arterial,4);
			if (arm==0) { first=edge; }
		}
		RoadEdge high=*roads.getEdge(first); const Vec3 end=center+Vec3{0,0,-100};
		high.id=first+65536; high.nodeB=roads.addNode(end); high.ctrlA=center.lerp(end,1.0/3); high.ctrlB=center.lerp(end,2.0/3);
		roads.addEdgeRaw(high);
		const auto before=roads.getNode(node)->laneConnections; roads.rebuildLaneConnections(node);
		const auto& after=roads.getNode(node)->laneConnections; HashSet<int> ids;
		for (const auto& connection:after) { ids.insert(connection.id); }
		context.expectEqual(ids.size(),after.size(),U"Edges separated by65536 cannot alias distinct movement IDs");
		for (const auto& original:before)
		{
			const auto it=std::find_if(after.begin(),after.end(),[&](const LaneConnection& current)
			{
				return current.fromEdgeId==original.fromEdgeId && current.fromLaneIndex==original.fromLaneIndex && current.toEdgeId==original.toEdgeId && current.toLaneIndex==original.toLaneIndex;
			});
			context.expect(it!=after.end() && it->id==original.id,U"Full-width edge identity survives unchanged connectivity rebuild");
		}
	});

	runner.add(U"Comprehensive.ZoomTerrainShading",[](TestContext& context)
	{
		const FilePath directory=FileSystem::CurrentDirectory();
		struct Restore {FilePath path;~Restore(){FileSystem::ChangeCurrentDirectory(path);}} restore{directory};
		FileSystem::ChangeCurrentDirectory(directory+U"../../App/");RegisterAssets();
		CityLighting lighting;context.expect(lighting.initialize(),U"Production terrain shader loads");
		const Size size{320,240};const RenderTexture target{size,TextureFormat::R8G8B8A8_Unorm_SRGB,HasDepth::Yes};
		JSON report;report[U"cases"]=Array<JSON>{};
		Optional<double> openSlopeBrightness;
		for(const auto [height,forested]:{std::pair{10.0f,false},std::pair{60.0f,false},std::pair{1500.0f,false},std::pair{2300.0f,false},std::pair{500.0f,false},std::pair{500.0f,true}})
		{
			World world;flatWorld(world,height);RoadNetwork roads;WorldRenderer renderer;renderer.setAsyncTerrain(false);renderer.setTerrainShader(lighting.terrainShader());
			// 地表の陰影だけを比べる。斜面の農業地域には森が育つが、樹木は地域LODの対象外。
			renderer.setWoodlandEnabled(false);
			const Vec3 focus{33280,height,33280};
			if(height==500)
			{
				for(int z=31;z<=33;++z) { for(int x=31;x<=33;++x)
				{
					auto* chunk=world.getChunk({x,z});
					for(int row=0;row<=HEIGHT_CELLS;++row) { for(int col=0;col<=HEIGHT_CELLS;++col)
					{
						const double px=x*CHUNK_SIZE+col*(static_cast<double>(CHUNK_SIZE)/HEIGHT_CELLS),pz=z*CHUNK_SIZE+row*(static_cast<double>(CHUNK_SIZE)/HEIGHT_CELLS);
						chunk->heightMap[row][col]=static_cast<float>(height+(px-focus.x)*.25+(pz-focus.z)*.10);
					} }
					chunk->heightMin=chunk->heightMap[0][0];chunk->heightMax=chunk->heightMap[HEIGHT_CELLS][HEIGHT_CELLS];
				} }
			}
			// 森林被覆を公開すると、詳細地形も地域LODの地形も同じ値で斜面を林冠の色にする。
			if (forested) { VegetationProfile::ForestCover::publish(std::make_shared<const VegetationProfile::ForestCover>(world)); }
			world.update(focus);Array<double> means;Array<Image> frames;
			for(const double clearance:{4499.0,4501.0})
			{
				const BasicCamera3D camera{size,8_deg,focus+Vec3{0,clearance,-1},focus};
				lighting.update(camera,focus,Vec3{-.4,1,-.3}.normalized(),1,1,[](Vec3,double){});
				{const ScopedRenderTarget3D scope{target.clear(Palette::Black)};const ScopedRenderStates3D state{DepthStencilState::DepthTestWrite};Graphics3D::SetCameraTransform(camera);Graphics3D::SetGlobalAmbientColor(ColorF{.5});Graphics3D::SetSunColor(ColorF{.8});Graphics3D::SetSunDirection(Vec3{-.4,1,-.3}.normalized());lighting.bind();renderer.render(world,roads,camera);}
				Graphics3D::Flush();Image pixels;target.readAsImage(pixels);double sum=0;
				for(int y=60;y<180;++y) { for(int x=80;x<240;++x) {const auto c=pixels[y][x];sum+=(c.r+c.g+c.b)/3.0;} }
				means << sum/19200;frames << pixels;
				pixels.save(directory+U"Screenshot/zoom_terrain_{}_{}.png"_fmt(static_cast<int>(height),static_cast<int>(clearance)));
			}
			double difference=0;for(int y=60;y<180;++y) { for(int x=80;x<240;++x) {const auto a=frames[0][y][x],b=frames[1][y][x];difference+=(Abs(int(a.r)-int(b.r))+Abs(int(a.g)-int(b.g))+Abs(int(a.b)-int(b.b)))/3.0;} }
			difference/=19200;JSON row;row[U"height"]=height;row[U"forested"]=forested;row[U"meanBrightness"]=means;row[U"meanChannelDifference"]=difference;report[U"cases"].push_back(row);
			context.expect(difference<3,U"Zooming past the regional terrain threshold preserves ground shading at altitude {} forested={} (difference {:.2f})"_fmt(height,forested,difference));
			if (height==500 && !forested) { openSlopeBrightness=(means[0]+means[1])*.5; }
			if (forested)
			{
				VegetationProfile::ForestCover::publish(nullptr);
				context.expect(openSlopeBrightness && (means[0]+means[1])*.5<*openSlopeBrightness-5,U"Forested slopes keep a canopy colour in both the detailed and the regional terrain");
			}
		}
		report.save(directory+U"TestResults/zoom_terrain_shading.json");Graphics3D::SetSunColor(ColorF{1});
	});

	runner.add(U"Comprehensive.RegionalTerrain",[](TestContext& context)
	{
		World world;flatWorld(world);const auto data=RegionalTerrain::build(world);
		context.expect(data.vertices.size()==513*513 && data.indices.size()==512*512*2,U"Regional terrain covers all 64 km at bounded complexity");
		for(const auto& vertex:data.vertices) { if(InRange(vertex.pos.x,32000.0f,33700.0f) && InRange(vertex.pos.z,32000.0f,33700.0f)) { context.expectNear(vertex.pos.y,30,.01,U"Regional vertices retain the actual terrain height"); } }
		GameCamera camera;camera.setState({32768,30,32768},60000,0,1.4f);const auto labels=TownBillboards::layout({{{32768,55,32768},U"山里市",2,U"Yamazato-shi"}},camera,{1280,800},Font{18});context.expect(!labels.isEmpty(),U"City labels remain visible at the maximum overview distance");
	});

	runner.add(U"Comprehensive.SettlementQuarterAndMargin",[](TestContext& context)
	{
		int retained=0;
		for(int index=0;index<10000;++index) { retained+=SettlementPlacement::retainRuralSite(42,{(index%100)*480.0,(index/100)*480.0}); }
		context.expect(InRange(retained,2300,2700),U"Stable location sampling retains one quarter of town and village candidates");
		Array<SettlementPlacement::Candidate> candidates;
		for(int z=0;z<=12000;z+=480) { for(int x=0;x<=12000;x+=480) { candidates << SettlementPlacement::Candidate{{x,z},.7f}; } }
		int count=0;
		for(uint64 seed:{7,42,130,2026})
		{
			for(const auto& site:SettlementPlacement::generate(seed,candidates,{0,0,12000,12000},[](Vec2){return 20.0;}))
			{
				++count;context.expect(InRange(site.center.x,1000.0,11000.0) && InRange(site.center.y,1000.0,11000.0),U"All city, town and village centers avoid the outer kilometre");
			}
		}
		context.expect(count>5,U"Margin validation examines actual generated settlements");
		JSON report;report[U"retainedOf10000"]=retained;report[U"settlements"]=count;report.save(U"TestResults/quarter_settlements.json");
	});
	runner.add(U"Comprehensive.LocalMapTunnel",[](TestContext& context)
	{
		LocalMapView local;local.center={32768,32768};local.zoomIndex=0;
		const RectF rect{0,0,400,428};const Font font{14};const Texture terrain{Image{16,16,Color{100,140,100}}};
		const RenderTexture target{Size{400,428}};Array<int> white;
		for(bool tunnel:{false,true})
		{
			WorldMapView data;data.streets={WorldMapView::Stroke{{{32268,32868},{33268,32868}},{32268,32860,1000,16},6,0,tunnel}};
			{const ScopedRenderTarget2D scope{target.clear(Palette::Black)};local.draw(rect,terrain,font,data);}
			Graphics2D::Flush();Image pixels;target.readAsImage(pixels);int count=0;
			const int row=static_cast<int>(local.toScreen({32768,32868},rect).y);
			for(int x=40;x<360;++x) { count+=pixels[row][x].r>230 && pixels[row][x].g>230; }
			white << count;
		}
		context.expect(white[0]>300 && white[1]>100 && white[1]<white[0]*.8,U"The local map shares the tunnel dash pattern with the expanded map");
	});
	runner.add(U"Comprehensive.PaletteOwnsBufferedInput",[](TestContext& context)
	{
		CommandPalette palette;palette.open();(void)palette.update();
		GameInput::buffer=KeyboardActionBuffer{};GameInput::buffer.update({{0,0,KeyW.code(),true,false}},true);
		context.expect(GameInput::keyboardBlocked() && !GameInput::down(KeyW),U"Palette input cannot also move the camera");
		GameInput::buffer=KeyboardActionBuffer{};GameInput::buffer.update({{0,0,KeyTab.code(),true,false}},true);
		palette.input=U"/road status set 1446 p";(void)palette.update();
		context.expect(palette.input==U"/road status set 1446 planned",U"A short Tab press completes arguments without discarding the road ID");
		GameInput::buffer=KeyboardActionBuffer{};GameInput::buffer.update({{0,0,KeyEnter.code(),true,false}},true);
		context.expect(palette.update()==Optional<String>{palette.input},U"A buffered Enter executes the visible command once");
		GameInput::buffer=KeyboardActionBuffer{};GameInput::buffer.update({{0,0,KeyEscape.code(),true,false}},true);(void)palette.update();
		context.expect(!palette.visible,U"A buffered Escape closes the palette");
		GameInput::buffer=KeyboardActionBuffer{};GameInput::textOwnedFrame=false;
	});
	runner.add(U"Comprehensive.PartialTunnelCartography",[](TestContext& context)
	{
		RegisterAssets();World world;flatWorld(world);RoadNetwork roads;TrainNetwork trains;GameCamera camera;
		const Vec3 a{33000,30,33000},b{33700,30,33000};const int edge=*roads.addEdge(roads.addNode(a),roads.addNode(b),a.lerp(b,1.0/3),a.lerp(b,2.0/3));
		roads.getEdge(edge)->edgeState=EdgeState::Existing;roads.getEdge(edge)->tunnel=true;
		for(int z=31;z<=33;++z) { for(int x=31;x<=33;++x)
		{
			auto* chunk=world.getChunk({x,z});
			for(int row=0;row<=HEIGHT_CELLS;++row) { for(int col=0;col<=HEIGHT_CELLS;++col)
			{
				const double px=x*CHUNK_SIZE+col*(static_cast<double>(CHUNK_SIZE)/HEIGHT_CELLS);
				chunk->heightMap[row][col]=InRange(px,33200.0,33500.0) ? 70.0f : 30.0f;
			} }
		} }
		MinimapRenderer map;map.buildTerrainTexture(world);map.openFullScreen(camera,roads,trains,{});
		double solid=0,dashed=0;
		for(const auto& stroke:map.mapView().streets)
		{
			for(size_t i=1;i<stroke.points.size();++i) { (stroke.tunnel ? dashed : solid)+=stroke.points[i].distanceFrom(stroke.points[i-1]); }
		}
		context.expect(solid>300 && dashed>250 && dashed<350,U"Only the covered middle of a partly tunneled road is dashed");
		context.expectNear(solid+dashed,700,.1,U"Portal splitting neither drops nor duplicates road lengths");
	});
	runner.add(U"Comprehensive.ViaductPiersRendered",[](TestContext& context)
	{
		const FilePath directory=FileSystem::CurrentDirectory();struct Restore {FilePath path;~Restore(){FileSystem::ChangeCurrentDirectory(path);}} restore{directory};FileSystem::ChangeCurrentDirectory(directory+U"../../App/");
		RegisterAssets();World world;flatWorld(world);RoadNetwork roads;
		const Vec3 a{33000,50,33000},b{33045,50,33000};const int edge=*roads.addEdge(roads.addNode(a),roads.addNode(b),a.lerp(b,1.0/3),a.lerp(b,2.0/3));
		roads.getEdge(edge)->edgeState=EdgeState::Existing;roads.getEdge(edge)->useElevation=true;roads.generatePiersForEdge(edge,world);
		const Size size{640,480};const BasicCamera3D camera{size,45_deg,Vec3{33022.5,40,32940},Vec3{33022.5,40,33000}};
		const RenderTexture target{size,TextureFormat::R8G8B8A8_Unorm_SRGB,HasDepth::Yes};RoadRenderer renderer;
		context.expect(renderer.loadAssets(),U"Production pier and pavement assets load");
		{const ScopedRenderTarget3D scope{target.clear(ColorF{.01})};const ScopedRenderStates3D state{DepthStencilState::DepthTestWrite};Graphics3D::SetCameraTransform(camera);Graphics3D::SetGlobalAmbientColor(ColorF{.7});renderer.render(roads,world,ViewFrustum{camera,1000},camera.getEyePosition());}
		Graphics3D::Flush();Image image;target.readAsImage(image);int supports=0;
		for(int y=180;y<330;++y) { for(int x=60;x<580;++x) { supports+=image[y][x].r>40; } }
		context.expect(supports>300,U"Actual road renderer shows supports between the ground and deck");
		image.save(directory+U"Screenshot/comprehensive_piers.png");
	});
	runner.add(U"Comprehensive.ViaductUndersideRendered",[](TestContext& context)
	{
		// 門型の橋脚を道路から見上げ、梁・床版の下面が抜けて背景が見えないことを確かめる。
		const FilePath directory=FileSystem::CurrentDirectory();struct Restore {FilePath path;~Restore(){FileSystem::ChangeCurrentDirectory(path);}} restore{directory};FileSystem::ChangeCurrentDirectory(directory+U"../../App/");
		RegisterAssets();World world;flatWorld(world);RoadNetwork roads;
		const double ground=world.sampleHeight(33000,33000);
		const auto addRoad=[&](Vec3 a,Vec3 b) { const int id=*roads.addEdge(roads.addNode(a),roads.addNode(b),a.lerp(b,1.0/3),a.lerp(b,2.0/3));roads.getEdge(id)->edgeState=EdgeState::Existing;return id; };
		const int viaduct=addRoad({33000,ground+10,33000},{33120,ground+10,33000});roads.getEdge(viaduct)->useElevation=true;
		addRoad({32950,ground,33000},{33170,ground,33000});
		const auto summary=PierLayout::placeAll(roads,world);
		context.expect(summary.portals>0,U"The view has portal frames");
		const Size size{640,480};RoadRenderer renderer;context.expect(renderer.loadAssets(),U"Production road assets load");
		const RenderTexture target{size,TextureFormat::R8G8B8A8_Unorm_SRGB,HasDepth::Yes};
		Array<std::pair<String,BasicCamera3D>> views;
		views << std::pair{String{U"along"},BasicCamera3D{size,60_deg,Vec3{33030,ground+1.6,33000},Vec3{33055,ground+10,33000}}};
		views << std::pair{String{U"up"},BasicCamera3D{size,60_deg,Vec3{33060,ground+1.6,33000},Vec3{33061,ground+10,33000}}};
		for(const auto& [name,camera]:views)
		{
			{const ScopedRenderTarget3D scope{target.clear(ColorF{1,0,1})};const ScopedRenderStates3D state{DepthStencilState::DepthTestWrite};Graphics3D::SetCameraTransform(camera);Graphics3D::SetGlobalAmbientColor(ColorF{.7});renderer.render(roads,world,ViewFrustum{camera,1000},camera.getEyePosition());}
			Graphics3D::Flush();Image image;target.readAsImage(image);image.save(directory+U"Screenshot/viaduct_underside_{}.png"_fmt(name));
			// 床版の幅の内側（画面の中央の帯）に背景色が残っていない。
			int holes=0;for(int y=0;y<(name==U"up" ? size.y : 200);++y) { for(int x=290;x<350;++x) { const Color c=image[y][x];holes+=c.r>240 && c.g<20 && c.b>240; } }
			context.expect(holes==0,U"{}: the deck underside is closed ({} background pixels)"_fmt(name,holes));
		}
	});
	runner.add(U"Comprehensive.PreloadedRoadShadows",[](TestContext& context)
	{
		const FilePath directory=FileSystem::CurrentDirectory();struct Restore {FilePath path;~Restore(){FileSystem::ChangeCurrentDirectory(path);}} restore{directory};FileSystem::ChangeCurrentDirectory(directory+U"../../App/");
		RegisterAssets();World world;flatWorld(world);RoadNetwork roads;
		for(double x:{33000.0,33300.0})
		{
			const Vec3 a{x,30,33000},b{x+45,30,33000};const int id=*roads.addEdge(roads.addNode(a),roads.addNode(b),a.lerp(b,1.0/3),a.lerp(b,2.0/3));roads.getEdge(id)->edgeState=EdgeState::Existing;
		}
		RoadRenderer renderer;context.expect(renderer.loadAssets(),U"Preload comparison uses real road assets");const Size size{640,480};const RenderTexture target{size,TextureFormat::R8G8B8A8_Unorm_SRGB,HasDepth::Yes};
		const BasicCamera3D first{size,45_deg,Vec3{33022,50,32960},Vec3{33022,30,33000}};
		{const ScopedRenderTarget3D scope{target.clear(ColorF{.01})};const ScopedRenderStates3D state{DepthStencilState::DepthTestWrite};Graphics3D::SetCameraTransform(first);renderer.render(roads,world,ViewFrustum{first,1000},first.getEyePosition());}Graphics3D::Flush();
		const BasicCamera3D light{size,60_deg,Vec3{33150,400,32999},Vec3{33150,30,33000}};Array<Image> images;
		for(bool preload:{false,true})
		{
			if(preload) { renderer.preloadFallbacks(roads,world); }
			{const ScopedRenderTarget3D scope{target.clear(ColorF{.01})};const ScopedRenderStates3D state{DepthStencilState::DepthTestWrite};Graphics3D::SetCameraTransform(light);renderer.renderShadowCasters({33150,30,33000},1000);}Graphics3D::Flush();Image image;target.readAsImage(image);images << std::move(image);
		}
		int different=0,visible=0;
		for(int y=0;y<size.y;++y) { for(int x=0;x<size.x;++x) { different+=images[0][y][x]!=images[1][y][x];visible+=images[0][y][x].r>40; } }
		context.expect(visible>100 && different==0,U"Preparing unseen roads adds no shadow draw geometry and preserves the rendered image");
	});
}
