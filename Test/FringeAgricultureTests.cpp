#include "TestCases.hpp"
#include "TestRunner.hpp"
#include "src/gen/DistrictRoads.hpp"
#include "src/gen/AgriculturalLayout.hpp"
#include "src/gen/StreetProfile.hpp"
#include "src/road/RoadPlanDraft.hpp"
#include "src/gen/ParcelGeometry.hpp"
#include "src/render/WorldRenderer.hpp"
#include "src/world/LandPlot.hpp"

namespace
{
	void flatChunk(World& world,Point coord)
	{
		world.installChunkDirect(coord,HeightMapResult{Grid<float>(HEIGHT_CELLS+1,HEIGHT_CELLS+1,20.0f),20,20});
	}
}

void registerFringeAgricultureTests(TestRunner& runner)
{
	runner.add(U"Morphology.CastleTownTransition",[](TestContext& context)
	{
		World world; world.reserveChunks(); world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		for (int z=29;z<=34;++z)
		{
			for (int x=29;x<=34;++x) { flatChunk(world,{x,z}); }
		}
		MapGenerator::Settlement settlement; settlement.center={32768,32768}; settlement.kind=MapGenerator::SettlementKind::RegionalCity;
		settlement.plan=UrbanMorphology::makePlan(UrbanMorphology::Origin::Castle,0,UrbanMorphology::Site{},42,true);
		RoadNetwork network; DistrictRoads::KaidoSegment kaido; kaido.passesThrough=true; kaido.dirAtCenter={1,0};
		DistrictRoads::generateSettlement(42,0,settlement,kaido,world,network);
		context.expect(settlement.plan.fringeStreets.size()>=24,U"Several exterior neighborhoods continue the old town streets");
		HashSet<int> depths;
		int frontage=0,connections=0,outer=0;
		double maximumDepth=0,nearDensity=0,farDensity=1;
		JSON report;
		int index=0;
		for (const auto& edge : network.edges())
		{
			if (edge.id<0) { continue; }
			const auto* a=network.getNode(edge.nodeA); const auto* b=network.getNode(edge.nodeB);
			if (!a || !b) { continue; }
			report[U"roads"][index++]=Array<double>{a->position.x-32768,a->position.z-32768,b->position.x-32768,b->position.z-32768};
		}
		for (const auto& street : settlement.plan.fringeStreets)
		{
			const Vec2 middle=(street.begin+street.end)*.5;
			const auto land=UrbanMorphology::sample(settlement.plan,middle);
			context.expect((land.district==UrbanMorphology::District::Housing || land.district==UrbanMorphology::District::PlannedHousing) && land.occupancy<.9,U"Outer streets have lower-density housing rather than an empty rectangular mask");
			const double depth=UrbanMorphology::outsideDepth(settlement.plan,middle);
			depths.insert(static_cast<int>(depth/40));
			frontage+=land.occupancy>0;
			maximumDepth=Max(maximumDepth,depth); outer+=depth>500;
			if (depth<150) { nearDensity=Max(nearDensity,land.occupancy); }
			if (depth>500) { farDensity=Min(farDensity,land.occupancy); }
		}
		for (const auto& node : network.nodes())
		{
			if (node.id<0) { continue; }
			const Vec2 offset{node.position.x-32768,node.position.z-32768};
			const Vec2 point{offset.dot(settlement.gridAxisX),offset.dot(settlement.gridAxisZ)};
			const bool fringe=settlement.plan.fringeStreets.any([&](const Line& street) { return Min(street.begin.distanceFrom(point),street.end.distanceFrom(point))<1; });
			if (fringe && settlement.plan.footprint.outlineDistance(point)>-60 && node.attachments.size()>=3) { ++connections; }
		}
		context.expect(depths.size()>=3 && connections>=8 && frontage>0,U"The urban edge has different depths and real connections into the core");
		context.expect(UrbanMorphology::sample(settlement.plan,{1400,1400}).occupancy==0,U"Fringe growth does not turn into a larger filled rectangle");
		context.expect(maximumDepth>500 && outer>=3,U"Residential streets extend through several belts outside the city");
		context.expect(nearDensity>.6 && farDensity<.32,U"Housing occupancy tapers along the real fringe streets");
		report[U"maximumDepth"]=maximumDepth; report[U"outerFrontages"]=outer;
		report[U"nearDensity"]=nearDensity; report[U"farDensity"]=farDensity;
		report[U"frontage"]=frontage; report[U"depthBands"]=static_cast<int>(depths.size()); report[U"connections"]=connections;
		report.save(U"TestResults/castle_transition.json");
	});
	runner.add(U"Morphology.RuralFrontageShortSegments",[](TestContext& context)
	{
		World world;world.reserveChunks();world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		for (int z=31;z<=33;++z) for (int x=31;x<=33;++x) { flatChunk(world,{x,z}); }
		MapGenerator::Settlement settlement;settlement.center={32768,32768};settlement.kind=MapGenerator::SettlementKind::LocalTown;
		settlement.plan=UrbanMorphology::makePlan(UrbanMorphology::Origin::Post,1,UrbanMorphology::Site{},42,true);
		RoadNetwork network;int previous=-1;
		for (int i=0;i<=40;++i)
		{
			const Vec3 position{32368.0+i*20.0,20,32768};
			const int node=network.addNode(position);
			if (previous>=0)
			{
				const Vec3 from=network.getNode(previous)->position;
				network.addEdge(previous,node,from+(position-from)/3,from+(position-from)*2/3,RoadType::Arterial,2);
			}
			previous=node;
		}
		DistrictRoads::KaidoSegment kaido;kaido.passesThrough=true;kaido.dirAtCenter={1,0};
		DistrictRoads::generateSettlement(42,0,settlement,kaido,world,network);
		int junctions=0;
		for (const auto& node:network.nodes()) if (node.id>=0 && node.attachments.size()>=3) { ++junctions; }
		context.expect(settlement.plan.frontageRoads && settlement.plan.ruralHomes.size()>=3,U"Short regional road segments support several rural side streets");
		context.expect(junctions>=3,U"Rural side streets connect at existing regional road nodes");
		int parallel = 0, dangling = 0;
		for (const auto& edge : network.edges())
		{
			if (edge.id < 0 || edge.roadType != RoadType::LocalRoad) { continue; }
			const Vec3 a = network.getNode(edge.nodeA)->position, b = network.getNode(edge.nodeB)->position;
			parallel += Abs(b.x - a.x) > Abs(b.z - a.z) * 3;
			dangling += network.getNode(edge.nodeA)->attachments.size() == 1 || network.getNode(edge.nodeB)->attachments.size() == 1;
		}
		context.expect(parallel >= 2 && dangling == 0,U"Post towns have a connected parallel back street instead of a row of dead-end teeth");
	});
	runner.add(U"Morphology.AgriculturalAccess",[](TestContext& context)
	{
		World world; world.reserveChunks(); world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		for (const Point coord : {Point{32,32},Point{35,32}})
		{
			flatChunk(world,coord); world.getChunk(coord)->zoneMap.fill(ZoneType::Agriculture);
		}
		RoadNetwork network;
		const Vec3 a{32768,20,32843},b{33792,20,32843};
		const int start=network.addNode(a,NodeType::Endpoint),end=network.addNode(b,NodeType::Endpoint);
		network.addEdge(start,end,a.lerp(b,1.0/3),a.lerp(b,2.0/3),RoadType::LocalRoad,2);
		const auto stats=AgriculturalLayout::generate(world,network,42);
		context.expect(stats.fields>=12 && stats.tracks>0 && stats.drains==stats.tracks*2,U"Farm plots have shared access tracks and a channel at every plot");
		context.expect(world.getChunk(Point{35,32})->landPatches.isEmpty(),U"An isolated agricultural island is not filled with unreachable fields");
		JSON report; int index=0,gateCount=0;
		for (const auto& patch : world.getChunk(Point{32,32})->landPatches)
		{
			JSON item; item[U"type"]=static_cast<int>(patch.type);
			int vertex=0;
			for (const auto& p : patch.polygon) { item[U"points"][vertex++]=Array<double>{p.x-32768,p.y-32768}; }
			report[U"patches"][index++]=item;
			if (patch.type==LandPatchType::FarmField || patch.type==LandPatchType::PaddyField)
			{
				context.expect(patch.polygon.size()>=4,U"Fields fit the spaces between actual farm roads");
				gateCount+=(patch.materialVariant & AgriculturalLayout::kManagedField)!=0;
			}
		}
		context.expect(gateCount>0,U"Managed plots preserve their bank entrance marker");
		report[U"fields"]=stats.fields; report[U"tracks"]=stats.tracks; report[U"disconnected"]=stats.disconnected;
		report.save(U"TestResults/agricultural_access.json");
	});
	runner.add(U"Morphology.TownAlignedAgriculture",[](TestContext& context)
	{
		World world; world.reserveChunks(); world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		for (int y=32;y<=33;++y) { for (int x=32;x<=33;++x) { flatChunk(world,{x,y}); world.getChunk(Point{x,y})->zoneMap.fill(ZoneType::Agriculture); } }
		Array<AgriculturalLayout::Frame> frames;
		for (int i=0;i<2;++i)
		{
			AgriculturalLayout::Frame frame;
			const double angle=i==0 ? Math::Pi/6 : -Math::Pi/12;
			frame.center={33024+i*1536,33792}; frame.origin={32768+i*2048,32768};
			frame.axisX={Cos(angle),Sin(angle)}; frame.axisZ={-Sin(angle),Cos(angle)};
			frame.plotSize={144,28}; frames << frame;
		}
		RoadNetwork network;
		const Vec3 a{32768,20,33600},b{34816,20,33600};
		const int start=network.addNode(a,NodeType::Endpoint),end=network.addNode(b,NodeType::Endpoint);
		network.addEdge(start,end,a.lerp(b,1.0/3),a.lerp(b,2.0/3),RoadType::LocalRoad,2);
		const auto stats=AgriculturalLayout::generate(world,network,42,frames);
		context.expect(stats.fields>30 && stats.tracks>0,U"Both village surroundings retain fields alongside real roads");
		Array<Polygon> fields;int irregular=0;Array<Vec2> homes;
		for (int y=32;y<=33;++y) { for (int x=32;x<=33;++x)
		{
			const auto* chunk=world.getChunk(Point{x,y});
			for (int row=0;row<ZONE_CELLS;++row) { for (int col=0;col<ZONE_CELLS;++col)
			{
				const auto& building=chunk->buildingGrid[{col,row}];if (building.type==BuildingType::RuralHouse) { homes << Vec2{(x*ZONE_CELLS+col+.5)*16+building.offsetX,(y*ZONE_CELLS+row+.5)*16+building.offsetZ}; }
			} }
			for (const auto& patch:chunk->landPatches)
			{
				context.expect(patch.type!=LandPatchType::FarmTrack,U"Farm access is a road, never a land patch");
				if (patch.type==LandPatchType::PaddyField || patch.type==LandPatchType::FarmField) { fields << Polygon{patch.polygon};irregular+=patch.polygon.size()>4; }
			}
		} }
		bool overlap=false,served=true;
		for (size_t i=0;i<fields.size();++i)
		{
			// 道路から400m以上離れた平野のほ場整備の格子だけは、家から1200mまでの通い耕作を認める（仕様24章）。
			const double reach=Abs(fields[i].centroid().y-33600)>400 ? 1200 : 500;
			bool nearby=false;for (const Vec2 home:homes) { bool all=true;for (const auto point:fields[i].outer()) { all &= point.distanceFrom(home)<=reach; }nearby |= all; }served &= nearby;
			for (size_t j=i+1;j<fields.size();++j) { overlap |= fields[i].intersects(fields[j]); }
		}
		context.expect(irregular>5 && !overlap,U"Irregular road-following fields do not overlap at chunk or village boundaries");
		context.expect(served && !homes.isEmpty(),U"Every part of every field has a rural house within 500 m, or 1200 m for consolidated fields far from roads");
		JSON report;report[U"fields"]=stats.fields;report[U"roads"]=stats.tracks;report[U"irregular"]=irregular;report[U"homes"]=homes.size();report[U"overlap"]=overlap;report[U"served"]=served;report.save(U"TestResults/town_aligned_agriculture.json");
	});
	runner.add(U"Morphology.SuburbanOrigins",[](TestContext& context)
	{
		World world; world.reserveChunks(); world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		for (int y=29;y<=34;++y) { for (int x=29;x<=34;++x) { flatChunk(world,{x,y}); } }
		for (const auto origin : {UrbanMorphology::Origin::Post,UrbanMorphology::Origin::Market,UrbanMorphology::Origin::Planned})
		{
			MapGenerator::Settlement settlement; settlement.center={32768,32768}; settlement.kind=MapGenerator::SettlementKind::RegionalCity;
			settlement.plan=UrbanMorphology::makePlan(origin,0,UrbanMorphology::Site{},42,false);
			RoadNetwork network; DistrictRoads::KaidoSegment kaido; kaido.passesThrough=true; kaido.dirAtCenter={1,0};
			DistrictRoads::generateSettlement(42,0,settlement,kaido,world,network);
			if (origin==UrbanMorphology::Origin::Planned)
			{
				context.expect(settlement.plan.fringeStreets.isEmpty() && settlement.plan.greenways.size()>=24,U"New towns preserve their planned green boundary and internal pedestrian network");
				context.expect(settlement.plan.neighborhoodParks.size() >= 4,U"The new town reserves parks in several residential quarters");
				int green = 0, samples = 0;
				for (double z = -settlement.plan.halfExtent.y; z <= settlement.plan.halfExtent.y; z += 10)
				{
					for (double x = -settlement.plan.halfExtent.x; x <= settlement.plan.halfExtent.x; x += 10)
					{
						green += UrbanMorphology::isReservedGreen(settlement.plan,{x,z}); ++samples;
					}
				}
				context.expect(static_cast<double>(green) / samples >= .30,U"Greenways, parks and the outer green belt reserve at least 30 percent of the planned district");
			}
			else
			{
				context.expect(settlement.plan.fringeStreets.size()>=24,U"Connected suburbs still develop around historic post and market towns");
			}
		}
	});

	runner.add(U"Morphology.FarmRoadTerrainAndDensity",[](TestContext& context)
	{
		World world;world.reserveChunks();world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		for (int z=31;z<=34;++z) { for (int x=31;x<=34;++x)
		{
			Grid<float> heights(HEIGHT_CELLS+1,HEIGHT_CELLS+1);
			for (int row=0;row<=HEIGHT_CELLS;++row) { for (int col=0;col<=HEIGHT_CELLS;++col) { const double wx=x*CHUNK_SIZE+col*16,wz=z*CHUNK_SIZE+row*16;heights[row][col]=static_cast<float>(80+.012*(wz-33792)+3*Sin(wx/180)*Cos(wz/240)); } }
			world.installChunkDirect({x,z},HeightMapResult{heights,40,120});world.getChunk({x,z})->zoneMap.fill(ZoneType::Agriculture);
		} }
		RoadNetwork roads;for (int row=0;row<7;++row)
		{
			const double z=32000+row*500;const Vec3 a{31800,world.sampleHeight(31800,static_cast<float>(z)),z},b{35700,world.sampleHeight(35700,static_cast<float>(z)),z};
			const int first=roads.addNode(a),last=roads.addNode(b);roads.addEdge(first,last,a.lerp(b,1.0/3),a.lerp(b,2.0/3),RoadType::LocalRoad,2);
		}
		AgriculturalLayout::Frame frame;frame.center={33792,33792};const auto stats=AgriculturalLayout::generate(world,roads,42,{frame});
		HashSet<int> reachable;for (const auto& edge:roads.edges()) { if (edge.id>=0 && !edge.farmAccess) { reachable.insert(edge.nodeA);reachable.insert(edge.nodeB); } }
		// 畦道は長い連鎖になるので、反復回数を決めずに幅優先でたどる。
		{
			Array<int> pending(reachable.begin(),reachable.end());
			for (size_t next=0;next<pending.size();++next)
			{
				for (const int id:roads.getNode(pending[next])->edgeIds())
				{
					const auto* edge=roads.getEdge(id); if (!edge) { continue; }
					for (const int node:{edge->nodeA,edge->nodeB}) { if (reachable.insert(node).second) { pending << node; } }
				}
			}
		}
		bool connected=true,grounded=true;int curved=0;double maximumGrade=0,nearArea=0,farArea=0;
		for (const auto& edge:roads.edges())
		{
			if (edge.id<0 || !edge.farmAccess) { continue; }connected &= reachable.contains(edge.nodeA) && reachable.contains(edge.nodeB);grounded &= !edge.useElevation && !edge.tunnel;
			const auto curve=*roads.getBezier(edge.id);curved+=(curve.p1-curve.p0).cross(curve.p3-curve.p0).length()>2;
			Vec3 previous=curve.positionAt(0);previous.y=world.sampleHeight(static_cast<float>(previous.x),static_cast<float>(previous.z));
			for (int i=1;i<=16;++i) { Vec3 p=curve.positionAt(curve.totalLength*i/16);p.y=world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z));maximumGrade=Max(maximumGrade,Abs(p.y-previous.y)/Vec2{p.x-previous.x,p.z-previous.z}.length());previous=p; }
		}
		for (int z=31;z<=34;++z) { for (int x=31;x<=34;++x) { for (const auto& patch:world.getChunk({x,z})->landPatches)
		{
			if (patch.type!=LandPatchType::FarmField && patch.type!=LandPatchType::PaddyField) { continue; }const Polygon polygon{patch.polygon};const double distance=polygon.centroid().distanceFrom(frame.center);
			if (distance<700) { nearArea+=polygon.area(); }if (distance>1200 && distance<1900) { farArea+=polygon.area(); }
		} } }
		const double nearDensity=nearArea/(Math::Pi*700*700),farDensity=farArea/(Math::Pi*(1900*1900-1200*1200));
		context.expect(stats.fields>50 && connected && grounded,U"Actual farm roads form a drivable ground network connected to existing roads");
		int dangling = 0;
		for (const auto& node : roads.nodes())
		{
			if (node.id < 0 || node.attachments.size() != 1) { continue; }
			const auto* edge = roads.getEdge(node.attachments.front().edgeId);
			if (edge->farmAccess && !GeneratedStreet::isAzemichi(*edge)) { ++dangling; }
		}
		context.expect(dangling == 0 && maximumGrade < .061,U"Farm blocks return to existing roads and respect the farm-road gradient");
		// 畦道: どの田畑も辺か角で道路・畦道に接し、畦道は土の路盤で区画線を持たない。
		RoadPlanSnapIndex roadIndex; roadIndex.rebuild(roads);
		int fields = 0, fronting = 0, azemichi = 0; bool plain = true;
		for (const auto& edge : roads.edges())
		{
			if (edge.id < 0 || !GeneratedStreet::isAzemichi(edge)) { continue; }
			++azemichi; plain &= edge.totalWidth() < 3 && edge.lanes.all([](const Lane& lane) { return lane.lineLeft == LineType::None && lane.lineRight == LineType::None; });
		}
		for (int z=31;z<=34;++z) { for (int x=31;x<=34;++x) { for (const auto& patch:world.getChunk({x,z})->landPatches)
		{
			if (patch.type!=LandPatchType::FarmField && patch.type!=LandPatchType::PaddyField) { continue; }
			++fields; bool faces = false;
			for (size_t i = 0; i < patch.polygon.size() && !faces; ++i)
			{
				// 辺の中点か角（一筆の進入口）が道路・畦道の縁から6m以内なら、その田畑へ入れる。
				const Vec2 a = patch.polygon[i], b = patch.polygon[(i + 1) % patch.polygon.size()];
				for (const Vec2 point : {a, (a + b) * .5})
				{
					const auto hit = roadIndex.find(roads,{point.x,world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.y)),point.y},24,Math::Inf,false);
					faces |= hit.edgeId && Vec2{hit.position.x,hit.position.z}.distanceFrom(point) <= roads.getEdge(*hit.edgeId)->totalWidth() * .5 + 6;
				}
			}
			fronting += faces;
		} } }
		context.expect(azemichi > 0 && plain,U"Azemichi are narrow earth roads without lane markings");
		context.expect(fields > 0 && fronting >= fields * .95,U"Every field can be entered from a road, farm road or azemichi along a side or at a corner (at least 95 percent)");
		// 実測では平地の田畑は集落の間まで途切れず続く。縁でも耕作は続き、中心より少しだけ薄くなる。
		context.expect(nearDensity>farDensity*1.05 && farArea>0,U"Field coverage decreases outward from the village, measured per unit area");
		JSON report;
		report[U"fields"] = stats.fields;
		report[U"curvedRoads"] = curved;
		report[U"connections"] = stats.connections;
		report[U"maximumGrade"] = maximumGrade;
		report[U"nearDensity"] = nearDensity;
		report[U"farDensity"] = farDensity;
		report[U"connected"] = connected;
		report[U"azemichi"] = azemichi;
		report[U"unservedFields"] = stats.unservedFields;
		report[U"fieldsFacingRoads"] = fronting;
		report[U"fieldsChecked"] = fields;
		report.save(U"TestResults/farm_terrain_density.json");
	});

	runner.add(U"Morphology.FarmBlocksRespectLandAndSegmentation",[](TestContext& context)
	{
		for (const bool supported : {false,true})
		{
			World world; world.reserveChunks(); world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
			for (int z = 31; z <= 33; ++z) { for (int x = 31; x <= 33; ++x)
			{
				flatChunk(world,{x,z}); world.getChunk({x,z})->zoneMap.fill(supported ? ZoneType::Agriculture : ZoneType::UrbanControl);
			} }
			RoadNetwork roads; Optional<int> previous;
			for (int i = 0; i <= 40; ++i)
			{
				const Vec3 point{32000.0 + i * 48,20,33000}; const int node = roads.addNode(point);
				if (previous)
				{
					const Vec3 a = roads.getNode(*previous)->position;
					roads.addEdge(*previous,node,a.lerp(point,1.0/3),a.lerp(point,2.0/3),RoadType::Arterial,2);
				}
				previous = node;
			}
			const auto before = roads.edges().size();
			AgriculturalLayout::Frame frame; frame.center = {32960,33000};
			const auto stats = AgriculturalLayout::generate(world,roads,42,{frame});
			if (supported)
			{
				context.expect(stats.tracks > 0 && stats.fields > 20,U"Short edges of one continuous trunk still support real agricultural blocks");
				int dangling = 0;
				for (const auto& node : roads.nodes())
				{
					if (node.id < 0 || node.attachments.size() != 1) { continue; }
					const auto* edge = roads.getEdge(node.attachments.front().edgeId);
					if (edge->farmAccess && !GeneratedStreet::isAzemichi(*edge)) { ++dangling; }
				}
				context.expect(dangling == 0,U"Generated farm tracks have no unsupported free ends");
			}
			else { context.expect(stats.tracks == 0 && stats.fields == 0 && roads.edges().size() == before,U"Unsuitable land cannot add farm spurs or even split the trunk"); }
		}
	});
	runner.add(U"Morphology.ParcelVertexEditing",[](TestContext& context)
	{
		const Array<Vec2> plot{{100,100},{135,100},{135,135},{118,119},{100,135}};
		context.expect(LandPlot::validEditablePolygon(plot),U"A concave five-vertex parcel remains editable");
		const Array<Vec2> crossing{{100,100},{135,135},{135,100},{100,135}};
		context.expect(!LandPlot::validEditablePolygon(crossing),U"Dragging a vertex across the opposite edge is rejected");
		const Array<Vec2> tooFew{{100,100},{135,100}};
		context.expect(!LandPlot::validEditablePolygon(tooFew),U"Deleting below three vertices is rejected");
		const Array<Vec2> collapsed{{100,100},{100.1,100.1},{135,135},{100,135}};
		context.expect(!LandPlot::validEditablePolygon(collapsed),U"Collapsed plot edges are rejected");
	});

}
