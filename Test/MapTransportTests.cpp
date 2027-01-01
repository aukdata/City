#include "../src/world/ServiceArea.hpp"
#include "TestCases.hpp"
#include "TestRunner.hpp"
#include "../src/ui/WorldMapView.hpp"
#include "../src/ui/LocalMapView.hpp"
#include "../src/ui/CityHud.hpp"
#include "../src/ui/PanelManager.hpp"
#include "../src/render/MinimapRenderer.hpp"
#include "../src/ui/NavigationHeader.hpp"
#include "../src/ui/TownBillboards.hpp"
#include "../src/ui/MapTerrainLayer.hpp"
#include "../src/render/RoadRouteSignRenderer.hpp"
#include "../src/asset/AssetRegistrar.hpp"
#include "../src/road/RoadSign.hpp"
#include "../src/road/GuideSign.hpp"
#include "../src/railway/RailDepotBuilder.hpp"
#include "../src/railway/TrainManager.hpp"
#include "../src/gen/RailwayAlignment.hpp"
#include "../src/gen/RoadHierarchy.hpp"
#include "../src/gen/StreetProfile.hpp"
#include "../src/gen/ExpresswayNetwork.hpp"
#include "../src/gen/ExpresswayCrossSection.hpp"
#include "../src/road/NodeMarkings.hpp"
#include "../src/traffic/OutsideConnections.hpp"
#include "../src/traffic/VehicleManager.hpp"
#include "../src/pedestrian/PedestrianManager.hpp"
#include "../src/traffic/TrafficGraph.hpp"
#include <thread>
#include <atomic>
#include "../src/render/TreeGeometry.hpp"
#include "../src/render/TunnelGeometry.hpp"
#include "../src/render/TransportLandscape.hpp"
#include "../src/road/RoadPlanDraft.hpp"
#include "../src/road/RoadGeometry.hpp"

namespace
{
	bool hitsMesh(const MeshData& mesh,Vec3 from,Vec3 direction,double maximumDistance=4)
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
}

void registerMapTransportTests(TestRunner& runner)
{

	// ---- 外部接続: 高速道路の本線は地図端から地図端へ抜け、必ず IC を持つ。鉄道は地図外と直通する ----
	const auto flatWorld = [](World& world, const std::function<float(Vec2)>& height)
	{
		world.reserveChunks(); world.setGenerationParams(42, WORLD_SIZE, WORLD_SIZE);
		for (int z = 0; z < WORLD_CHUNKS; ++z) for (int x = 0; x < WORLD_CHUNKS; ++x)
		{
			Grid<float> heights(HEIGHT_CELLS + 1, HEIGHT_CELLS + 1, 20);
			float low = 1e9f, high = -1e9f;
			for (int row = 0; row <= HEIGHT_CELLS; ++row) for (int col = 0; col <= HEIGHT_CELLS; ++col)
			{
				const float value = height(Vec2{ x * CHUNK_SIZE + col * 16.0, z * CHUNK_SIZE + row * 16.0 });
				heights[{ col, row }] = value; low = Min(low, value); high = Max(high, value);
			}
			world.installChunkDirect({ x, z }, HeightMapResult{ heights, low, high });
		}
	};
	// 同じ街区でも、並行街路が途切れて右左折できなければ交差点は残す。
	runner.add(U"MapTransport.ArterialCrossing", [=](TestContext& context)
	{
		World world; flatWorld(world, [](Vec2) { return 30.f; });
		RoadNetwork grid;
		int nodes[7][5]{};
		for (int row=0; row<7; ++row) for (int col=0; col<5; ++col)
		{
			nodes[row][col] = grid.addNode({30000.+col*50,30.,30000.+row*105});
		}
		const auto link = [&](int a, int b, bool wide)
		{
			const Vec3 p=grid.getNode(a)->position, q=grid.getNode(b)->position;
			const auto id = grid.addEdge(a,b,p.lerp(q,1./3),p.lerp(q,2./3),wide ? RoadType::Arterial : RoadType::LocalRoad,wide ? 4 : 2);
			GeneratedStreet::apply(*grid.getEdge(*id),GeneratedStreet::describe(wide ? GeneratedStreet::Role::MainArterial : GeneratedStreet::Role::Local));
			grid.rebuildNodeConnectivity(a,b);
		};
		for (int row=0; row<7; ++row) for (int col=0; col<5; ++col)
		{
			if (row) { link(nodes[row-1][col],nodes[row][col],col==2); }
			if (col) { link(nodes[row][col-1],nodes[row][col],row==3); }
		}
		const int center=nodes[3][2];
		for (uint64 seed : {42ULL,7ULL})
		{
			auto roads = grid;
			RoadHierarchy::separateArterials(seed,roads,world);
			const auto* ground=roads.getNode(center);
			const auto* deck=roads.getNode(roads.nextNodeId()-1);
			context.expect(ground && deck && ground->attachments.size()==2 && deck->attachments.size()==2
				&& (deck->position.y-ground->position.y)*(seed==7 ? -1 : 1) >= 6.
				&& ground->laneConnections.size()>=4 && deck->laneConnections.size()>=4,
				U"立体交差の両層に直進経路と離隔を確保する");
		}
		for (const int col : {0,1,3,4}) { grid.removeNode(nodes[1][col]); }
		RoadHierarchy::separateArterials(42,grid,world);
		context.expect(grid.getNode(center)->attachments.size()==4,U"側道がなければ平面交差を保つ");
	});

	const auto town = [](Vec2 center, MapGenerator::SettlementKind kind, StringView name)
	{
		MapGenerator::Settlement result; result.center = center; result.kind = kind; result.radius = 900; result.name = String{ name }; result.reading = U"test";
		result.plan.station = Vec2{ 0, 0 };
		return result;
	};
	/// 高速道路の地図端の端点（接続 1 本の節点）と IC 数を調べる。
	const auto auditExpressway = [](TestContext& context, const RoadNetwork& roads, const ExpresswayNetwork::Summary& summary, StringView label)
	{
		Array<Vec3> ends;
		for (const auto& node : roads.nodes())
		{
			if (node.id < 0 || node.attachments.size() != 1) { continue; }
			const auto* edge = roads.getEdge(node.attachments.front().edgeId);
			if (!edge || edge->roadType != RoadType::Expressway) { continue; }
			const bool external = edge->lanes.size() >= 2 && edge->length >= OutsideConnections::kMinimumEdgeLength
				&& OutsideConnections::borderDistance(node.position) <= GenerationSettings::get().traffic_outsideBorderDistance;
			context.expect(external, U"{}: motorway dead end at {}"_fmt(label, node.position));
			if (external) { ends << node.position; }
		}
		double span = 0;
		for (const auto& a : ends) for (const auto& b : ends) { span = Max(span, Vec2{ a.x - b.x, a.z - b.z }.length()); }
		context.expect(summary.lines >= 1, U"{}: the mainline is built"_fmt(label));
		context.expect(summary.interchanges >= 1, U"{}: the mainline always has an interchange"_fmt(label));
		// 上下線それぞれが両端で地図端に達する（4 端点）。両端は地図の反対側どうし。
		context.expect(ends.size() >= 4, U"{}: both carriageways reach the map edge at both ends (found {})"_fmt(label, ends.size()));
		context.expect(span > WORLD_SIZE * .4, U"{}: the two map-edge ends are on different sides of the map (span {:.0f}m)"_fmt(label, span));
		return ends.size();
	};
	// 本線（設計速度 expressway_speed）とランプ・料金所前後の区間（各区間の制限速度）の最小曲線半径と、本線の節点での折れ角を測る。
	struct ExpresswayGeometry { double mainlineLength = 0; double mainlineRadius = Math::Inf, rampRadius = Math::Inf, rampRequired = 0, kinkDegrees = 0; Vec3 mainlineAt, rampAt, kinkAt; int rampSpeed = 0; };
	const auto measureExpressway = [](const RoadNetwork& roads)
	{
		ExpresswayGeometry g;
		for (const auto& edge : roads.edges())
		{
			if (edge.id < 0 || edge.roadType != RoadType::Expressway) { continue; }
			const auto curve = roads.getBezier(edge.id);
			if (!curve) { continue; }
			const double radius = curve->minimumHorizontalRadius();
			if (edge.speedLimit >= GenerationSettings::get().expressway_speed - .5f)
			{
				if (radius < g.mainlineRadius) { g.mainlineRadius = radius; g.mainlineLength = curve->totalLength; g.mainlineAt = curve->positionAt(curve->totalLength * .5f); }
			}
			else
			{
				// ベジェで円弧を近似する誤差（2% 以内）は許す。生成側の判定と同じ。
				const double required = ExpresswayNetwork::minimumCurveRadius(edge.speedLimit) * .98;
				if (radius / required < (g.rampRequired > 0 ? g.rampRadius / g.rampRequired : Math::Inf))
				{
					g.rampRadius = radius; g.rampRequired = required; g.rampAt = curve->positionAt(curve->totalLength * .5f); g.rampSpeed = static_cast<int>(edge.speedLimit);
				}
			}
		}
		for (const auto& node : roads.nodes())
		{
			if (node.id < 0) { continue; }
			Optional<Vec2> incoming, outgoing;
			for (const auto& attachment : node.attachments)
			{
				const auto* edge = roads.getEdge(attachment.edgeId);
				if (!edge || edge->roadType != RoadType::Expressway || edge->speedLimit < GenerationSettings::get().expressway_speed - .5f) { continue; }
				const auto curve = roads.getBezier(edge->id);
				if (!curve) { continue; }
				if (edge->nodeB == node.id) { const Vec3 t = curve->tangent(1); incoming = Vec2{ t.x, t.z }.normalized(); }
				else { const Vec3 t = curve->tangent(0); outgoing = Vec2{ t.x, t.z }.normalized(); }
			}
			if (incoming && outgoing)
			{
				const double degrees = Math::ToDegrees(std::acos(Clamp(incoming->dot(*outgoing), -1.0, 1.0)));
				if (degrees > g.kinkDegrees) { g.kinkDegrees = degrees; g.kinkAt = node.position; }
			}
		}
		return g;
	};
	const auto auditGeometry = [=](TestContext& context, const RoadNetwork& roads, const ExpresswayNetwork::Summary& summary, StringView label)
	{
		const auto g = measureExpressway(roads);
		const double required = GenerationSettings::get().expressway_minimumRadius;
		// 車道は中心線から片側へずれるため、内側の車道は中心線の半径より carriagewayOffset だけ小さい。
		context.expect(g.mainlineRadius >= required - ExpresswayCrossSection::carriagewayOffset() - 1,
			U"{}: mainline radius {:.0f}m >= {:.0f}m at {} (edge {:.0f}m)"_fmt(label, g.mainlineRadius, required, g.mainlineAt, g.mainlineLength));
		context.expect(g.kinkDegrees < 1.0, U"{}: mainline has no kink at nodes ({:.2f} deg at {})"_fmt(label, g.kinkDegrees, g.kinkAt));
		context.expect(g.rampRequired <= 0 || g.rampRadius >= g.rampRequired,
			U"{}: ramp radius {:.0f}m >= {:.0f}m for {}km/h at {}"_fmt(label, g.rampRadius, g.rampRequired, g.rampSpeed, g.rampAt));
		// 変速車線: ランプは本線の左に足した車線（添字 0）へ合流し、そこから分流する。本線の走行車線から直接は出入りしない。
		const float mainlineSpeed = GenerationSettings::get().expressway_speed - .5f;
		int merges = 0, diverges = 0, direct = 0;
		for (const auto& node : roads.nodes())
		{
			if (node.id < 0) { continue; }
			// JCT の枝線はランプから始まる。通り抜ける本線が無い節点は、合流・分流に数えない。
			bool arrives = false, leaves = false;
			for (const auto& attachment : node.attachments)
			{
				const auto* edge = roads.getEdge(attachment.edgeId);
				if (!edge || edge->roadType != RoadType::Expressway || edge->speedLimit < mainlineSpeed) { continue; }
				(edge->nodeB == node.id ? arrives : leaves) = true;
			}
			if (!arrives || !leaves) { continue; }
			for (const auto& connection : node.laneConnections)
			{
				const auto* from = roads.getEdge(connection.fromEdgeId);
				const auto* to = roads.getEdge(connection.toEdgeId);
				if (!from || !to || from->roadType != RoadType::Expressway || to->roadType != RoadType::Expressway) { continue; }
				const bool fromMain = from->speedLimit >= mainlineSpeed, toMain = to->speedLimit >= mainlineSpeed;
				const size_t through = static_cast<size_t>(GenerationSettings::get().expressway_lanesPerDirection);
				const auto report = [&](bool ok, StringView) { direct += !ok; };
				if (!fromMain && toMain && from->lanes.size() == 1) { ++merges; report(to->lanes.size() > through && connection.toLaneIndex == 0, U"merge"); }
				if (fromMain && !toMain && to->lanes.size() == 1) { ++diverges; report(from->lanes.size() > through && connection.fromLaneIndex == 0, U"diverge"); }
			}
		}
		context.expect(merges >= 2 && diverges >= 2, U"{}: ramps merge and diverge ({} merges, {} diverges)"_fmt(label, merges, diverges));
		context.expect(direct == 0, U"{}: every ramp joins the mainline through an acceleration or deceleration lane ({} direct)"_fmt(label, direct));
		// 変速車線と本線の境界は太い短周期の破線。料金所前後（ランプより車線の多い取付区間）には車線を区切る線を引かない。
		int thick = 0, markedToll = 0;
		for (const auto& edge : roads.edges())
		{
			if (edge.id < 0 || edge.roadType != RoadType::Expressway) { continue; }
			for (const auto& lane : edge.lanes) { thick += (lane.lineLeft == LineType::DashedWhiteThick || lane.lineRight == LineType::DashedWhiteThick); }
			if (edge.speedLimit < mainlineSpeed && edge.lanes.size() >= 3)
			{
				// 車道外側線・分離帯側の線は引く。車線どうしを区切る線（隣の車線と接する境界）は引かない。
				const auto shared = [&](float offset) { int touching = 0; for (const auto& other : edge.lanes) { touching += Abs(other.offsetA_L - offset) < .05f || Abs(other.offsetA_R - offset) < .05f; } return touching > 1; };
				for (const auto& lane : edge.lanes) { markedToll += (lane.lineLeft != LineType::None && shared(lane.offsetA_L)) || (lane.lineRight != LineType::None && shared(lane.offsetA_R)); }
			}
		}
		context.expect(thick > 0, U"{}: the speed-change lanes are separated by a thick dashed line"_fmt(label));
		context.expect(markedToll == 0, U"{}: the toll plaza approach has no lane lines ({} marked lanes)"_fmt(label, markedToll));
		// 案内標識（NEXCO 東日本の体系）: 出口は路側の 1 枚で 2km → 1km → 500m → 減速車線の始まり → 分岐点。
		// 本線（直進）の方面を並べる門型は JCT だけ。PA/SA は 3km → 1km → 入口 → 分岐点の「P」。
		int overheadExits = 0, notices = 0, exitBoards = 0, upsideDown = 0, noses = 0, restNotices = 0, restEntrances = 0, restNoses = 0, junctionBoards = 0, junctionGantries = 0;
		for (const auto& sign : roads.guideSigns())
		{
			const auto* edge = sign.id < 0 ? nullptr : roads.getEdge(sign.parentEdgeId);
			if (!edge || edge->roadType != RoadType::Expressway) { continue; }
			bool km = false, metre = false, two = false, icon = false, arrow = false, junction = false, parking = false;
			double exitRow = -1, placeRow = 2;
			for (const auto& element : sign.elements)
			{
				km |= element.text == U"km"; metre |= element.text == U"m"; two |= element.text == U"2";
				parking |= element.kind == SignElementKind::Icon && element.text == U"parking";
				icon |= element.kind == SignElementKind::Icon && element.text != U"parking";
				arrow |= element.kind == SignElementKind::Arrow; junction |= element.text.ends_with(U"JCT");
				if (element.kind != SignElementKind::Text || element.reading.isEmpty()) { continue; }
				if (element.text == U"出口") { exitRow = element.posY; }
				else { placeRow = Min<double>(placeRow, element.posY); }
			}
			restNotices += icon && !parking && km; restEntrances += icon && parking && arrow; restNoses += parking && !icon && arrow;
			junctionBoards += junction; junctionGantries += junction && sign.overhead;
			notices += exitRow < 0 && !icon && !junction && km && two;
			if (exitRow < 0) { continue; }
			overheadExits += sign.overhead;
			// 113 は「出口」が上、110・112 は行き先が上。
			if (exitRow < .5) { noses += arrow; continue; }
			++exitBoards; upsideDown += placeRow > exitRow;
		}
		context.expect(overheadExits == 0, U"{}: ordinary exits have their own roadside board, without a straight-ahead board beside it ({} on gantries)"_fmt(label, overheadExits));
		context.expect(exitBoards >= 3 && upsideDown == 0, U"{}: destinations stand above the exit row ({} of {} inverted)"_fmt(label, upsideDown, exitBoards));
		context.expect(notices >= 1 && noses == (summary.interchanges - summary.terminals) * 2, U"{}: 2 km notices and one board at every exit nose ({} notices, {} noses, {} interchanges)"_fmt(label, notices, noses, summary.interchanges));
		context.expect(summary.services == 0 || restNoses > 0, U"{}: rest areas have P boards ({} noses, {} entrances)"_fmt(label, restNoses, restEntrances));
		context.expect(summary.services == 0 || (restNotices > 0 && restEntrances > 0), U"{}: rest areas are announced with facility marks ({} notices, {} entrances)"_fmt(label, restNotices, restEntrances));
		context.expect(summary.junctions == 0 || (junctionBoards >= 3 && junctionGantries >= 2), U"{}: junctions are announced on gantries ({} boards, {} overhead)"_fmt(label, junctionBoards, junctionGantries));
		DebugLog::print(U"[ExpresswaySigns] {} notices={} exits={} noses={} rest={}/{}/{} junction={}/{}"_fmt(label, notices, exitBoards, noses, restNotices, restEntrances, restNoses, junctionBoards, junctionGantries));
		// 一方通行の継ぎ目や本線どうしの合流に、進入禁止などの規制標識を並べない。
		int needless = 0;
		for (const auto& stored : roads.edges())
		{
			const auto* edge = roads.getEdge(stored.id);
			if (!edge || edge->roadType != RoadType::Expressway) { continue; }
			for (const auto& sign : RoadSign::InferAutoForEdge(*edge, roads))
			{
				if (sign.type == RoadSignType::OneWay || sign.type == RoadSignType::DirectionalRestriction) { ++needless; continue; }
				if (sign.type != RoadSignType::NoEntry) { continue; }
				needless += roads.getNode(sign.nodeEndId)->attachments.all([&](const EdgeAttachment& other)
				{
					const auto* next = roads.getEdge(other.edgeId);
					return !next || next->roadType == RoadType::Expressway;
				});
			}
		}
		context.expect(needless == 0, U"{}: no regulatory signs along the one-way carriageways ({})"_fmt(label, needless));
		// 料金所: 地上（盛土・切土）に置き、屋根の幕板に ETC 専用・ETC/一般・一般の車線表示板を掲げる。
		int gates = 0, elevatedGates = 0, laneBoards = 0;
		for (const auto& object : roads.objects())
		{
			if (object.id < 0 || object.type != RoadObjectType::TollGate) { continue; }
			++gates;
			const auto* edge = roads.getEdge(object.parentEdgeId);
			elevatedGates += !edge || edge->useElevation;
			if (!edge) { continue; }
			// 島の中心を走る、入口だけつながる、広場を出た途端に車線が途切れる、のいずれも不可。
			for (const auto& gate : ExpresswayCrossSection::TollPlazaLayout::get().lanes)
			{
				bool pass=InRange(gate.traffic,0,static_cast<int>(edge->lanes.size())-1);
				if (pass)
				{
					const auto& lane=edge->lanes[gate.traffic];
					pass=(lane.dir==LaneDir::Forward)==gate.exit && Abs(lane.centerAt(.5f)-gate.left-gate.width*.5f)<.05f;
				}
				for (const int end : {edge->nodeA,edge->nodeB})
				{
					const bool approach=(end==edge->nodeA)==gate.exit;
					int id=edge->id,index=gate.traffic,nodeId=end;
					for (int step=0;step<2 && pass;++step)
					{
						const auto* node=roads.getNode(nodeId);
						pass=false;
						if (!node) { break; }
						for (const auto& turn : node->laneConnections)
						{
							if (approach ? turn.toEdgeId!=id || turn.toLaneIndex!=index
								: turn.fromEdgeId!=id || turn.fromLaneIndex!=index) { continue; }
							id=approach ? turn.fromEdgeId : turn.toEdgeId;
							index=approach ? turn.fromLaneIndex : turn.toLaneIndex;
							const auto* next=roads.getEdge(id);
							if (!next) { break; }
							nodeId=next->nodeA==nodeId ? next->nodeB : next->nodeA;
							pass=true;
							break;
						}
					}
				}
				context.expect(pass,U"{}: toll lane {}/{} clears islands and connects through both tapers"_fmt(label,edge->id,gate.traffic));
			}
			for (const auto& sign : roads.guideSigns())
			{
				if (sign.id < 0 || sign.parentEdgeId != object.parentEdgeId) { continue; }
				for (const auto& element : sign.elements) { laneBoards += element.kind == SignElementKind::Panel && (element.text == U"ETC専用" || element.text == U"一般"); }
			}
		}
		context.expect(gates >= 1 && elevatedGates == 0, U"{}: toll plazas stand on the ground ({} of {} elevated)"_fmt(label, elevatedGates, gates));
		context.expect(laneBoards >= gates * 5, U"{}: every toll lane has a lane board ({} boards, {} plazas)"_fmt(label, laneBoards, gates));
		// 分合流部（高速道路だけの 3 本以上の節点）は、切り口どうしを結ぶ区画線と導流帯を持つ。
		int junctionNodes = 0, junctionLines = 0, junctionZones = 0;
		for (const auto& node : roads.nodes())
		{
			if (node.id < 0 || !NodeMarkings::automaticApplies(roads, node)) { continue; }
			const auto set = NodeMarkings::automatic(roads, node.id);
			if (set.lines.isEmpty()) { continue; }
			++junctionNodes; junctionLines += static_cast<int>(set.lines.size()); junctionZones += static_cast<int>(set.zones.size());
		}
		context.expect(junctionNodes >= 4 && junctionZones >= junctionNodes / 2, U"{}: merges and diverges draw lane lines and gore zones ({} nodes, {} lines, {} zones)"_fmt(label, junctionNodes, junctionLines, junctionZones));
		// ランプは本線をまたぐ区間だけ橋。ランプの大半は地平（盛土）。
		double rampLength = 0, elevatedRamp = 0;
		for (const auto& edge : roads.edges())
		{
			if (edge.id < 0 || edge.roadType != RoadType::Expressway || edge.speedLimit >= mainlineSpeed) { continue; }
			rampLength += edge.length; elevatedRamp += edge.useElevation && !edge.tunnel ? edge.length : 0.0;
		}
		context.expect(rampLength > 0 && elevatedRamp < rampLength * .25, U"{}: only the overpass of the ramps is a bridge ({:.0f} of {:.0f}m elevated)"_fmt(label, elevatedRamp, rampLength));
		return g;
	};
	/// 見比べ用に、違う板面を 1 枚ずつ並べた画像を残す。
	const auto saveSignSheet = [](const RoadNetwork& roads, StringView label)
	{
		const Font japanese{ FontMethod::MSDF, 48, Typeface::CJK_Regular_JP, FontStyle::Bold }, latin{ FontMethod::MSDF, 48, Typeface::Bold };
		HashSet<String> drawn; Array<GuideSignPlacement> boards;
		for (const auto& sign : roads.guideSigns())
		{
			const auto* edge = sign.id < 0 ? nullptr : roads.getEdge(sign.parentEdgeId);
			if (!edge || edge->roadType != RoadType::Expressway) { continue; }
			String key; bool junction = false;
			for (const auto& element : sign.elements) { key += element.text + U"/"; junction |= element.reading.includes(U" EXP") || element.text.ends_with(U"JCT"); }
			if (drawn.insert(key + Format(sign.elements.size())).second && (key.includes(U"km/") || key.includes(U"m/") || key.includes(U"出口") || key.includes(U"parking") || key.includes(U"JCT") || key.includes(U" EXP") || key.includes(U"車間") || sign.overhead || sign.bracket)) { if (junction) { boards.push_front(sign); } else { boards << sign; } }
		}
		const Size sheet{ 1600, 1500 };
		const RenderTexture target{ sheet };
		{
			const ScopedRenderTarget2D scope{ target.clear(ColorF{ .8 }) };
			Vec2 cursor{ 10, 10 }; double row = 0;
			for (const auto& sign : boards)
			{
				constexpr double kScale = .25;
				const Size size = GuideSign::guideSignTexSize(sign.widthOverride, sign.heightOverride);
				if (cursor.y > sheet.y) { break; }
				if (cursor.x + size.x * kScale > sheet.x) { cursor = { 10, cursor.y + row + 8 }; row = 0; }
				const Transformer2D transform{ Mat3x2::Scale(kScale).translated(cursor) };
				GuideSign::renderContents(sign, size, japanese, latin);
				cursor.x += size.x * kScale + 8; row = Max(row, size.y * kScale);
			}
		}
		Graphics2D::Flush();
		Image image; target.readAsImage(image); image.save(U"Screenshot/expressway_signs_{}.png"_fmt(label));
	};
	runner.add(U"Expressway.CrossesMapWithInterchange", [=](TestContext& context)
	{
		World world; flatWorld(world, [](Vec2) { return 20.0f; });
		RoadNetwork roads;
		const Array<MapGenerator::Settlement> towns{ town({ 22000, 30000 }, MapGenerator::SettlementKind::RegionalCity, U"西市"),
			town({ 42000, 34000 }, MapGenerator::SettlementKind::RegionalCity, U"東市") };
		const auto summary = ExpresswayNetwork::generate(42, world, roads, towns);
		auditExpressway(context, roads, summary, U"two cities");
		auditGeometry(context, roads, summary, U"two cities");
	});
	runner.add(U"Expressway.JunctionSigns", [=](TestContext& context)
	{
		// 平らな土地に離れた 3 都市。枝線が必ず通り、JCT の標識一式を確かめられる。
		World world; flatWorld(world, [](Vec2) { return 20.0f; });
		RoadNetwork roads;
		Array<MapGenerator::Settlement> towns{ town({ 14000, 24000 }, MapGenerator::SettlementKind::RegionalCity, U"西市"),
			town({ 50000, 26000 }, MapGenerator::SettlementKind::RegionalCity, U"東市"), town({ 34000, 50000 }, MapGenerator::SettlementKind::RegionalCity, U"南市") };
		towns[0].reading = U"Nishi"; towns[1].reading = U"Higashi"; towns[2].reading = U"Minami";
		const auto summary = ExpresswayNetwork::generate(42, world, roads, towns);
		context.expect(summary.junctions == 1, U"the third city is reached by a branch line ({} junctions)"_fmt(summary.junctions));
		auditGeometry(context, roads, summary, U"three cities");
		saveSignSheet(roads, U"junction");
	});
	runner.add(U"Expressway.RestVisit", [=](TestContext& context)
	{
		World world; flatWorld(world, [](Vec2) { return 20.0f; });
		RoadNetwork roads;
		ExpresswayNetwork::generate(42,world,roads,{town({22000,30000},MapGenerator::SettlementKind::RegionalCity,U"西市"),
			town({42000,34000},MapGenerator::SettlementKind::RegionalCity,U"東市")});
		const auto graph=SimGraph::build(roads);
		VehicleManager cars;
		cars.init(graph,roads);
		cars.setTrafficDemand({});
		TrainNetwork rail;
		TrainManager trains;
		PedestrianManager people;
		people.initialize(world,roads,cars.buildingAccess(),rail,0);
		HashTable<int,int> phase;
		HashSet<int> facilities;
		bool truckReturned=false, carReturned=false, parallel=false;
		HashSet<int> enteredByRoad;
		HashTable<int64,ServiceArea> areas;
		for (const auto& obj : roads.objects())
		{
			if (obj.id<0 || obj.type!=RoadObjectType::ServiceArea) { continue; }
			const auto* edge=roads.getEdge(obj.parentEdgeId);
			const auto curve=roads.getBezier(obj.parentEdgeId);
			if (!edge || !curve) { continue; }
			if (const auto a=ServiceArea::layout(*edge,*curve,obj,world)) { areas.emplace(edge->id,*a); }
		}
		TextWriter trace{U"TestResults/rest_visits.csv"};
		trace << U"seconds,vehicle,truck,edge,bay,phase";
		for (int frame=0;frame<2000;++frame)
		{
			cars.update(.2,.2*frame,graph,roads,{});
			people.update(.2,{},world,roads,graph,cars,rail,trains);
			HashSet<int64> occupied;
			for (const auto& p : people.visitors())
			{
				if (p.state==PedestrianState::Inside) { continue; }
				if (!occupied.insert(p.space).second) { context.expect(false,U"double booking"); return; }
				auto& step=phase[p.parkedVehicle];
				const auto previous=step;
				if (!step && p.state==PedestrianState::RidingCar) { step=1; }
				if (step==1 && p.state==PedestrianState::Parking)
				{
					context.expect(enteredByRoad.contains(p.parkedVehicle),U"occupied the assigned aisle before parking");
					step=2;
				}
				if (step==2 && p.state==PedestrianState::Walking && !p.returning)
				{
					const auto& a=areas.at(p.destination);
					const int idx=static_cast<int>(p.space&255);
					const bool truck=p.parkedType==VehicleType::LargeTruck;
					Array<Vehicle> parked;
					people.appendParkingCars(parked);
					const Vec3 center=a.at(a.bay(idx),truck ? a.truckRow : a.row);
					const Vec3 axis=truck ? a.along*.6+a.left*.8 : a.left;
					context.expect(a.heavy(idx)==truck && parked.any([&](const Vehicle& v)
					{
						return v.id==p.parkedVehicle && v.type==p.parkedType && v.position.distanceFrom(center)<.05
							&& axis.dot(Vec3{Sin(v.heading),0,Cos(v.heading)})>.999;
					}),U"vehicle {} parked inside the correct bay {} facing along the markings"_fmt(p.parkedVehicle,idx));
					step=3;
				}
				if (step==3 && p.state==PedestrianState::Resting && p.visit.shop) { step=4; }
				if (step==4 && p.state==PedestrianState::Walking && p.returning) { step=5; }
				if (step==5 && p.state==PedestrianState::LeavingParking) { step=6; }
				if (step!=previous) { trace << U"{:.1f},{},{},{},{},{}"_fmt(.2*frame,p.parkedVehicle,p.parkedType==VehicleType::LargeTruck,p.destination,p.space&255,step); }
			}
			HashSet<int> occupiedRoads;
			for (const auto& v : cars.vehicles())
			{
				const auto* e=graph.getEdge(v.currentEdge);
				if (graph.restAisles.contains(v.currentEdge) && v.location==VehicleLocation::OnLane)
				{
					if (v.speed>.5f) { occupiedRoads.insert(v.currentEdge); }
					if (phase[v.id]==1 && v.goalEdgeId==v.currentEdge)
					{
						const int shop=static_cast<int>((v.destinationBuilding>>8)&0x3ffffff);
						const bool truck=v.type==VehicleType::LargeTruck;
						if (graph.restFreight.contains(shop) && v.currentEdge==(truck ? graph.restFreight.at(shop) : shop))
						{
							enteredByRoad.insert(v.id);
						}
					}
				}
				if (e && phase[v.id]==6 && e->lanes.size()>=2 && e->roadType==RoadType::Expressway)
				{
					phase[v.id]=7;
					trace << U"{:.1f},{},{},{},-,7"_fmt(.2*frame,v.id,v.type==VehicleType::LargeTruck,v.currentEdge);
					facilities.insert(v.routeWaypoints.front().edgeId);
					truckReturned |= v.type==VehicleType::LargeTruck;
					carReturned |= v.type==VehicleType::PassengerCar;
				}
			}
			for (const auto& [shop,truck] : graph.restFreight)
			{
				if (!parallel && occupiedRoads.contains(shop) && occupiedRoads.contains(truck))
				{
					parallel=true;
					DebugLog::print(U"[RestParallel] time={:.1f} shop={} truck={}"_fmt(.2*frame,shop,truck));
				}
			}
		}
		context.expect(parallel,U"both aisles in one rest area carry moving vehicles at the same time");
		context.expect(truckReturned && carReturned,U"both freight and passenger vehicles visit the shop and rejoin the mainline");
		context.expect(facilities.size()>=2,U"cars returning to the mainline after a shop visit at {} facilities"_fmt(facilities.size()));
	});
	runner.add(U"Expressway.TrafficKeepsMainlineSpeed", [=](TestContext& context)
	{
		// 生成した本線の継ぎ目・変速車線の始終点・分合流を、車は制限速度のまま通り抜ける。
		World world; flatWorld(world, [](Vec2) { return 20.0f; });
		RoadNetwork roads;
		const Array<MapGenerator::Settlement> towns{ town({ 22000, 30000 }, MapGenerator::SettlementKind::RegionalCity, U"西市"),
			town({ 42000, 34000 }, MapGenerator::SettlementKind::RegionalCity, U"東市") };
		ExpresswayNetwork::generate(42, world, roads, towns);
		const auto graph = SimGraph::build(roads);
		const float mainlineSpeed = static_cast<float>(GenerationSettings::get().expressway_speed);
		const float cruising = getDefaultIDMParams(VehicleType::PassengerCar, mainlineSpeed).v0;
		// 本線どうし・本線とランプの接続の巡航速度。本線どうしは制限速度、ランプへは前後の平均から大きく落とさない。
		float slowestMain = Math::Inf, slowestRamp = Math::Inf; String mainInfo, rampInfo;
		int loops = 0;
		for (const auto& node : roads.nodes())
		{
			if (node.id < 0) { continue; }
			for (const auto& connection : node.laneConnections)
			{
				const auto* from = roads.getEdge(connection.fromEdgeId);
				const auto* to = roads.getEdge(connection.toEdgeId);
				if (!from || !to || from->roadType != RoadType::Expressway || to->roadType != RoadType::Expressway) { continue; }
				const auto& path = connection.path;
				const double chord = path.positionAt(0).distanceFrom(path.positionAt(path.totalLength));
				loops += path.totalLength > chord * 1.2 + .5;
				const auto cruise = VehicleManager::jointCruiseSpeed(VehicleType::PassengerCar, node, connection, graph, roads, 1);
				const float value = cruise.value_or(0);
				const bool main = from->speedLimit >= mainlineSpeed - .5f && to->speedLimit >= mainlineSpeed - .5f;
				const float average = getDefaultIDMParams(VehicleType::PassengerCar, (from->speedLimit + to->speedLimit) * .5f).v0;
				const String info = U"node {} at {} lanes {}[{}]->{}[{}] path {:.1f}m chord {:.1f}m cruise {:.1f}m/s"_fmt(node.id, node.position,
					from->lanes.size(), connection.fromLaneIndex, to->lanes.size(), connection.toLaneIndex, path.totalLength, chord, value);
				if (main && value < slowestMain) { slowestMain = value; mainInfo = info; }
				if (!main && value / average < slowestRamp) { slowestRamp = value / average; rampInfo = info; }
			}
		}
		context.expect(slowestMain >= cruising * .95f, U"Mainline joints keep {:.1f} m/s (slowest {})"_fmt(cruising, mainInfo));
		context.expect(slowestRamp >= .6f, U"Ramp joints keep most of the average limit (slowest {:.2f}: {})"_fmt(slowestRamp, rampInfo));
		context.expect(loops == 0, U"Lane connections do not loop back inside a joint ({} loops)"_fmt(loops));

		// 実際に本線を数 km 走らせ、継ぎ目で落ちる最低速度を測る。
		const auto resolve = [](VehicleManager& manager, const SimGraph& simGraph, const TrafficGraph& routes)
		{
			for (const auto& message : manager.collectRequests())
			{
				const auto* request = std::get_if<RouteRequest>(&message);
				if (!request) { continue; }
				const auto path = routes.dijkstra(routes.entryNodeId(request->startEdge, request->startLane), request->goalEdge, request->goalLane);
				RouteResponse response; response.vehicleId = request->vehicleId; response.found = path.found;
				int previous = request->startEdge;
				for (const int id : path.nodeIds)
				{
					const auto* laneNode = routes.getLaneNode(id);
					if (!laneNode || laneNode->edgeId == previous) { continue; }
					const auto* edge = simGraph.getEdge(laneNode->edgeId);
					response.waypoints << RouteWaypoint{ edge->id, laneNode->laneIndex, laneNode->arcPos, edge->length, edge->length / 8 };
					previous = edge->id;
				}
				manager.applyRouteResponse(response);
			}
		};
		TrafficGraph routes; routes.rebuild(graph, 0, {});
		Array<int> starts;
		for (const auto& [id, edge] : graph.edges)
		{
			if (edge.roadType == RoadType::Expressway && edge.speedLimit >= mainlineSpeed - .5f && edge.lanes.size() == 2 && edge.length > 300) { starts << id; }
		}
		starts.sort();
		int trips = 0, arrived = 0; float slowestDrive = Math::Inf; String driveInfo;
		for (size_t index = 0; index < starts.size() && trips < 6; index += Max<size_t>(1, starts.size() / 6))
		{
			// 本線を下流へ 25 区間たどった先を目的地にする。
			int current = starts[index], lane = 0, goal = -1;
			for (int step = 0; step < 25; ++step)
			{
				const auto* edge = graph.getEdge(current);
				const auto* node = edge ? graph.getNode(TrafficCommon::isForwardLane(*edge, lane) ? edge->nodeB : edge->nodeA) : nullptr;
				if (!node) { break; }
				bool moved = false;
				for (const auto& connection : node->laneConnections)
				{
					const auto* next = graph.getEdge(connection.toEdgeId);
					if (connection.fromEdgeId != current || connection.fromLaneIndex != lane || !next || next->speedLimit < mainlineSpeed - .5f) { continue; }
					current = next->id; lane = connection.toLaneIndex; moved = true; break;
				}
				if (!moved) { break; }
				goal = current;
			}
			if (goal < 0 || goal == starts[index]) { continue; }
			++trips;
			VehicleManager manager; manager.init(graph, roads);
			TrafficDemand demand; demand.targetVehicleCount = 0; manager.setTrafficDemand(demand);
			manager.spawnOnEdge(starts[index], graph, VehicleType::PassengerCar, goal);
			bool cruisingNow = false;
			for (int frame = 0; frame < 20000 && !manager.vehicles().isEmpty(); ++frame)
			{
				manager.update(.05, frame * .05, graph, roads, {});
				resolve(manager, graph, routes);
				if (manager.vehicles().isEmpty()) { break; }
				const auto& car = manager.vehicles().front();
				if (car.currentEdge == goal) { ++arrived; break; }
				cruisingNow |= car.speed > cruising * .95f;
				if (cruisingNow && car.speed < slowestDrive)
				{
					slowestDrive = car.speed;
					driveInfo = U"edge {} lane {} location {} node {} at {}"_fmt(car.currentEdge, car.currentLane, static_cast<int>(car.location), car.connectionNodeId, car.position);
				}
			}
		}
		context.expect(trips >= 3 && arrived == trips, U"Cars drive the mainline to their goals ({} of {})"_fmt(arrived, trips));
		context.expect(slowestDrive >= cruising * .9f, U"Cars keep the mainline speed through every joint ({:.1f} of {:.1f} m/s at {})"_fmt(slowestDrive, cruising, driveInfo));
	});
	runner.add(U"Expressway.PierFollowsShiftedDeck", [](TestContext& context)
	{
		// 端で車線を横へ寄せたランプでは、橋脚・桁を置く構造の中心も同じだけ寄る（下部工と舗装がずれない）。
		RoadEdge edge;
		ExpresswayCrossSection::applyRamp(edge, 60);
		const auto [leftA, rightA] = edge.structuralSpanAt(0);
		ExpresswayCrossSection::shiftEnd(edge, true, -5.0f, 0);
		const auto [leftB, rightB] = edge.structuralSpanAt(1);
		const auto [leftA2, rightA2] = edge.structuralSpanAt(0);
		context.expect(Abs((leftB + rightB) * .5f - ((leftA + rightA) * .5f - 5.0f)) < .01f, U"The deck centre follows the shifted end ({:.2f} -> {:.2f})"_fmt((leftA + rightA) * .5f, (leftB + rightB) * .5f));
		context.expect(leftA2 == leftA && rightA2 == rightA, U"The other end keeps its deck");
	});
	runner.add(U"Expressway.SingleTownBehindPlateau", [=](TestContext& context)
	{
		// 町は 1 つだけ。最寄りの地図端（西）は 900m の高原で、通常の着地点の高低差上限を超える。
		World world; flatWorld(world, [](Vec2 p) { return p.x < 4000 ? 900.0f : p.x < 6000 ? static_cast<float>(900 - (p.x - 4000) * .44) : 20.0f; });
		RoadNetwork roads;
		const Array<MapGenerator::Settlement> towns{ town({ 9000, 31000 }, MapGenerator::SettlementKind::LocalTown, U"高原町") };
		const auto summary = ExpresswayNetwork::generate(7, world, roads, towns);
		auditExpressway(context, roads, summary, U"single town");
	});
	runner.add(U"Railway.OutsideThroughService", [=](TestContext& context)
	{
		World world; flatWorld(world, [](Vec2) { return 20.0f; });
		auto a = town({ 26000, 32000 }, MapGenerator::SettlementKind::RegionalCity, U"西町"), b = town({ 36000, 32000 }, MapGenerator::SettlementKind::RegionalCity, U"東町");
		TrainNetwork network; RailwayAlignment::generate(network, world, { a, b });
		Array<int> portals;
		for (const auto& node : network.nodes()) { if (node.isPortal()) { portals << node.id; context.expect(OutsideConnections::borderDistance(node.position) < GenerationSettings::get().railway_outsideBorderInset + 60, U"The portal sits at the map edge"); } }
		context.expectEqual(portals.size(), 2, U"東西の両方に発着点を建てる");
		context.expectEqual(network.schedules().count_if([](const TrainSchedule& s) { return !s.outside; }), 1, U"町同士の区間ダイヤも残す");
		context.expectEqual(network.schedules().count_if([](const TrainSchedule& s) { return s.outside; }), 1, U"片側ずつの直通を通しの路線にまとめる");
		if (portals.size() != 2) { return; }
		TrainManager manager;
		manager.init(&network);
		manager.enablePassengerEvents();
		for (auto& schedule : network.schedules()) { schedule.enabled = false; }
		for (auto& schedule : network.schedules())
		{
			if (!schedule.outside) { continue; }
			context.expect(RailTimetable::validate(network, schedule).isEmpty(), U"直通ダイヤを編集・運行できる");
			context.expectEqual(schedule.stops.size(), 4, U"両端と町の2駅をダイヤに含める");
			if (schedule.stops.size() != 4) { return; }
			const auto& first = schedule.stops.front();
			const auto& last = schedule.stops.back();
			context.expect(portals.contains(first.stationNodeId) && portals.contains(last.stationNodeId)
				&& first.stationNodeId != last.stationNodeId && first.dwellSec == 0 && last.dwellSec == 0, U"別々の地図端を発着しホーム停車を設けない");
			Array<int> expected;
			for (const auto& stop : schedule.stops) { expected << stop.stationNodeId; }
			for (const bool reverse : {false, true})
			{
				const auto route = RailTimetable::route(network, schedule, reverse);
				context.expect(route.size() == network.edges().size() && !route.isEmpty(), U"上下とも幹線全区間を通る");
				schedule.enabled = true;
				manager.update(.1, reverse ? schedule.headwaySec : 0);
				schedule.enabled = false;
				context.expect(manager.trains().size() == 1 && manager.trains().front().reverseService == reverse, U"終端でのみ次便の向きが変わる");
				constexpr double kTripTimeLimit = 6000;
				manager.update(kTripTimeLimit, kTripTimeLimit);
				Array<int> reached;
				for (const auto& event : manager.drainStopEvents()) { if (!event.ended) { reached << event.stationId; } }
				if (reverse) { reached.reverse(); }
				context.expect(manager.trains().isEmpty() && reached == expected, U"列車が発着点から反対の発着点まで全駅を順に走る");
			}
		}
		if (!network.schedules().any([](const auto& s) { return s.outside; })) { return; }
		RailTimetable::applyOutsideDemand(network, 0);
		const float quiet = network.schedules().filter([](const TrainSchedule& s) { return s.outside; }).front().headwaySec;
		RailTimetable::applyOutsideDemand(network, 60000);
		const float busy = network.schedules().filter([](const TrainSchedule& s) { return s.outside; }).front().headwaySec;
		context.expect(busy < quiet, U"A larger population runs through trains more often ({} -> {} minutes)"_fmt(quiet, busy));
		context.expect(!network.getNode(portals.front())->forecourt, U"The portal has no station forecourt");
	});
	runner.add(U"Railway.OutsideSingleTownAndCoast", [=](TestContext& context)
	{
		// 西端が海でも、駅の西向きの端から出て北または南の陸地へ抜けられる。
		World world; flatWorld(world, [](Vec2 point) { return point.x < 2000 ? -20.0f : 20.0f; });
		const auto center = town({26000, 32000}, MapGenerator::SettlementKind::RegionalCity, U"中央");
		TrainNetwork network;
		RailwayAlignment::generate(network, world, {center});
		context.expectEqual(network.schedules().size(), 1, U"1駅でも両側の出口を探す");
		if (network.schedules().isEmpty()) { return; }
		const auto& line = network.schedules().front();
		context.expect(line.outside && line.stops.size() == 3 && RailTimetable::validate(network, line).isEmpty(), U"旅客駅の両側を使い地図外へ直通する");
		if (line.stops.size() != 3) { return; }
		const auto* a = network.getNode(line.stops.front().stationNodeId);
		const auto* b = network.getNode(line.stops.back().stationNodeId);
		context.expect(a->isPortal() && b->isPortal() && a->name != b->name && Min(a->position.x, b->position.x) > 2000,
			U"同じ辺や海上に発着点を置かない");
	});
	runner.add(U"Railway.OutsideRetry", [=](TestContext& context)
	{
		// 西の延長線上は陸地だが取付直線が深い入江を横切る。3 km ずらした候補には通せる。
		World world; flatWorld(world, [](Vec2 p)
		{
			return InRange(p.x, 200.0, 480.0) && Abs(p.y - 32000) < 1000 ? -200.0f : 20.0f;
		});
		const auto a = town({26000, 32000}, MapGenerator::SettlementKind::RegionalCity, U"西");
		const auto b = town({36000, 32000}, MapGenerator::SettlementKind::RegionalCity, U"東");
		TrainNetwork network;
		RailwayAlignment::Audit audit;
		RailwayAlignment::generate(network, world, {a, b}, nullptr, &audit);
		context.expect(audit.outsideAttempts > 2 && audit.outsideAttempts <= 10, U"候補を変えて予算内で再試行する");
		context.expect(audit.underWater == 0 && audit.roadConflicts == 0 && audit.maximumGrade <= GenerationSettings::get().railway_maximumGrade,
			U"延長線も水域・道路・勾配の制約を守る");
		context.expectEqual(network.nodes().count_if([](const auto& n) { return n.isPortal(); }), 2, U"失敗した発着点を残さない");
		context.expect(network.schedules().any([&](const auto& s)
		{
			return s.outside && s.stops.size() == 4 && RailTimetable::validate(network, s).isEmpty();
		}), U"別の発着点まで往復できる");
	});
	runner.add(U"Railway.OutsideOneSideOnly", [=](TestContext& context)
	{
		World world; flatWorld(world, [](Vec2 p)
		{
			return p.x < 2000 || p.y < 2000 || p.y > WORLD_SIZE - 2000 ? -20.0f : 20.0f;
		});
		const auto west = town({26000, 32000}, MapGenerator::SettlementKind::RegionalCity, U"西");
		const auto east = town({36000, 32000}, MapGenerator::SettlementKind::RegionalCity, U"東");
		TrainNetwork network; RailwayAlignment::generate(network, world, {west, east});
		context.expectEqual(network.nodes().count_if([](const auto& node) { return node.isPortal(); }), 1, U"陸のある辺にだけ発着点を建てる");
		context.expectEqual(network.schedules().size(), 2, U"片側からの外部直通と町同士の運行を維持する");
		for (const auto& line : network.schedules())
		{
			context.expect(RailTimetable::validate(network, line).isEmpty(), U"片側だけの接続も往復できる");
			if (line.outside) { context.expectEqual(line.stops.size(), 3, U"発着点から両町へ運行する"); }
		}
	});
	/// 反対側の端が空いているのに、駅から同じ向きに出ていく線路の組の数。通り抜ける列車はその駅で折り返す。
	/// 3 方向以上へ線路が出る分岐駅で、両端とも使ったうえで同じ端を共用するものは数えない。
	const auto sharedStationEnds = [](const TrainNetwork& network)
	{
		int shared = 0;
		for (const auto& node : network.nodes())
		{
			if (!node.isPassengerStation()) { continue; }
			Array<Vec2> leaving;
			for (const int edgeId : node.edgeIds)
			{
				const auto* edge = network.getEdge(edgeId); const auto curve = network.getBezier(edgeId);
				if (!edge || !curve) { continue; }
				const Vec3 point = curve->positionAt(edge->nodeA == node.id ? 60.0f : curve->totalLength - 60.0f);
				leaving << Vec2{ point.x - node.position.x, point.z - node.position.z }.normalized();
			}
			for (size_t i = 0; i < leaving.size(); ++i) for (size_t j = i + 1; j < leaving.size(); ++j)
			{
				shared += leaving[i].dot(leaving[j]) > .5 && !leaving.any([&](Vec2 other) { return other.dot(leaving[i]) < -.5; });
			}
		}
		return shared;
	};
	runner.add(U"Railway.NoNeedlessSwitchback", [=](TestContext& context)
	{
		// 西町—東町の線に、東町の北西にある北町をつなぐ。どちらの駅でも北町に面した端は西町—東町の線が使っている。
		// 同じ駅端から 2 本目を出すと通り抜ける列車が折り返すので、反対端からループで回り込む。
		World world; flatWorld(world, [](Vec2) { return 20.0f; });
		const Array<MapGenerator::Settlement> towns{ town({ 26000, 32000 }, MapGenerator::SettlementKind::RegionalCity, U"西町"),
			town({ 30000, 32000 }, MapGenerator::SettlementKind::RegionalCity, U"東町"), town({ 29000, 36000 }, MapGenerator::SettlementKind::RegionalCity, U"北町") };
		TrainNetwork network; RailwayAlignment::Audit audit; RailwayAlignment::generate(network, world, towns, nullptr, &audit);
		int stations = 0;
		for (const auto& node : network.nodes()) { stations += node.isPassengerStation(); }
		const int shared = sharedStationEnds(network);
		context.expect(stations == 3, U"All three towns get a station ({})"_fmt(stations));
		context.expect(shared == 0 && audit.sharedStationEnds == 0, U"No two tracks leave the same station end ({} pairs, {} ends)"_fmt(shared, audit.sharedStationEnds));
		context.expect(audit.turnarounds >= 1, U"The third town is reached by a loop around a station ({})"_fmt(audit.turnarounds));
		for (const auto& schedule : network.schedules()) { context.expect(RailTimetable::validate(network, schedule).isEmpty(), U"{} runs without reversing"_fmt(schedule.name)); }
	});
	runner.add(U"Railway.GeneratedSeedsSwitchback", [=](TestContext& context)
	{
		// 実際の地形・集落配置で、同じ駅端から 2 本以上の線路が出る（通り抜けると折り返す）駅端の数を記録する。
		TextWriter report{ U"TestResults/railway_switchback_seeds.txt" };
		for (const uint64 seed : { 42ULL, 7ULL, 20260316ULL })
		{
			World world; world.reserveChunks(); world.setGenerationParams(seed, WORLD_SIZE, WORLD_SIZE);
			Array<HeightMapResult> buffer(WORLD_CHUNKS * WORLD_CHUNKS);
			std::atomic<int> next{ 0 };
			Array<std::thread> workers;
			for (int worker = 0; worker < Max(1, static_cast<int>(std::thread::hardware_concurrency())); ++worker)
			{
				workers.emplace_back([&] { for (int index = next++; index < static_cast<int>(buffer.size()); index = next++) { buffer[index] = world.buildHeightMap({ index % WORLD_CHUNKS, index / WORLD_CHUNKS }); } });
			}
			for (auto& worker : workers) { worker.join(); }
			for (int index = 0; index < static_cast<int>(buffer.size()); ++index) { world.installChunkDirect({ index % WORLD_CHUNKS, index / WORLD_CHUNKS }, std::move(buffer[index])); }
			auto towns = MapGenerator::placeAllSettlements(seed, world);
			for (size_t i = 0; i < towns.size(); ++i) { towns[i].name = U"町{}"_fmt(i); towns[i].reading = U"Machi {}"_fmt(i); }
			const Stopwatch timer{ StartImmediately::Yes };
			DebugLog::initialize(U"TestResults/railway_switchback_seed_{}.log"_fmt(seed));
			TrainNetwork network; RailwayAlignment::Audit audit; RailwayAlignment::generate(network, world, towns, nullptr, &audit);
			DebugLog::shutdown();
			int stations = 0;
			for (const auto& node : network.nodes()) { stations += node.isPassengerStation(); }
			const int shared = sharedStationEnds(network);
			// 線路と駅の平面位置（路線図の比較用）。
			TextWriter geometry{ U"TestResults/railway_switchback_seed_{}_geometry.txt"_fmt(seed) };
			for (const auto& edge : network.edges())
			{
				const auto curve = network.getBezier(edge.id); if (!curve) { continue; }
				String line = U"E";
				for (int i = 0; i <= 4; ++i) { const Vec3 p = curve->evaluate(i / 4.0f); line += U" {:.0f},{:.0f}"_fmt(p.x, p.z); }
				geometry << line;
			}
			for (const auto& node : network.nodes()) { if (node.type == TrackNodeType::Station) { geometry << U"S {:.0f},{:.0f} {}"_fmt(node.position.x, node.position.z, node.isPortal() ? 1 : 0); } }
			const auto portals = network.nodes().count_if([](const auto& node) { return node.isPortal(); });
			int through = 0;
			for (const auto& schedule : network.schedules())
			{
				if (!schedule.outside) { continue; }
				context.expect(RailTimetable::validate(network, schedule).isEmpty(), U"外部直通の往復経路が成立する");
				through += network.getNode(schedule.stops.front().stationNodeId)->isPortal() && network.getNode(schedule.stops.back().stationNodeId)->isPortal();
			}
			if (portals == 2) { context.expectEqual(through, 1, U"両端があるときは通しのダイヤを作る"); }
			report << U"seed={} towns={} stations={} edges={} sharedPairs={} sharedStationEnds={} turnarounds={} reversingJunctions={} portals={} through={} trials={} grade={} conflicts={} water={} seconds={:.1f}"_fmt(
				seed, towns.size(), stations, network.edges().size(), shared, audit.sharedStationEnds, audit.turnarounds, audit.reversingJunctions,
				portals, through, audit.outsideAttempts, audit.maximumGrade, audit.roadConflicts, audit.underWater, timer.sF());
			context.expect(shared <= 1, U"seed {}: tracks rarely leave a station on the same side ({})"_fmt(seed, shared));
		}
	});
	runner.add(U"Expressway.GeneratedTerrainSeeds", [=](TestContext& context)
	{
		// 実際の地形・集落配置で、種ごとに本線が地図を貫通し IC を持つことを確かめる（一般道なし）。
		TextWriter report{ U"TestResults/expressway_outside_seeds.txt" };
		for (const uint64 seed : { 42ULL, 7ULL, 20260316ULL })
		{
			World world; world.reserveChunks(); world.setGenerationParams(seed, WORLD_SIZE, WORLD_SIZE);
			const Stopwatch timer{ StartImmediately::Yes };
			Array<HeightMapResult> buffer(WORLD_CHUNKS * WORLD_CHUNKS);
			std::atomic<int> next{ 0 };
			Array<std::thread> workers;
			for (int worker = 0; worker < Max(1, static_cast<int>(std::thread::hardware_concurrency())); ++worker)
			{
				workers.emplace_back([&] { for (int index = next++; index < static_cast<int>(buffer.size()); index = next++) { buffer[index] = world.buildHeightMap({ index % WORLD_CHUNKS, index / WORLD_CHUNKS }); } });
			}
			for (auto& worker : workers) { worker.join(); }
			for (int index = 0; index < static_cast<int>(buffer.size()); ++index) { world.installChunkDirect({ index % WORLD_CHUNKS, index / WORLD_CHUNKS }, std::move(buffer[index])); }
			auto towns = MapGenerator::placeAllSettlements(seed, world);
			for (size_t i = 0; i < towns.size(); ++i) { towns[i].name = U"町{}"_fmt(i); towns[i].reading = U"Machi {}"_fmt(i); }
			RoadNetwork roads;
			DebugLog::initialize(U"TestResults/expressway_seed_{}.log"_fmt(seed));
			const auto summary = ExpresswayNetwork::generate(seed, world, roads, towns);
			DebugLog::shutdown();
			const size_t ends = auditExpressway(context, roads, summary, U"seed {}"_fmt(seed));
			const auto geometry = auditGeometry(context, roads, summary, U"seed {}"_fmt(seed));
			saveSignSheet(roads, Format(seed));
			report << U"seed={} towns={} lines={} lengthKm={:.1f} interchanges={} junctions={} borderEnds={} mainlineRadius={:.0f} kinkDegrees={:.2f} rampRadius={:.0f}/{:.0f} seconds={:.1f}"_fmt(
				seed, towns.size(), summary.lines, summary.lengthKm, summary.interchanges, summary.junctions, ends, geometry.mainlineRadius, geometry.kinkDegrees, geometry.rampRadius, geometry.rampRequired, timer.sF());
		}
	});
	runner.add(U"MapSigns.TownBillboardLayout", [](TestContext& context)
	{
		RegisterAssets(); const Font font = FontAsset(Asset::CJK24);
		GameCamera camera; camera.setState({30000, 20, 30000}, 1800, 0, .8f);
		Array<TownBillboards::Place> places{{{30000, 50, 30000}, U"城下町", 2}, {{30000, 50, 30000}, U"重なる村", 0}, {{30600, 50, 30000}, U"山里", 0}};
		const auto labels = TownBillboards::layout(places, camera, Scene::Size(), font);
		context.expect(!labels.isEmpty() && labels.front().name == U"城下町", U"Town label follows its world anchor and takes priority over overlapping village");
		for (size_t i = 0; i < labels.size(); ++i)
			for (size_t j = i + 1; j < labels.size(); ++j) { context.expect(!labels[i].bounds.intersects(labels[j].bounds), U"Name billboards do not overlap"); }
		if (!labels.isEmpty())
		{
			const auto hidden = TownBillboards::layout(places, camera, Scene::Size(), font, {labels.front().bounds});
			context.expect(hidden.isEmpty() || hidden.front().name != U"城下町", U"Actual HUD rectangles exclude anchored labels");
		}
		const RenderTexture target{Scene::Size()};
		{ const ScopedRenderTarget2D scope{target.clear(ColorF{.1})}; TownBillboards::draw(labels, font); } Graphics2D::Flush();
		Image image; target.readAsImage(image); image.save(U"Screenshot/town_billboards.png");
		int glyphPixels = 0, strayPixels = 0;
		for (int y = 0; y < image.height(); ++y) for (int x = 0; x < image.width(); ++x)
		{
			if (image[y][x].r < 160) { continue; }
			bool inside = false; for (const auto& label : labels) { inside |= label.bounds.stretched(4, 15).contains(Vec2{x, y}); }
			if (inside) { ++glyphPixels; } else { ++strayPixels; }
		}
		context.expect(glyphPixels > 40 && strayPixels == 0, U"GPU readback has readable glyphs only inside label bounds, with no atlas spill");
		camera.setWalkingState({30000, 20, 30000}, 0);
		context.expect(TownBillboards::layout(places, camera, Scene::Size(), font).isEmpty(), U"Walking keeps the forward view free of town billboards");
		camera.setDrivingState({30000, 20, 30000}, 0, 0);
		context.expect(TownBillboards::layout(places, camera, Scene::Size(), font).isEmpty(), U"Driving uses the fixed header instead of world billboards");
	});

	runner.add(U"MapSigns.RouteHeaderSelection",[](TestContext& context)
	{
		RegisterAssets();RoadNetwork network;const int a=network.addNode({100,20,100}),b=network.addNode({100,20,300});
		const int edge=*network.addEdge(a,b,{100,20,167},{100,20,233});network.getEdge(edge)->edgeState=EdgeState::Existing;
		const int route=network.addRoute(RoadRouteKind::NationalRoute,U"国道178号",{edge},178);
		GameCamera camera;camera.setWalkingState({100,20,200},0);RoadRouteSignRenderer renderer;
		const RenderTexture target{Scene::Size()};
		{const ScopedRenderTarget2D scope{target.clear(ColorF{.1})};renderer.render(network,camera);}Graphics2D::Flush();
		Image image;target.readAsImage(image);image.save(U"Screenshot/national_route_header.png");
		context.expect(renderer.hitTest(NavigationHeader::routeBounds(Scene::Size()).center())==route,U"The actual national-road header opens the road beneath the camera");
		context.expect(!renderer.hitTest(Scene::CenterF()),U"No invisible route hit area remains in the forward view");
		camera.setOverviewState({100,20,200},800,0,.8f);renderer.render(network,camera);
		context.expect(!renderer.hitTest(NavigationHeader::routeBounds(Scene::Size()).center()),U"Overview has no fixed route header hit area");
		camera.setDrivingState({100,20,200},0,0);renderer.render(network,camera);
		context.expect(renderer.hitTest(NavigationHeader::routeBounds(Scene::Size()).center())==route,U"Driving retains the top route header");
		camera.setWalkingState({10000,20,10000},0);renderer.render(network,camera);
		context.expect(!renderer.hitTest(NavigationHeader::routeBounds(Scene::Size()).center()),U"Leaving the road removes its stale clickable label");
	});

	runner.add(U"MapSigns.VisibleTerrainDetail",[](TestContext& context)
	{
		MapTerrainLayer tile;int samples=0;
		const auto height=[&](Vec2 p){++samples;return static_cast<float>(90+60*Math::Sin(p.x/18)*Math::Cos(p.y/28));};
		context.expect(tile.update({30000,30000,500,500},{512,512},height),U"First local tile samples actual terrain");
		context.expect(tile.metersPerPixel<1.5,U"A 500 m map has metre-scale terrain sampling instead of 128 m texels");
		const int before=samples;
		context.expect(!tile.update({30001,30001,500,500},{512,512},height) && samples==before,U"Small camera steps reuse the padded terrain tile");
		const RenderTexture target{512,512};{const ScopedRenderTarget2D scope{target};tile.texture.draw();}Graphics2D::Flush();
		Image image;target.readAsImage(image);image.save(U"Screenshot/map_terrain_detail.png");
		int changes=0;for (int y=10;y<500;y+=10) for (int x=10;x<500;++x) {changes+=Abs(int(image[y][x].g)-int(image[y][x-1].g))>2;}
		context.expect(changes>3000,U"Narrow valleys and slopes remain visible at neighbourhood scale");
		context.expect(tile.update({30125,30125,250,250},{512,512},height) && tile.metersPerPixel<.75,U"Zooming in resamples terrain");
	});
	runner.add(U"MapSigns.TerrainTextureRegistration",[](TestContext& context)
	{
		Image source{64,64,Palette::Red};for (int y=0;y<64;++y) for (int x=32;x<64;++x) {source[y][x]=Palette::Blue;}
		const Texture terrain{source}; const RectF region{29000,29000,2000,2000};const RectF rect{0,0,300,300};
		const Font font{14};WorldMapView data;LocalMapView map;map.follow({30000,30000},{0,-1});map.zoomIndex=2;
		for (const Vec2 direction : {Vec2{0,-1},Vec2{1,0},Vec2{0,1},Vec2{-1,0}})
		{
			map.headingUp=true;map.follow(map.center,direction);const RenderTexture target{300,300};
			{const ScopedRenderTarget2D scope{target.clear(Palette::Black)};map.draw(rect,terrain,font,data,region);}Graphics2D::Flush();
			Image image;target.readAsImage(image);
			const Point red=map.toScreen({29600,30000},rect).asPoint(),blue=map.toScreen({30400,30000},rect).asPoint();
			context.expect(image[red].r>200 && image[red].b<30 && image[blue].b>200 && image[blue].r<30,U"Terrain and vector coordinates remain aligned for all four camera headings");
		}
		data.open(map.center);data.zoom=32;const Size size{960,640};const RenderTexture target{size};
		{const ScopedRenderTarget2D scope{target};data.draw(size,terrain,font,map.center,region);}Graphics2D::Flush();
		Image image;target.readAsImage(image);const Point red=data.toScreen({29600,30000},size).asPoint(),blue=data.toScreen({30400,30000},size).asPoint();
		context.expect(image[red].r>200 && image[blue].b>200 && red.x>blue.x,U"Full and local maps share terrain orientation");
	});
	runner.add(U"MapSigns.GpuFrontAndBack",[](TestContext& context)
	{
		const auto directory=FileSystem::CurrentDirectory();FileSystem::ChangeCurrentDirectory(directory+U"../../App/");
		Image artwork{128,128,Palette::White};for (int y=0;y<128;++y) for (int x=0;x<128;++x)
		{artwork[y][x]=(x<64 && y<64) ? Palette::Red : Palette::Blue;}
		const Texture texture{artwork};const Size size{320,320};
		for (int kind=0;kind<5;++kind)
		{
			const auto type=std::array<RoadSignType,4>{RoadSignType::Stop,RoadSignType::SpeedLimit,RoadSignType::NationalRoute,RoadSignType::CurveWarning}[Min(kind,3)];
			const auto frontData=kind==4 ? GuideSign::CreateBoardMesh(.9,.6) : RoadSign::CreateBoardMesh(type);
			const Mesh front{frontData},back{RoadSign::CreateBoardBackingMesh(frontData)};
			for (int facing=0;facing<2;++facing) for (int approach=0;approach<2;++approach)
			{
				const Mat4x4 transform=Mat4x4::RotateY(facing==0 ? 0.0f : static_cast<float>(Math::Pi));
				const double side=(facing==0 ? -1.0 : 1.0)*(approach==0 ? 1 : -1);
				const BasicCamera3D camera{size,35_deg,Vec3{0,0,side*2},Vec3{0,0,0}};
				const RenderTexture target{size,TextureFormat::R8G8B8A8_Unorm_SRGB,HasDepth::Yes};
				{
					const ScopedRenderTarget3D scope{target.clear(ColorF{.12})};
					const ScopedRenderStates3D state{DepthStencilState::DepthTestWrite,RasterizerState::SolidCullBack};
					Graphics3D::SetCameraTransform(camera);Graphics3D::SetGlobalAmbientColor(ColorF{1});Graphics3D::SetSunColor(ColorF{0});
					back.draw(transform,ColorF{.55});front.draw(transform,texture);
				}Graphics3D::Flush();Image image;target.readAsImage(image);
				int saturated=0,red=0;double redX=0,redY=0;
				for (int y=0;y<320;++y) for (int x=0;x<320;++x)
				{
					const auto pixel=image[y][x];saturated+=Max(pixel.r,Max(pixel.g,pixel.b))-Min(pixel.r,Min(pixel.g,pixel.b))>70;
					if (pixel.r>200 && pixel.b<70) {++red;redX+=x;redY+=y;}
				}
				context.expect(approach==0 ? saturated>5000 : saturated==0,U"Symbols appear only from the approaching driver's side, never through the metal back");
				if (approach==0) {context.expect(red>500 && redX/red<160 && redY/red<160,U"The top-left texture corner stays top-left, without inverted text or turn arrows");}
				if (facing==0) {image.save(directory+U"Screenshot/sign_face_{}_{}.png"_fmt(kind,approach));}
			}
		}
		Graphics3D::SetSunColor(ColorF{1});Graphics3D::SetGlobalAmbientColor(ColorF{.5});FileSystem::ChangeCurrentDirectory(directory);
	});

	runner.add(U"MapSigns.CameraHandedness",[](TestContext& context)
	{
		const Size size{800,600}; const RectF rect{0,0,240,240};
		for (const Vec3 direction : {Vec3{0,0,1},Vec3{1,0,0},Vec3{0,0,-1},Vec3{-1,0,0}})
		{
			const BasicCamera3D camera{size,60_deg,Vec3{0,2,0},direction*100+Vec3{0,2,0}};
			const Vec3 right=tangentToRight(direction);
			const Float3 projected=camera.worldToScreenPoint(Float3{direction*100+right*10+Vec3{0,2,0}});
			LocalMapView map; map.headingUp=true; map.follow({0,0},{direction.x,direction.z});
			const Vec2 onMap=map.toScreen({right.x*100,right.z*100},rect);
			context.expect(projected.x>400 && onMap.x>map.body(rect).center().x,U"A landmark on the driver's right stays on the right of the heading-up map");
		}
	});
	runner.add(U"MapSigns.BoardFrontFaces",[](TestContext& context)
	{
		const auto directory=FileSystem::CurrentDirectory(); FileSystem::ChangeCurrentDirectory(directory+U"../../App/");
		for (auto type : {RoadSignType::Stop,RoadSignType::SpeedLimit,RoadSignType::NationalRoute,RoadSignType::CurveWarning})
		{
			const auto mesh=RoadSign::CreateBoardMesh(type);int wrong=0;
			for (const auto triangle : mesh.indices)
			{
				const Vec3 a{mesh.vertices[triangle.i0].pos},b{mesh.vertices[triangle.i1].pos},c{mesh.vertices[triangle.i2].pos};
				wrong+=(b-a).cross(c-a).z>=0;
			}
			context.expectEqual(wrong,0,U"Only local -Z front faces may carry a road sign symbol");
		}
		const auto guide=GuideSign::CreateBoardMesh(3,2);
		context.expect(guide.vertices.front().normal.z<0,U"Guide boards use the same front as warning and regulatory signs");
		FileSystem::ChangeCurrentDirectory(directory);
	});
	runner.add(U"MapSigns.CurveTravelDirection",[](TestContext& context)
	{
		RoadNetwork network; const int a=network.addNode({0,10,0}),b=network.addNode({200,10,200});
		const auto id=network.addEdge(a,b,{0,10,110},{90,10,200}); context.expect(id.has_value(),U"Build a right-hand bend");
		if (!id) { return; }
		const auto signs=RoadSign::InferAutoForEdge(*network.getEdge(*id),network); int curves=0;
		for (const auto& sign : signs) if (sign.type==RoadSignType::CurveWarning)
		{
			++curves;context.expectEqual(sign.auxValue,sign.nodeEndId==b ? 2 : 1,U"The same curve is right going A to B and left going B to A");
		}
		context.expectEqual(curves,2,U"Both approaches receive a curve warning");
	});
	runner.add(U"MapSigns.NavigationHeaderLayout",[](TestContext& context)
	{
		const Font font{FontMethod::MSDF,24,Typeface::CJK_Regular_JP};
		for (const Size size : {Size{960,640},Size{1280,720},Size{1920,1080}})
		{
			const RenderTexture target{size};
			{ const ScopedRenderTarget2D scope{target.clear(Color{35,55,65})};
				NavigationHeader::drawPlace(size,font,U"山あいの長い名前の中央地区",U"Yamaai Chuo");
				NavigationHeader::drawRoute(size,font,178,U"山あい街道"); }
			Graphics2D::Flush();Image image;target.readAsImage(image);image.save(U"Screenshot/navigation_header_{}.png"_fmt(size.x));
			int lower=0,painted=0;for (int y=0;y<size.y;++y) for (int x=0;x<size.x;++x)
			{ if (image[y][x]!=image[0][0]) { ++painted;lower+=y>=90; } }
			context.expect(painted>2000 && lower==0,U"Location and route are readable at the top and never cover the road ahead");
			const auto bounds=NavigationHeader::placeBounds(size);
			context.expect(bounds.x>=370 && bounds.rightX()<=size.x-370,U"The header fits between the city information panels");
		}
	});

	runner.add(U"MapTransport.CartographySurvivesFontAtlasUpdates",[](TestContext& context)
	{
		const Size size=Scene::Size();
		const Font font{FontMethod::MSDF,14,Typeface::CJK_Regular_JP};
		const Texture terrain{Image{16,16,Color{70,100,140}}};
		WorldMapView map; map.open({32768,32768}); map.zoom=16;
		map.labels<<WorldMapView::Label{{31000,31000},U"山あい中央駅",true};
		const String characters=U"川淵栄西中田梅城下草常願磯浜椿御根北杉林菅峰山松木福岬奥島春寺王市地本東谷大水江秋角宮泉池土芦石長坪街路図運転速度鉄道車庫路線駅乗客";
		// Force multiple 2D vertex/index-buffer batches, as the city map does.
		for (int line=0;line<1200;++line)
		{
			WorldMapView::Stroke street; street.width=3;
			street.bounds={30000,30000,5000,5000};
			for (int point=0;point<300;++point) { street.points << Vec2{30000+point*16.0,30500+line*.05}; }
			map.streets<<std::move(street);
		}
		int worstWhite=0;
		for (size_t frame=0;frame<18;++frame)
		{
			context.expect(System::Update(),U"The real frame boundary remains available during map replay");
			{
				font(characters.substr(0,Min(characters.size(),(frame+1)*4))).draw(10,10);
				map.pan({5,2},size); map.draw(size,terrain,font,{0,0});
			}
			ScreenCapture::RequestCurrentFrame();
			context.expect(System::Update(),U"Present the regenerated map without an explicit flush");
			Image image;context.expect(ScreenCapture::GetFrame(image),U"Read the actual presented frame");
			int white=0;
			for (int y=200;y<450;++y) for (int x=150;x<850;++x)
			{
				const auto pixel=image[y][x];white+=pixel.r>230 && pixel.g>230 && pixel.b>230;
			}
			worstWhite=Max(worstWhite,white);
			if (frame==17) { image.save(U"Screenshot/map_font_atlas.png"); }
		}
		context.expectEqual(worstWhite,0,U"Panning with newly cached MSDF glyphs must not place the font atlas over blank terrain");
	});
	/// @brief Exercise the actual minimap input producer against foreground panel ownership.
	runner.add(U"MapTransport.PanelOcclusionClickAndWheel", [](TestContext& context)
	{
		RegisterAssets();
		CityHud hud; hud.updateLayout({1280,768},false,false,false);
		const RectF minimap = *hud.minimapBounds();
		MinimapRenderer renderer; renderer.setSmallBounds(minimap);
		PanelManager panels; panels.registerPanel(U"signal",{700,550},true,true);
		const Vec2 focus{32768,32768}, cursor = minimap.center();
		for (int repeat = 0; repeat < 2; ++repeat)
		{
			panels.show(U"signal",U"Signal",{570,10});
			context.expect(panels.isMouseOnAnyPanel(cursor),U"The signal panel covers the minimap body");
			renderer.updateInput(focus,cursor,true,0,false,panels.isMouseOnAnyPanel(cursor));
			context.expect(!renderer.fullScreen() && !renderer.consumedInput(),U"A blank foreground panel click cannot open or be consumed by the hidden minimap");
			renderer.mapView().close();
			const double span = renderer.localView().span();
			renderer.updateInput(focus,cursor,false,-1,false,panels.isMouseOnAnyPanel(cursor));
			context.expectNear(renderer.localView().span(),span,0,U"Scrolling the foreground panel cannot zoom the hidden minimap");
			context.expect(!renderer.consumedInput(),U"The foreground panel retains its wheel input");
			panels.hide(U"signal");
			renderer.updateInput(focus,cursor,false,1,false,panels.isMouseOnAnyPanel(cursor));
			context.expect(renderer.localView().span()>span,U"Hiding the panel restores the exposed minimap wheel");
			renderer.localView().zoomIndex = 2;
		}
		panels.show(U"signal",U"Signal",{10,250});
		context.expect(!panels.isMouseOnAnyPanel(cursor),U"A visible panel elsewhere does not own the minimap");
		renderer.updateInput(focus,{800,600},true,0,false,panels.isMouseOnAnyPanel({800,600}));
		context.expect(!renderer.fullScreen() && !renderer.consumedInput(),U"A click outside both surfaces does not activate the map");
		renderer.updateInput(focus,cursor,true,0,false,panels.isMouseOnAnyPanel(cursor));
		context.expect(renderer.fullScreen() && renderer.consumedInput(),U"An uncovered minimap opens even with a panel elsewhere");
	});

	runner.add(U"MapTransport.PanelOcclusionClosingClick", [](TestContext& context)
	{
		RegisterAssets();
		CityHud hud; hud.updateLayout({1280,768},false,false,false);
		const RectF minimap = *hud.minimapBounds();
		MinimapRenderer renderer; renderer.setSmallBounds(minimap);
		PanelManager panels; panels.registerPanel(U"signal",{700,550},true,true);
		panels.show(U"signal",U"Signal",{570,88});
		const Vec2 cursor{1258,100}, focus{32768,32768};
		context.expect(renderer.localView().body(minimap).contains(cursor),U"The moved panel close button overlaps the minimap body");
		renderer.updateInput(focus,cursor,true,0,false,panels.isMouseOnAnyPanel(cursor));
		if (!renderer.consumedInput()) { panels.handleInput(cursor,true,true,0); }
		context.expect(!renderer.fullScreen(),U"The closing click cannot fall through into the map");
		context.expect(!panels.isVisible(U"signal") && panels.consumedInput(),U"The actual panel handler closes the panel and consumes the click");
		renderer.mapView().close();
		panels.hide(U"signal");
		renderer.updateInput(focus,cursor,false,0,false,panels.isMouseOnAnyPanel(cursor));
		context.expect(!renderer.fullScreen() && !renderer.consumedInput(),U"The held button after closing cannot replay the close as a map click");
		renderer.updateInput(focus,cursor,true,0,false,panels.isMouseOnAnyPanel(cursor));
		context.expect(renderer.fullScreen(),U"A fresh click after dismissal can open the exposed map");
	});

	runner.add(U"MapTransport.PanelOcclusionKeyboardAndFullMap", [](TestContext& context)
	{
		RegisterAssets();
		GameInput::buffer = KeyboardActionBuffer{};
		GameInput::textInput = nullptr; GameInput::textOwnedFrame = false;
		CityHud hud; hud.updateLayout({1280,768},false,false,false);
		const RectF minimap = *hud.minimapBounds();
		MinimapRenderer renderer; renderer.setSmallBounds(minimap);
		PanelManager panels; panels.registerPanel(U"signal",{700,550},true,true);
		panels.show(U"signal",U"Signal",{570,10});
		const Vec2 focus{32768,32768}, cursor = minimap.center();
		GameInput::buffer.update({{0,9000,KeyM.code(),true,false}},true);
		renderer.updateInput(focus,cursor,false,0,GameInput::down(KeyM),panels.isMouseOnAnyPanel(cursor));
		context.expect(renderer.fullScreen() && renderer.consumedInput(),U"Keyboard M opens the map even while a panel owns the pointer");
		renderer.mapView().center = {30000,30000};
		renderer.mapView().showContext({100,100},Scene::Size());
		GameInput::buffer.update({{0,9001,KeyHome.code(),true,false}},true);
		renderer.updateInput(focus,cursor,false,0,false,panels.isMouseOnAnyPanel(cursor));
		context.expectNear(renderer.mapView().center.distanceFrom(focus),0,1e-6,U"The full map retains Home even over the underlying panel");
		context.expect(renderer.fullScreen() && !renderer.mapView().contextWorld,U"Full-map input clears its context without exposing the panel");
		GameInput::buffer.update({{0,9002,KeyEscape.code(),true,false}},true);
		renderer.updateInput(focus,cursor,false,0,false,panels.isMouseOnAnyPanel(cursor));
		context.expect(!renderer.fullScreen() && renderer.consumedInput(),U"Full-map Escape closes only the map and owns the closing frame");
		context.expect(panels.isVisible(U"signal"),U"Closing the map preserves the underlying signal panel");
		GameInput::buffer = KeyboardActionBuffer{};
	});

	runner.add(U"MapTransport.LocalMapFollowAndControls",[](TestContext& context)
	{
		LocalMapView local; const RectF rect{20,20,240,240}; local.follow({30000,30000},{1,0});
		context.expectNear(local.toScreen(local.center,rect).distanceFrom(local.body(rect).center()),0,1e-8,U"The camera stays at the middle of the local map");
		const Vec2 sample=local.center+Vec2{100,130};
		for (int orientation=0;orientation<2;++orientation)
		{
			local.headingUp=orientation==1;
			context.expectNear(local.toWorld(local.toScreen(sample,rect),rect).distanceFrom(sample),0,1e-7,U"Rotated map coordinates round-trip");
		}
		const Vec2 ahead=local.toScreen(local.center+Vec2{100,0},rect);
		context.expect(ahead.y<local.body(rect).center().y && Abs(ahead.x-local.body(rect).center().x)<1e-8,U"Heading east puts east at the top in heading-up mode");
		const double before=local.span();
		context.expect(local.interact(rect,local.zoomButton(rect,true).center(),true,0)==LocalMapView::Action::None && local.span()<before,U"Zoom controls do not accidentally open the full map");
		local.interact(rect,local.orientationButton(rect).center(),true,0);
		context.expect(!local.headingUp,U"Orientation toggles back to north-up");
		context.expect(local.interact(rect,local.body(rect).center(),true,0)==LocalMapView::Action::OpenFullScreen,U"Clicking map content opens the full map");
		WorldMapView data; data.streets<<WorldMapView::Stroke{{{29500,30000},{30500,30000}},RectF{29500,29999,1000,2},10,1};
		const Font font{FontMethod::MSDF,14}; const Texture terrain{Image{4,4,Color{130,165,110}}};
		for (int orientation=0;orientation<2;++orientation)
		{
			local.headingUp=orientation==1; const RenderTexture target{Size{280,280}};
			const Rect scissor{3,4,260,260};Graphics2D::SetScissorRect(scissor);
			{ const ScopedRenderTarget2D scope{target.clear(Palette::Black)};local.draw(rect,terrain,font,data); }
			context.expect(Graphics2D::GetScissorRect()==scissor,U"The map restores its caller's clipping rectangle");
			Graphics2D::Flush();Image image;target.readAsImage(image);image.save(U"Screenshot/local_map_{}.png"_fmt(orientation));
			const Point center=local.body(rect).center().asPoint();
			context.expect(image[center].r>image[center].g && image[0][0]==Palette::Black,U"The viewpoint marker is visible and drawing stays inside the map bounds");
		}
	});

	runner.add(U"MapTransport.StationAndDepotCurveLimits",[](TestContext& context)
	{
		TrainNetwork tight; const int a=tight.addStation({100,20,200},U"急曲線"),b=tight.addStation({300,20,400},U"終点");
		tight.addEdge(a,b,{250,20,200},{150,20,400});
		context.expect(RailwaySite::stationMinimumRadius(tight,a)<RailwaySite::kStationMinimumRadius,U"A sharp bend cannot qualify as a station or depot entrance");
		World world;world.reserveChunks();world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		world.installChunkDirect({0,0},HeightMapResult{Grid<float>(HEIGHT_CELLS+1,HEIGHT_CELLS+1,10),10,10});
		RoadNetwork roads;String error;const auto before=tight.saveState().formatMinimum();
		context.expect(!RailDepotBuilder::add(tight,world,roads,a,error) && tight.saveState().formatMinimum()==before,U"Invalid station curvature rejects a depot before changing any track");
		TrainNetwork straight;const int c=straight.addStation({100,20,200},U"直線"),d=straight.addStation({800,20,200},U"終点");
		straight.addEdge(c,d,{330,20,200},{560,20,200});
		context.expect(RailDepotBuilder::add(straight,world,roads,c,error),U"A longer lead is searched until the depot approach radius is feasible");
		for (const auto& edge : straight.edges())
		{
			if (!edge.depotTrack) { continue; }
			const bool siding=straight.getNode(edge.nodeB)->type==TrackNodeType::Buffer;
			context.expect(straight.getBezier(edge.id)->minimumHorizontalRadius()>=(siding ? RailwaySite::kSidingMinimumRadius : RailwaySite::kDepotApproachMinimumRadius),U"Every accepted lead and siding satisfies its own radius limit");
		}
	});
	runner.add(U"MapTransport.GeneratedStationApproaches",[](TestContext& context)
	{
		World world;world.reserveChunks();world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		for (int z=0;z<7;++z) for (int x=0;x<7;++x) { world.installChunkDirect({x,z},HeightMapResult{Grid<float>(HEIGHT_CELLS+1,HEIGHT_CELLS+1,20),20,20}); }
		MapGenerator::Settlement a,b;a.center={1000,1000};b.center={4100,3700};a.name=U"西町";b.name=U"東町";
		a.plan.station=b.plan.station=Vec2{0,0};b.gridAxisX={0,1};b.gridAxisZ={-1,0};
		TrainNetwork network;RailwayAlignment::Audit audit; RailwayAlignment::generate(network,world,{a,b},nullptr,&audit);
		TextWriter diagnostic{U"TestResults/rail_generation_audit.txt"};
		for (const auto& item : audit.candidates) { diagnostic << U"variant={} profile={} radius={} grade={}"_fmt(item.variant,item.profile,item.radius,item.grade); }
		context.expect(!network.schedules().isEmpty(),U"Reserving straight station space still allows an actual terrain-generated route");
		for (const auto& node : network.nodes())
		{
			if (node.type!=TrackNodeType::Station) { continue; }
			context.expect(RailwaySite::stationMinimumRadius(network,node.id)>=RailwaySite::kStationMinimumRadius,U"The full generated platform length meets the station curvature limit");
		}
	});
	runner.add(U"MapTransport.VegetationClearance",[](TestContext& context)
	{
		const Polygon road{Array<Vec2>{{-50,-4},{50,-4},{50,4},{-50,4}}};
		context.expect(!TreeGeometry::clearOfCorridor({0,6.1},15,road),U"A tree previously accepted by the 2m trunk rule is rejected when its crown overlaps the road");
		for (const bool cedar : {false,true}) for (uint32 seed=0;seed<12;++seed)
		{
			const auto tree=TreeGeometry::build(seed,cedar,true);const double width=cedar ? 11.4 : 17.1;
			for (const auto* part : {&tree.wood,&tree.leaves,&tree.distant}) for (const auto& vertex : part->vertices)
			{
				context.expect(Vec2{vertex.pos.x,vertex.pos.z}.length()*width+.8<TreeGeometry::horizontalClearance(width),U"All tree LOD vertices and sway fit within the enforced transport clearance");
			}
		}
		World world;world.reserveChunks();world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		world.installChunkDirect({0,0},HeightMapResult{Grid<float>(HEIGHT_CELLS+1,HEIGHT_CELLS+1,30),30,30});
		TrainNetwork rail;const int a=rail.addStation({100,31,300},U"西"),b=rail.addStation({900,31,300},U"東");
		rail.addEdge(a,b,{366,31,300},{633,31,300});
		const auto sites=RailwaySite::landscapeFootprints(rail,world);bool blocked=false;
		for (const auto& site : sites)
		{
			const Polygon corridor{Array<Vec2>{site.begin(),site.end()}};
			blocked|=!TreeGeometry::clearOfCorridor({500,304},15,corridor);
		}
		context.expect(blocked,U"The middle of a railway is excluded from woodland, far beyond its station footprints");
	});
	runner.add(U"MapTransport.TunnelJunctionPassage",[](TestContext& context)
	{
		World world;world.reserveChunks();world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		world.installChunkDirect({0,0},HeightMapResult{Grid<float>(HEIGHT_CELLS+1,HEIGHT_CELLS+1,70),70,70});
		RoadNetwork roads;
		const auto add=[&](Vec3 a,Vec3 b)
		{
			const int start=roads.addNode(a),end=roads.addNode(b);
			const int id=*roads.addEdge(start,end,a.lerp(b,1.0/3),a.lerp(b,2.0/3),RoadType::LocalRoad,2);
			auto* edge=roads.getEdge(id);edge->useElevation=true;edge->tunnel=true;edge->edgeState=EdgeState::Open;return id;
		};
		const int horizontal=add({100,40,300},{500,40,300});add({300,40,100},{300,40,500});
		const auto before=TunnelGeometry::build(*roads.getBezier(horizontal),world,roads.getEdge(horizontal)->totalWidth(),false);
		context.expect(hitsMesh(before.lining,{300,41.3,300},{0,0,1},50),U"The old independent lining reproduces a wall across a crossing tunnel");
		context.expect(roads.resolveIntersections(),U"Crossing road tunnels at the same elevation gain a shared graph node");
		int junction=-1;
		for (const auto& node : roads.nodes()) { if (node.attachments.size()==4) { junction=node.id; } }
		context.expect(junction>=0,U"The underground crossing is a four-way intersection");
		if (junction<0) { return; }
		roads.rebuildLaneConnections(junction);
		context.expect(roads.getNode(junction)->laneConnections.size()>=8,U"The junction has drivable turning connections");
		const auto sections=TunnelGeometry::buildRoadNetwork(world,roads);int blocked=0;bool roof=false;
		for (const auto& section : sections)
		{
			for (const Vec3 direction : {Vec3{1,0,0},Vec3{-1,0,0},Vec3{0,0,1},Vec3{0,0,-1}})
			{
				blocked+=hitsMesh(section.geometry.lining,{300,41.3,300},direction,70);
			}
			roof|=hitsMesh(section.geometry.lining,{300,41.3,300},{0,1,0},9);
		}
		TextWriter{U"TestResults/tunnel_junction.txt"}.write(U"blocked={} roof={} sections={}"_fmt(blocked,roof,sections.size()));
		context.expect(blocked==0 && roof,U"All four branches remain open at driver height while the chamber retains a ceiling");
		const Size size{960,600};const RenderTexture target{size,TextureFormat::R8G8B8A8_Unorm,HasDepth::Yes};
		{
			const ScopedRenderTarget3D scope{target.clear(ColorF{.03})};const ScopedRenderStates3D state{DepthStencilState::DepthTestWrite,RasterizerState::SolidCullNone};
			Graphics3D::SetCameraTransform(BasicCamera3D{size,70_deg,{300,41.3,278},{305,42,312}});Graphics3D::SetGlobalAmbientColor(ColorF{.8});
			for (const auto& section : sections) { Mesh{section.geometry.lining}.draw(ColorF{.56,.57,.56});if (!section.geometry.lights.indices.isEmpty()) { Mesh{section.geometry.lights}.draw(ColorF{1,.92,.7}); } }
		}
		Graphics3D::Flush();Image image;target.readAsImage(image);image.save(U"Screenshot/tunnel_junction.png");
	});
	runner.add(U"MapTransport.SeparatedTunnelsRemainSeparate",[](TestContext& context)
	{
		RoadNetwork roads;
		for (int line=0;line<2;++line)
		{
			const Vec3 a=line==0 ? Vec3{100,20,300} : Vec3{300,32,100},b=line==0 ? Vec3{500,20,300} : Vec3{300,32,500};
			const int start=roads.addNode(a),end=roads.addNode(b),id=*roads.addEdge(start,end,a.lerp(b,1.0/3),a.lerp(b,2.0/3),RoadType::LocalRoad,2);
			roads.getEdge(id)->tunnel=true;roads.getEdge(id)->useElevation=true;
		}
		context.expect(!roads.resolveIntersections(),U"Tunnels that cross at different elevations do not become a vertical intersection");
	});

	runner.add(U"MapTransport.InheritedShaderIsolation",[](TestContext& context)
	{
#if SIV3D_PLATFORM(WINDOWS)
		const FilePath path=U"TestResults/map_texture_probe.hlsl";
		TextWriter{path}.write(U"Texture2D source : register(t0); SamplerState sampler0 : register(s0); struct Input { float4 position:SV_POSITION; float4 color:COLOR0; float2 uv:TEXCOORD0; }; float4 PS(Input input):SV_TARGET { return source.Sample(sampler0,input.uv)*input.color; }");
		const PixelShader probe=PixelShader::HLSL(path,U"PS");
#else
		const FilePath path=U"TestResults/map_texture_probe.frag";
		TextWriter{path}.write(U"#version 410\nuniform sampler2D Texture0; layout(location=0) in vec4 Color; layout(location=1) in vec2 UV; layout(location=0) out vec4 FragColor; void main(){ FragColor=texture(Texture0,UV)*Color; }");
		const PixelShader probe=GLSL{path, {}};
#endif
		context.expect(static_cast<bool>(probe),U"The texture-state probe compiles");
		const Size size{1000,600};const Font font{FontMethod::MSDF,14,Typeface::CJK_Regular_JP};
		const Texture terrain{Image{8,8,Color{80,120,90}}};const RenderTexture target{size};Array<Image> frames;
		for (int inherited=0;inherited<2;++inherited)
		{
			WorldMapView map;map.open({32768,32768});
			const Rect clip{2,3,99,88};Graphics2D::SetScissorRect(clip);
			{
				const ScopedRenderTarget2D destination{target.clear(Palette::Black)};
				const ScopedCustomShader2D effect{inherited ? probe : PixelShader{}};
				font(U"川淵栄西中田梅城下草常願磯浜椿御根北杉林菅峰山松木福岬奥島春寺王市地本東谷大水江秋角宮泉池土芦石長坪運転アクセル速度").draw(0,0);
				map.draw(size,terrain,font,{0,0});
				context.expect(Graphics2D::GetCustomPixelShader().has_value()==(inherited!=0),U"The map restores the caller's shader");
			}
			context.expect(Graphics2D::GetScissorRect()==clip,U"Full-screen rendering restores its caller's clip rectangle");
			Graphics2D::Flush();Image frame;target.readAsImage(frame);frames<<frame;frame.save(U"Screenshot/map_inherited_{}.png"_fmt(inherited));
		}
		int different=0;
		for (int y=90;y<450;++y) for (int x=20;x<900;++x) { different+=frames[0][y][x]!=frames[1][y][x]; }
		TextWriter{U"TestResults/map_shader_probe.txt"}.write(U"differentPixels={}"_fmt(different));
		context.expectEqual(different,0,U"A caller's texture shader cannot paint a font atlas across the map");
	});
	runner.add(U"MapTransport.PlannedTunnelCrossings",[](TestContext& context)
	{
		World world;world.reserveChunks();world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		world.installChunkDirect({0,0},HeightMapResult{Grid<float>(HEIGHT_CELLS+1,HEIGHT_CELLS+1,70),70,70});
		RoadNetwork roads;
		for (const double x : {300.0,600.0})
		{
			const Vec3 a{x,40,100},b{x,40,800};const int start=roads.addNode(a),end=roads.addNode(b);
			const int id=*roads.addEdge(start,end,a.lerp(b,1.0/3),a.lerp(b,2.0/3),RoadType::LocalRoad,2);
			roads.getEdge(id)->useElevation=true;roads.getEdge(id)->tunnel=true;roads.getEdge(id)->edgeState=EdgeState::Open;
		}
		RoadPlanDraft draft;draft.place({100,40,450});draft.place({900,40,450});
		const auto roadTemplate=RoadPlanDraft::makeRoadTemplate(0);context.expect(draft.rebuild(world,roadTemplate),U"A tunnel draft is feasible");
		const auto proposal=draft.propose(roads,world,roadTemplate);context.expect(proposal.has_value(),U"The tunnel can be proposed");if (!proposal) { return; }
		context.expectEqual(proposal->edgeIds.size(),size_t{3},U"Both crossings split only the planned corridor into three ordered parts");
		int junctions=0,existing=0;
		for (const auto& node : proposal->network.nodes()) { junctions+=node.attachments.size()==4; }
		for (const auto& edge : proposal->network.edges())
		{
			if (edge.id<0) { continue; }
			if (proposal->edgeIds.contains(edge.id)) { context.expect(edge.edgeState==EdgeState::Planned,U"The plan retains construction ownership after repeated splits"); }
			else { existing+=edge.edgeState==EdgeState::Open; }
		}
		context.expect(junctions==2 && existing==4,U"Both existing tunnels stay open and join the new branch");
		context.expect(roads.edges().size()==2,U"Proposing a branch does not mutate the live city");
	});
	runner.add(U"MapTransport.BridgeTreeClearance",[](TestContext& context)
	{
		World world;world.reserveChunks();world.setGenerationParams(42,WORLD_SIZE,WORLD_SIZE);
		world.installChunkDirect({0,0},HeightMapResult{Grid<float>(HEIGHT_CELLS+1,HEIGHT_CELLS+1,30),30,30});
		RoadNetwork roads;const Vec3 a{100,40,300},b{900,40,300};const int start=roads.addNode(a),end=roads.addNode(b);
		const int id=*roads.addEdge(start,end,a.lerp(b,1.0/3),a.lerp(b,2.0/3),RoadType::LocalRoad,2);
		roads.getEdge(id)->useElevation=true;roads.getEdge(id)->edgeState=EdgeState::Open;
		const auto elevated=TransportLandscape::footprints(TrainNetwork{},roads,world);bool overlaps=false;
		for (const auto& site : elevated) { overlaps|=!TreeGeometry::clearOfCorridor({500,307},15,Polygon{Array<Vec2>{site.begin(),site.end()}}); }
		context.expect(overlaps,U"A bridge excludes tree crowns even though its roadbed does not cut the terrain");
		roads.getNode(start)->position.y=roads.getNode(end)->position.y=10;roads.getEdge(id)->ctrlA.y=roads.getEdge(id)->ctrlB.y=10;
		context.expect(TransportLandscape::footprints(TrainNetwork{},roads,world).isEmpty(),U"Forest above a deep tunnel remains present");
	});

}
