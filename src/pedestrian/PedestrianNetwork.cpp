#include "PedestrianNetwork.hpp"
#include "SeparatedCrossings.hpp"
#include "../road/RoadGeometry.hpp"
#include "../road/RoadPartRegistry.hpp"
#include "../road/RoadMarkingGenerator.hpp"
#include "../road/RoadPlanDraft.hpp"
#include "../railway/RailwaySite.hpp"
#include "../world/ParkingLayout.hpp"
#include "../world/HomeDriveway.hpp"
#include <queue>

void PedestrianNetwork::setRoadParts(const RoadPartRegistry& registry)
{
	m_repeatPitch.clear();
	for (const auto& id : registry.defIds()) { m_repeatPitch.emplace(id,registry.get(id).repeatSpacing); }
}

Array<int> PedestrianStation::trainNodes(const TrainNetwork& network, const Array<int>& route,
	bool departure, float length, int trainId) const
{
	Array<int> result;
	// 始発時は先頭が次の区間に入っていても、最後尾は経路の起点にある。
	int index = 0;
	if (!departure)
	{
		for (; index < static_cast<int>(route.size()); ++index)
		{
			const auto* edge = network.getEdge(route[index]);
			if (edge && (edge->nodeA == stationId || edge->nodeB == stationId)) { break; }
		}
	}
	int at = stationId;
	float covered = 0;
	while (InRange(index,0,static_cast<int>(route.size())-1) && covered < length)
	{
		const auto* edge = network.getEdge(route[index]);
		if (!edge || (edge->nodeA != at && edge->nodeB != at)) { break; }
		const bool forward = (edge->nodeA == at) == departure;
		const auto* station = network.getNode(stationId);
		const bool island = at==stationId && station && RailwaySite::islandStation(network,*station);
		const auto lanes = edge->openLanes(forward ? LaneDir::Forward : LaneDir::Backward,0,TransportMode::Rail);
		for (const auto& bay : boarding)
		{
			if (bay.edgeId != edge->id || bay.distance > length || !lanes.contains(bay.lane)) { continue; }
			if (island && trainId<0 && RailwaySite::innerLane(*edge,bay.lane)
				!= station->innerStop[RailwaySite::stopDirection(*station,*edge,forward)]) { continue; }
			if (trainId >= 0 && edge->lanes[bay.lane].reservedBy != trainId) { continue; }
			result << bay.node;
		}
		covered += edge->length;
		at = edge->nodeA == at ? edge->nodeB : edge->nodeA;
		index += departure ? 1 : -1;
	}
	return result;
}

Optional<int> PedestrianStation::arrivalNode(const TrainNetwork& network, Vec3 trackEnd, int edgeId, int laneIndex) const
{
	const Boarding* closest = nullptr;
	if (edgeId >= 0 && laneIndex >= 0)
	{
		// 通知を読む時点では閉鎖・再予約済みの場合もある。座標が同じ別の進入線には振り替えない。
		for (const auto& bay : boarding)
		{
			if (bay.edgeId == edgeId && bay.lane == laneIndex && (!closest || bay.distance < closest->distance))
			{
				closest = &bay;
			}
		}
		if (!closest) { return none; }
		return closest->node;
	}
	const auto* station = network.getNode(stationId);
	if (!station) { return none; }
	for (const int id : station->edgeIds)
	{
		const auto* edge = network.getEdge(id);
		const auto curve = network.getBezier(id);
		if (!edge || !curve || edge->depotTrack) { continue; }
		const bool atA = edge->nodeA == stationId;
		for (const int lane : edge->openLanes(atA ? LaneDir::Backward : LaneDir::Forward,0,TransportMode::Rail))
		{
			const auto end = TransportCrossSection::lanePosition(*edge,*curve,atA ? 0.f : curve->totalLength,lane);
			if (end.distanceFromSq(trackEnd) > Square(.01)) { continue; }
			for (const auto& bay : boarding)
			{
				if (bay.edgeId != id || bay.lane != lane) { continue; }
				// 単線の途中駅では両方向の駅端が同じ座標になる。座標から進入区間を推測しない。
				if (closest && (closest->edgeId != id || closest->lane != lane)) { return none; }
				if (!closest || bay.distance < closest->distance) { closest = &bay; }
			}
		}
	}
	if (!closest) { return none; }
	return closest->node;
}

namespace
{
constexpr double kSpatialCell = 200;
constexpr size_t kRouteCacheCapacity = 512;
Point spatialCell(Vec3 p)
{
	return {static_cast<int>(Floor(p.x / kSpatialCell)), static_cast<int>(Floor(p.z / kSpatialCell))};
}
bool parkingSite(BuildingType type)
{
	return type == BuildingType::ShoppingMall || type == BuildingType::Hospital || type == BuildingType::CityHall
		|| type == BuildingType::Parking || type == BuildingType::RoadsideConvenience ||
		   type == BuildingType::RoadsideFuelStation;
}

/// @brief 車路の折れ点を円滑につなぐ。車室内は直線を残し、車止めに正対して停まる。
void makeDrivePath(const Array<Vec3>& controls, Array<Vec3>& path, double& length)
{
	path << controls.front();
	for (size_t k=1;k+1<controls.size();++k)
	{
		const Vec3 p=controls[k],before=controls[k-1]-p,after=controls[k+1]-p;
		const double radius=Min({3.5,before.length()*.48,after.length()*.48});
		if (radius<.01) { continue; }
		const Vec3 a=p+before.normalized()*radius,b=p+after.normalized()*radius;
		for (int sample=0;sample<=5;++sample)
		{
			const double t=sample/5.;
			path << a.lerp(p,t).lerp(p.lerp(b,t),t);
		}
	}
	path << controls.back();
	for (size_t j=1;j<path.size();++j) { length+=path[j].distanceFrom(path[j-1]); }
}

/// @brief 一般道と正対する車庫に限り、敷地の玄関と同じ側の車線に接続する。
Optional<ParkingSpace> connectHome(const World& world,const RoadEdge& edge,const CubicBezier& curve,
	const BuildingAccessPoint& point,int siteNode,const HomeDriveway& drive)
{
	if (edge.useElevation || edge.tunnel) { return none; }
	const Vec2 axis=(drive.center-drive.mouth).normalized();
	const float gate=point.arc+static_cast<float>((drive.mouth-point.position).dot(curve.tangentAt(point.arc).xz()));
	if (gate<edge.cutoffA+1.4 || gate>edge.length-edge.cutoffB-1.4) { return none; }
	const Vec3 right=tangentToRight(curve.tangentAt(gate));
	const Vec3 lane=curve.positionAt(gate)+right*edge.lanes[point.lane].centerAt(gate/edge.length);
	const Vec2 gap=drive.mouth-lane.xz();
	if (gap.dot(axis)<.92*gap.length() || gap.length()>8. || Abs(axis.dot(right.xz()))<.96) { return none; }
	const auto ground=[&](Vec2 p){return Vec3{p.x,world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.y))+.115,p.y};};
	ParkingSpace space;
	space.node=siteNode;
	space.key=point.buildingKey;
	space.road={point.buildingKey,edge.id,point.lane,gate,lane.xz(),point.type};
	makeDrivePath({lane,ground(drive.mouth),ground(drive.center)},space.path,space.length);
	return space;
}
} // namespace
int PedestrianNetwork::addNode(Vec3 point)
{
	const int id = static_cast<int>(m_nodes.size());
	m_nodes << Node{point};
	m_spatial[spatialCell(point)] << id;
	return id;
}
void PedestrianNetwork::addLink(Link link)
{
	if (link.a == link.b)
	{
		return;
	}
	if (link.roadShape < 0)
	{
		link.length = static_cast<float>(m_nodes[link.a].position.distanceFrom(m_nodes[link.b].position));
	}
	link.length = Max(.01f, link.length);
	const int id = static_cast<int>(m_links.size());
	m_links << link;
	m_nodes[link.a].links << id;
	m_nodes[link.b].links << id;
}
Vec3 PedestrianNetwork::onShape(int shape, int side, float arc) const
{
	const auto& data = m_shapes[shape];
	const auto original = [&](float s)
	{
		const float t = data.curve.tFromArcLength(s);
		const double fraction = s / Max(.01f, data.curve.totalLength);
		return data.curve.evaluate(t) +
			tangentToRight(data.curve.tangent(t)) * Math::Lerp(data.offsets[side].x, data.offsets[side].y, fraction) +
			Vec3{0, data.heights[side], 0};
	};
	if (data.surface < 0) { return original(arc); }
	const auto& surface = m_surfaces[data.surface];
	if (!surface.profile.sides[side].built) { return original(arc); }
	const float mouth = Clamp(arc, surface.rows.front().arc, surface.rows.back().arc);
	const Vec3 sidewalk = surface.sidewalk(side, mouth);
	if (arc == mouth) { return sidewalk; }

	// 短い道路の歩行リンクは巻込み内まで延びる。既存の接続点を保ち、切り口で高さを連続させる。
	const float port = arc < mouth ? data.start : data.end;
	const double blend = Clamp(Abs(arc - port) / Max(.001f, Abs(mouth - port)), 0.f, 1.f);
	return original(arc) + (sidewalk - original(mouth)) * blend;
}
Vec3 PedestrianNetwork::position(int step, float distance) const
{
	const auto& link = m_links[Abs(step) - 1];
	const double t = Clamp(static_cast<double>(distance) / link.length, 0.0, 1.0);
	const double forward = step > 0 ? t : 1 - t;
	if (link.roadShape >= 0)
	{
		return onShape(link.roadShape, link.side, static_cast<float>(Math::Lerp(link.arcA, link.arcB, forward)));
	}
	Vec3 position = m_nodes[link.a].position.lerp(m_nodes[link.b].position, forward);
	if (link.crossingNode >= 0)
	{
		const auto path = m_crossingPaths.find(Abs(step) - 1);
		if (path != m_crossingPaths.end()) { position.y = CrosswalkSurface::walkHeight(path->second, forward); }
	}
	return position;
}
Optional<int> PedestrianNetwork::nearestNode(Vec3 point, double maximum, bool streetOnly) const
{
	Optional<int> best;
	double distance = maximum * maximum;
	const Point cell = spatialCell(point);
	const int radius = static_cast<int>(Ceil(maximum / kSpatialCell));
	for (int z = -radius; z <= radius; ++z)
	{
		for (int x = -radius; x <= radius; ++x)
		{
			const auto found = m_spatial.find(cell + Point{x, z});
			if (found == m_spatial.end())
			{
				continue;
			}
			for (const int id : found->second)
			{
				const double candidate = m_nodes[id].position.distanceFromSq(point);
				if (candidate < distance)
				{
					if (streetOnly && m_nodes[id].links.none([&](int link){ return m_links[link].roadShape>=0; })) { continue; }
					distance = candidate;
					best = id;
				}
			}
		}
	}
	return best;
}
Optional<size_t> PedestrianNetwork::siteIndex(int64 key) const
{
	const auto found = m_siteIndices.find(key);
	return found == m_siteIndices.end() ? none : Optional<size_t>{found->second};
}
Optional<size_t> PedestrianNetwork::stationIndex(int id) const
{
	const auto found = m_stationIndices.find(id);
	return found == m_stationIndices.end() ? none : Optional<size_t>{found->second};
}
void PedestrianNetwork::rebuild(
	const World& world, const RoadNetwork& roads, const BuildingAccessIndex& access, const TrainNetwork& trains)
{
	++m_revision;
	m_nodes.clear();
	m_links.clear();
	m_shapes.clear();
	m_surfaces.clear();
	m_crossingPaths.clear();
	m_crossingArcs.clear();
	m_sites.clear();
	m_stations.clear();
	m_spaces.clear();
	m_garages.clear();
	// 敷地の出入口と同じ道路位置で歩道を分割する。反対側の歩道に直接飛び移らない。
	HashTable<int,Array<const StationYard*>> gates;
	HashTable<const StationYard*,std::array<int,2>> yardWalks;
	for (const auto& node : trains.nodes())
	{
		if (!node.concourse) { continue; }
		for (const auto& yard : node.concourse->yards)
		{
			if (yard.edgeId<0) { continue; }
			gates[yard.edgeId] << &yard;
			yardWalks[&yard]={-1,-1};
		}
	}
	// 白線のある敷地を実際の入口で街路に投影し、同じ側の歩道にのみ降車点を接続する。
	Array<std::array<Vec2,2>> passages;
	struct Driveway { ParkingLayout layout; int64 key; float arc; int side; bool openLot; };
	HashTable<int, Array<Driveway>> driveways;
	HashTable<int64,HomeDriveway> homes;
	// 全駐車場ごとの全路線探索を避ける。地上街路だけの近傍索引を再構築につき一度用意する。
	RoadPlanSnapIndex streets;
	for (const auto& edge : roads.edges())
	{
		if (edge.id>=0 && edge.isRoadbedBuilt() && !edge.tunnel && !edge.useElevation && edge.hasRoadLanes()
			&& (edge.roadType==RoadType::LocalRoad || edge.roadType==RoadType::Arterial))
		{
			streets.appendEdge(roads,edge.id);
		}
	}
	for (const Point coord : step(Size{ WORLD_CHUNKS, WORLD_CHUNKS }))
	{
		const auto* chunk = world.getChunk(coord);
		if (!chunk) { continue; }
		for (const auto& patch : chunk->landPatches)
		{
			if (patch.type==LandPatchType::CycleParking && patch.polygon.size()==4)
			{
				const auto& p=patch.polygon;
				const double width=p[0].distanceFrom(p[1]);
				if (width>4.5 && p[0].distanceFrom(p[3])>=31.9)
				{
					const double middle=width<7.5 ? .5-1.2/width : .5;
					passages << std::array<Vec2,2>{p[0].lerp(p[1],middle),p[3].lerp(p[2],middle)};
				}
				continue;
			}
			Array<ParkingLayout> lots;
			if (patch.sourceParcelKey>=0 && patch.polygon.size()>=3)
			{
				const Point cell{static_cast<int>(patch.sourceParcelKey&255),static_cast<int>((patch.sourceParcelKey>>8)&255)};
				if (cell.x>=ZONE_CELLS || cell.y>=ZONE_CELLS) { continue; }
				const auto& house=chunk->buildingGrid[cell];
				const Vec2 center=ZoneGrid::cellCenterXZ(coord,cell.x,cell.y)+Vec2{house.offsetX,house.offsetZ};
				lots = ParkingLayout::customerLots(house,center,patch);
				if (const auto drive=HomeDriveway::from(house,center,patch))
				{
					const int64 key=static_cast<int64>(coord.x+coord.y*WORLD_CHUNKS)*ZONE_CELLS*ZONE_CELLS+cell.y*ZONE_CELLS+cell.x;
					homes.emplace(key,*drive);
				}
			}
			if (const auto layout = ParkingLayout::from(*chunk, patch)) { lots << *layout; }
			for (const auto& layout : lots)
			{
				int edgeId;
				float arc;
				if (patch.type == LandPatchType::OpenParking)
				{
					const Vec2 gate = layout.gate();
					const auto road = streets.find(roads,{gate.x,0,gate.y},24.,Math::Inf,false);
					if (!road.edgeId) { continue; }
					edgeId = *road.edgeId;
					const auto curve = roads.getBezier(edgeId);
					if (!curve) { continue; }
					const float sample = road.curveT * CubicBezier::SAMPLES;
					const int index = Min(CubicBezier::SAMPLES-1,static_cast<int>(sample));
					arc = Math::Lerp(curve->arcTable[index],curve->arcTable[index+1],sample-index);
				}
				else
				{
					const auto& b = chunk->buildingGrid[{static_cast<int>(patch.sourceParcelKey & 255), static_cast<int>((patch.sourceParcelKey >> 8) & 255)}];
					edgeId = b.edgeId;
					const auto curve = roads.getBezier(edgeId);
					if (!curve) { continue; }
					arc = b.edgeT * curve->totalLength;
					arc += static_cast<float>((layout.gate()-curve->positionAt(arc).xz()).dot(curve->tangentAt(arc).xz()));
					arc = Clamp(arc,0.f,curve->totalLength);
				}
				const auto* edge = roads.getEdge(edgeId);
				const auto curve = roads.getBezier(edgeId);
				if (!edge || !curve || edge->useElevation || edge->tunnel || !edge->hasRoadLanes()) { continue; }
				if (arc < edge->cutoffA || arc > curve->totalLength-edge->cutoffB) { continue; }
				const Vec2 right = tangentToRight(curve->tangentAt(arc)).xz();
				const Vec2 delta = layout.gate() - curve->positionAt(arc).xz();
				if (Abs(right.dot(layout.entranceDirection())) < .94 || delta.dot(layout.entranceDirection()) < 0
					|| delta.length() > edge->totalWidth()*.5 + (patch.type == LandPatchType::OpenParking ? 2. : 12.)) { continue; }
				// 落成順・チャンク内の配列順に依存せず、再構築後も同じ車室を参照する。
				const int64 key = (int64{1} << 62) | (static_cast<int64>(Round(layout.mouth.x*100)) << 32)
					| (static_cast<int64>(Round(layout.mouth.y*100)) << 8);
				driveways[edgeId] << Driveway{layout, key, arc, delta.dot(right) < 0 ? 0 : 1, patch.type==LandPatchType::OpenParking};
			}
		}
	}
	m_siteIndices.clear();
	m_stationIndices.clear();
	m_spatial.clear();
	m_cache.clear();
	m_cacheKeys.clear();
	m_cacheCursor = 0;
	using JunctionCrossings::Port;
	HashTable<int, JunctionCrossings::Plan> separated;
	HashTable<int, MeshData> surfaces;
	for (const auto& node : roads.nodes())
	{
		if (node.id < 0 || !node.signalPlacement || node.signalPlacement->pedestrianControl == PedestrianControl::Concurrent) { continue; }
		MeshData surface;
		auto plan = JunctionCrossings::build(roads, node, &surface, &world);
		if (plan.separated())
		{
			surfaces.emplace(node.id, std::move(surface));
			separated.emplace(node.id, std::move(plan));
		}
	}
	HashTable<int, Array<Port>> junctions;
	HashSet<int64> crosswalkEnds;
	for (const auto& edge : roads.edges())
	{
		if (edge.id < 0 || !edge.isRoadbedBuilt() ||
			(edge.edgeState != EdgeState::Open && edge.edgeState != EdgeState::Existing) ||
			edge.roadType == RoadType::Expressway || edge.roadType == RoadType::Highway)
		{
			continue;
		}
		const auto curve = roads.getBezier(edge.id);
		if (!curve || curve->totalLength < 3)
		{
			continue;
		}
		Shape shape;
		shape.curve = *curve;
		std::array<bool, 2> available{};
		for (int side = 0; side < 2; ++side)
		{
			const double sign = side == 0 ? -1.0 : 1.0;
			for (const auto& part : edge.parts)
			{
				if (part.build != BuildState::Built || part.type != RoadPartType::Sidewalk || part.width() < .7f ||
					part.offsetL() * sign < 0)
				{
					continue;
				}
				shape.offsets[side] = {(part.offsetA_L + part.offsetA_R) * .5, (part.offsetB_L + part.offsetB_R) * .5};
				shape.heights[side] = .18;
				available[side] = true;
				break;
			}
			// 歩道のない生活道路は路肩を歩く。広い幹線・高速道路へ無理に徒歩経路を作らない。
			if (!available[side] && edge.hasRoadLanes() && edge.roadType == RoadType::LocalRoad)
			{
				double outerA = 0, outerB = 0;
				for (const auto& part : edge.parts)
				{
					if (part.type == RoadPartType::Roadbed || part.type == RoadPartType::Shoulder)
					{
						outerA = Max(outerA, sign * (side == 0 ? part.offsetA_L : part.offsetA_R));
						outerB = Max(outerB, sign * (side == 0 ? part.offsetB_L : part.offsetB_R));
					}
				}
				shape.offsets[side] = {sign * Max(.7, outerA - .35), sign * Max(.7, outerB - .35)};
				shape.heights[side] = .03;
				available[side] = true;
			}
		}
		if (!available[0] && !available[1])
		{
			continue;
		}
		auto profile = CrosswalkSurface::build(roads, edge, *curve);
		const int surfaceId = profile.crossings.isEmpty() ? -1 : static_cast<int>(m_surfaces.size());
		if (surfaceId >= 0)
		{
			const auto grid = RoadGeometry::pavementGrid(edge, curve->totalLength);
			m_surfaces << CrosswalkSurface::sample(std::move(profile), edge, *curve, world, grid);
			shape.surface = surfaceId;
		}
		const float start = separated.contains(edge.nodeA) ? Max(0.f, edge.cutoffA - .1f) : Min(Max(1.5f, edge.cutoffA), edge.length * .2f);
		const float end = separated.contains(edge.nodeB) ? Min(curve->totalLength, curve->totalLength - edge.cutoffB + .1f)
			: Max(start + .1f, edge.length - Min(Max(1.5f, edge.cutoffB), edge.length * .2f));
		shape.start = start;
		shape.end = end;
		const int shapeId = static_cast<int>(m_shapes.size());
		m_shapes << std::move(shape);
		// 横断歩道がある端は、両側の歩道をその位置でつなぎ、標示の上を渡らせる。
		std::array<Optional<float>, 2> crosswalkArcs;
		std::array<Optional<size_t>, 2> paths;
		std::array<std::array<int, 2>, 2> crosswalkNodes{{{-1, -1}, {-1, -1}}};
		if (available[0] && available[1])
		{
			for (int endIndex = 0; endIndex < 2; ++endIndex)
			{
				const int node = endIndex == 0 ? edge.nodeA : edge.nodeB;
				const auto crosswalk = RoadMarkingGenerator::approachAt(roads, edge, node).crosswalk;
				if (!crosswalk || crosswalk->arcOffset <= start || crosswalk->arcOffset >= end) { continue; }
				crosswalkArcs[endIndex] = crosswalk->arcOffset;

				// 接続の有無・譲り位置は従来どおり approachAt で決める。追加標示だけでリンクは増やさない。
				if (surfaceId < 0) { continue; }
				const auto& surface = m_surfaces[surfaceId].profile;
				if (!surface.sides[0].built || !surface.sides[1].built) { continue; }
				for (size_t i = 0; i < surface.crossings.size(); ++i)
				{
					const auto& crossing = surface.crossings[i];
					if (crossing.node == node && Abs(crossing.arc - crosswalk->arcOffset) < .001f) { paths[endIndex] = i; }
				}
			}
			// 標示のない脇道では、交差点の角を結ぶ歩行経路と同じ位置を使う。
			m_crossingArcs[edge.id] = { crosswalkArcs[0].value_or(start), crosswalkArcs[1].value_or(end) };
		}
		for (int side = 0; side < 2; ++side)
		{
			if (!available[side])
			{
				continue;
			}
			struct Stop
			{
				float arc;
				Optional<BuildingAccessPoint> access;
				int crosswalk = -1;
				const StationYard* yard=nullptr;
				const Driveway* driveway=nullptr;
			};
			Array<Stop> stops{{start, none}, {end, none}};
			for (int endIndex = 0; endIndex < 2; ++endIndex)
			{
				if (crosswalkArcs[endIndex])
				{
					// 斜めの手動横断は左右の乗り口だけをずらす。車両判定の弧長と節点は変更しない。
					const float arc = paths[endIndex] ? m_surfaces[surfaceId].profile.crossings[*paths[endIndex]].sides[side].center
						: *crosswalkArcs[endIndex];
					stops << Stop{Clamp(arc, start, end), none, endIndex};
				}
			}
			// 長い無接道区間も、駅の出入口を近い歩道へ接続できる間隔に区切る。
			constexpr float kAccessInterval = 60;
			for (float arc = start + kAccessInterval; arc < end; arc += kAccessInterval)
			{
				stops << Stop{arc, none};
			}
			for (const auto& point : access.onEdge(edge.id))
			{
				const int laneSide = edge.lanes[point.lane].centerAt(point.arc / edge.length) < 0 ? 0 : 1;
				if (side != (available[laneSide] ? laneSide : 1 - laneSide))
				{
					continue;
				}
				stops << Stop{Clamp(point.arc, start, end), point};
			}
			if (const auto found=gates.find(edge.id);found!=gates.end())
			{
				for (const auto* yard : found->second) { stops << Stop{Clamp(yard->arc,start,end),none,-1,yard}; }
			}
			if (const auto found=driveways.find(edge.id); found!=driveways.end())
			{
				for (const auto& lot : found->second)
				{
					if (lot.side==side) { stops << Stop{Clamp(lot.arc,start,end),none,-1,nullptr,&lot}; }
				}
			}
			stops.sort_by([](const Stop& a, const Stop& b) { return a.arc < b.arc; });
			int previous = -1, first = -1;
			float previousArc = start;
			for (const auto& stop : stops)
			{
				const Vec3 position = onShape(shapeId, side, stop.arc);
				const int node = previous >= 0 && Abs(stop.arc - previousArc) < .01 ? previous : addNode(position);
				if (first < 0)
				{
					first = node;
				}
				if (previous >= 0 && node != previous)
				{
					addLink({previous, node, shapeId, -1, -1, previousArc, stop.arc, stop.arc - previousArc, side});
				}
				if (stop.yard) { yardWalks[stop.yard][side]=node; }
				if (const auto* lot = stop.driveway)
				{
					connectParking(world, edge, *curve, lot->layout, lot->key, lot->arc, node, lot->openLot, roads, streets);
				}
				if (stop.access)
				{
					const auto& point = *stop.access;
					const int chunkIndex = static_cast<int>(point.buildingKey / (ZONE_CELLS * ZONE_CELLS));
					const int cell = static_cast<int>(point.buildingKey % (ZONE_CELLS * ZONE_CELLS));
					const auto* chunk = world.getChunk({chunkIndex % WORLD_CHUNKS, chunkIndex / WORLD_CHUNKS});
					if (chunk)
					{
						const auto& building = chunk->buildingGrid[Point{cell % ZONE_CELLS, cell / ZONE_CELLS}];
						constexpr double kCell = static_cast<double>(CHUNK_SIZE) / ZONE_CELLS;
						Vec3 center{chunk->coord.x * CHUNK_SIZE + (cell % ZONE_CELLS + .5) * kCell + building.offsetX,
							position.y,
							chunk->coord.y * CHUNK_SIZE + (cell / ZONE_CELLS + .5) * kCell + building.offsetZ};
						// 道路への投影点が斜めでも、玄関は道路に面した正面の外に置く。
						const Vec3 outward{Sin(building.angle),0,-Cos(building.angle)};
						const Vec3 toward=position-center;
						const double sign=(outward.dot(toward)>=0 ? 1. : -1.);
						Vec3 entrance=center+outward*(sign*(building.depth()*.5+.25));
						if ((position-entrance).dot(outward)*sign<0) { entrance=position; }
						entrance.y=world.sampleHeight(static_cast<float>(entrance.x),static_cast<float>(entrance.z))+.12;
						const int siteNode = addNode(entrance);
						addLink({node, siteNode});
						m_siteIndices[point.buildingKey] = m_sites.size();
						m_sites << PedestrianSite{
							point.buildingKey, siteNode, entrance, point, parkingSite(point.type), node};
						if (const auto garage=homes.find(point.buildingKey); garage!=homes.end())
						{
							if (auto space=connectHome(world,edge,*curve,point,siteNode,garage->second))
							{
								m_garages.emplace(point.buildingKey,std::move(*space));
							}
						}
					}
				}
				if (stop.crosswalk >= 0)
				{
					crosswalkNodes[stop.crosswalk][side] = node;
				}
				previous = node;
				previousArc = stop.arc;
			}
			for (const auto endpoint :
				std::array<std::pair<int, int>, 2>{{{edge.nodeA, first}, {edge.nodeB, previous}}})
			{
				const Vec3 direction = m_nodes[endpoint.second].position - roads.getNode(endpoint.first)->position;
				junctions[endpoint.first] << Port{endpoint.second, edge.id, Math::Atan2(direction.z, direction.x), side};
			}
		}
		MeshData pavement;
		for (int endIndex = 0; endIndex < 2; ++endIndex)
		{
			if (crosswalkArcs[endIndex])
			{
				if (paths[endIndex])
				{
					if (pavement.indices.isEmpty()) { pavement = RoadGeometry::roadbedSurface(edge, *curve, world); }
					const auto& ends = crosswalkNodes[endIndex];
					m_crossingPaths.emplace(static_cast<int>(m_links.size()),
						CrosswalkSurface::walkSection(m_nodes[ends[0]].position, m_nodes[ends[1]].position, pavement));
				}
				addLink({crosswalkNodes[endIndex][0], crosswalkNodes[endIndex][1], -1,
					endIndex == 0 ? edge.nodeA : edge.nodeB, edge.id});
				crosswalkEnds.insert(static_cast<int64>(edge.id) * 2 + endIndex);
			}
		}
	}
	for (auto& [node, ports] : junctions)
	{
		const auto plan = separated.find(node);
		if (plan != separated.end() && JunctionCrossings::connect(plan->second, ports,
			[&](Vec3 p) { return addNode(p); },
			[&](int a, int b) { addLink({ a, b }); },
			[&](int a, int b)
			{
				const int id = static_cast<int>(m_links.size());
				addLink({ a, b, -1, node, -1 });
				m_crossingPaths.emplace(id, CrosswalkSurface::walkSection(m_nodes[a].position, m_nodes[b].position, surfaces.at(node)));
			}))
		{
			continue;
		}
		ports.sort_by([](const Port& a, const Port& b) { return a.angle < b.angle; });
		for (size_t i = 0; i < ports.size(); ++i)
		{
			if (ports.size() < 2 || (ports.size() == 2 && i == 1))
			{
				break;
			}
			const auto& a = ports[i];
			const auto& b = ports[(i + 1) % ports.size()];
			const bool crossing = a.edge == b.edge && roads.getEdge(a.edge)->hasRoadLanes();
			if (crossing && crosswalkEnds.contains(static_cast<int64>(a.edge) * 2 + (roads.getEdge(a.edge)->nodeA == node ? 0 : 1)))
			{
				continue;
			}
			Link link{a.walkNode, b.walkNode, -1, crossing ? node : -1, crossing ? a.edge : -1};
			if (crossing)
			{
				const auto* road = roads.getEdge(a.edge);
				link.unmarkedArterial = road->roadType == RoadType::Arterial && (road->lanes.size() >= 4
					|| (road->lanes.size() >= 2 && road->lanes.front().lineRight != LineType::None));
			}
			addLink(link);
		}
	}
	// 長い駐輪場は両端が丁字路の歩道に達する場合だけ抜け道として使う。
	for (const auto& passage : passages)
	{
		const Vec2 along=(passage[1]-passage[0]).normalized();
		const auto port=[&](Vec2 end,Vec2 inward)
		{
			int found=-1;
			double best=Square(15.);
			for (const auto& [id,ports] : junctions)
			{
				const auto* street=roads.getNode(id);
				if (!street || street->attachments.size()!=3) { continue; }
				const Vec2 delta=end-street->position.xz();
				if (delta.lengthSq()>Square(14.) || delta.dot(inward)<2. || Abs(delta.cross(inward))>4.) { continue; }
				for (const auto& side : ports)
				{
					const Vec2 foot=m_nodes[side.walkNode].position.xz();
					if ((foot-street->position.xz()).dot(inward)<.5) { continue; }
					const double distance=foot.distanceFromSq(end);
					if (distance<best) { found=side.walkNode; best=distance; }
				}
			}
			return found;
		};
		const int a=port(passage[0],along),b=port(passage[1],-along);
		if (a<0 || b<0 || a==b) { continue; }
		int previous=a;
		const int steps=static_cast<int>(Ceil(passage[0].distanceFrom(passage[1])/5.));
		for (int i=0;i<=steps;++i)
		{
			const Vec2 p=passage[0].lerp(passage[1],static_cast<double>(i)/steps);
			const int next=addNode({p.x,world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.y))+.055,p.y});
			addLink({previous,next});
			previous=next;
		}
		addLink({previous,b});
	}
	for (const auto& station : trains.nodes())
	{
		if (!station.isPassengerStation() || station.edgeIds.isEmpty())
		{
			continue;
		}
		const auto stationPlan = RailwaySite::stationLayout(trains,station.id);
		if (!stationPlan) { continue; }
		const auto* frame = &stationPlan->frame;
		const auto& hall = stationPlan->hall;
		constexpr double kWalkHeight = RailwaySite::kPlatformHeight+.03;
		const double landingZ = hall ? hall->crossingZ() : 8.;
		const Vec3 platform = stationPlan->platforms.front().at(*frame,landingZ,RailwaySite::kBoardingOffset,kWalkHeight);
		Vec3 entrance = RailwaySite::stationEntrance(world,*stationPlan,station);
		entrance.y = world.sampleHeight(static_cast<float>(entrance.x), static_cast<float>(entrance.z)) + .03;
		const auto street = nearestNode(station.forecourt ? station.forecourt->streetAccess : entrance, 350, true);
		if (!street)
		{
			continue;
		}
		// 広場が入らず街路が反対側だけにある場合も、地上で線路を横断しない。
		Optional<int> oppositeStreet;
		Vec3 opposite{};
		bool onlyOpposite = false;
		if (hall && hall->oppositeExit())
		{
			opposite = frame->point(hall->right+.8,0,hall->gateZ);
			opposite.y = world.sampleHeight(static_cast<float>(opposite.x),static_cast<float>(opposite.z))+.1;
			const auto outside = [&](int index)
			{
				return (m_nodes[index].position-frame->origin).dot(frame->right)>hall->right;
			};
			onlyOpposite = !station.forecourt && outside(*street);
			if (onlyOpposite) { oppositeStreet = street; }
			else if (const auto nearby = nearestNode(opposite,32.,true); nearby && outside(*nearby)) { oppositeStreet = nearby; }
		}
		const int doorway = addNode(entrance), wait = addNode(platform);
		int busNode=-1;
		Array<std::pair<double,int>> plazaLinks;
		Array<PedestrianStation::Place> benches;
		if (station.forecourt)
		{
			const auto& forecourt = *station.forecourt;
			const RailwaySite::Frame surface{forecourt.origin,frame->along,frame->right};
			const auto waypoint=[&](double x,double z,double lift=.14)
			{
				Vec3 p=surface.point(x,0,z);
				p.y=world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z))+lift;
				return addNode(p);
			};
			const double left=4.-forecourt.size.x;
			if (RailwaySite::hasTransitCircle(forecourt))
			{
				// 進入路が短辺に接続する場合も、車道の中心やロータリーの島を経由しない。
				const auto circle=RailwaySite::transitCircle(surface,forecourt);
				const auto walk=RailwaySite::transitWalk(circle);
				const auto curbNode=nearestNode(surface.point(walk.curb.x,0,walk.curb.y),12.,true);
				int previousWalk=curbNode.value_or(*street);
				const int segments=Max(1,static_cast<int>(Ceil(walk.curb.distanceFrom(walk.landing)/3.)));
				for (int stepIndex=0;stepIndex<=segments;++stepIndex)
				{
					const Vec2 at=walk.curb.lerp(walk.landing,static_cast<double>(stepIndex)/segments);
					const int next=waypoint(at.x,at.y,.25);
					addLink({previousWalk,next});
					previousWalk=next;
				}
				if (walk.west)
				{
					const int corner=waypoint(left+1.2,1.2);
					addLink({previousWalk,corner});
					previousWalk=corner;
				}
				const double width=forecourt.size.x-RailwaySite::kTransitCircleWidth;
				const double aisle=left+RailwaySite::kTransitCircleWidth+4.65;
				const int shelter=waypoint(aisle,walk.far ? forecourt.size.y-1.2 : 1.2);
				const int gate=waypoint(0,2.75);
				const int branch=waypoint(aisle,3.);
				addLink({previousWalk,shelter});
				if (!walk.far) { addLink({shelter,branch}); }
				addLink({gate,doorway});
				const double stopZ=circle.bayZ(circle.stops/2)-3.91;
				const int turn=waypoint(aisle,stopZ);
				busNode=waypoint(circle.pavement.x+circle.pavement.w+1.,stopZ);
				addLink({turn,busNode});
				int busSide=branch, streetSide=gate;
				double lastCross=3.;
				if (width>=26.)
				{
					// 点字ブロックの通路から植栽の間へ。案内板・時計・駐輪場には抜け道を通さない。
					const auto rows=RailwaySite::treeRows(forecourt);
					const double centerX=rows.size()==1 ? rows.front()+3.8 : (rows.front()+rows.back())*.5;
					int middle=waypoint(centerX,3.);
					addLink({branch,middle}); addLink({middle,gate});
					for (double z=RailwaySite::kFirstTree; z<forecourt.size.y-RailwaySite::kCycleSetback; z+=RailwaySite::kTreeSpacing)
					{
						const int next=waypoint(centerX,z);
						addLink({middle,next});
						middle=next;
						for (const double row : rows)
						{
							const double side=row<centerX ? 1. : -1.;
							const int seat=waypoint(row+side*RailwaySite::kBenchOffset,z);
							addLink({middle,seat});
							benches << PedestrianStation::Place{seat,static_cast<float>(Atan2(side*surface.right.x,side*surface.right.z))};
						}
						// 植栽の切れ目でバス乗り場側と街路側を結び、ベンチを横切らずに広場を抜けられるようにする。
						const double crossZ=z+RailwaySite::kTreeSpacing*.5;
						if (crossZ>forecourt.size.y-6.5) { continue; }
						const int crossing=waypoint(centerX,crossZ);
						addLink({middle,crossing});
						middle=crossing;
						if (lastCross<stopZ && stopZ<crossZ && busSide!=turn)
						{
							addLink({busSide,turn});
							busSide=turn;
						}
						const int atBus=Abs(crossZ-stopZ)<.01 ? turn : waypoint(aisle,crossZ);
						const int atStreet=waypoint(.35,crossZ);
						plazaLinks << std::pair<double,int>{crossZ,atStreet};
						if (busSide!=atBus) { addLink({busSide,atBus}); }
						addLink({streetSide,atStreet});
						addLink({atBus,crossing}); addLink({crossing,atStreet});
						busSide=atBus; streetSide=atStreet; lastCross=crossZ;
					}
				}
				else { addLink({branch,gate}); }
				if (lastCross<stopZ && busSide!=turn) { addLink({busSide,turn}); busSide=turn; }
				if (walk.far) { addLink({shelter,busSide}); }
				if (width>=26.)
				{
					const auto port=[&](double x,bool far)
					{
						const double end=far ? forecourt.size.y : 0.;
						const Vec3 anchor=surface.point(x,0,end);
						const Point origin=spatialCell(anchor);
						double best=Square(7.5);
						int id=-1;
						for (const Point offsetCell : step(Point{-1,-1},Size{3,3}))
						{
							const auto found=m_spatial.find(origin+offsetCell);
							if (found==m_spatial.end()) { continue; }
							for (const int candidate : found->second)
							{
								const auto& foot=m_nodes[candidate];
								const Vec3 d=foot.position-anchor;
								const double gap=d.dot(surface.along)*(far ? 1. : -1.);
								if (gap<-.25 || gap>4.2 || d.lengthSq()>=best || Abs(d.y)>1.4) { continue; }
								if (!foot.links.any([&](int link){return m_links[link].roadShape>=0;})) { continue; }
								id=candidate;
								best=d.lengthSq();
							}
						}
						return id;
					};
					for (const bool far : {false,true})
					{
						for (const double x : {aisle,.35})
						{
							const int outside=port(x,far);
							if (outside<0) { continue; }
							const double startZ=far ? (x==aisle ? Max(lastCross,stopZ) : lastCross) : 3.;
							int previous=far ? (x==aisle ? busSide : streetSide) : (x==aisle ? branch : gate);
							const double end=far ? forecourt.size.y-.55 : .55;
							const int n=Max(1,static_cast<int>(Ceil(Abs(end-startZ)/5.)));
							for (int i=1;i<=n;++i)
							{
								const int next=waypoint(x,Math::Lerp(startZ,end,static_cast<double>(i)/n));
								addLink({previous,next});
								previous=next;
							}
							addLink({previous,outside});
						}
					}
				}
			}
			else
			{
				const int plaza=waypoint(4.-forecourt.size.x*.5,forecourt.size.y*.5);
				const int curb=addNode(forecourt.streetAccess+Vec3{0,.13,0});
				addLink({*street,curb}); addLink({curb,plaza}); addLink({plaza,doorway});
				// 待合の通路側から着席し、駅舎を向く。腰掛けの列を通り抜ける経路にはしない。
				const auto bench=RailwaySite::waitingBench(surface,forecourt);
				const int aisle=waypoint(bench.x+1.2,bench.y);
				addLink({plaza,aisle});
				for (const double dz : {-.9,0.,.9})
				{
					const int seat=waypoint(bench.x,bench.y+dz);
					addLink({aisle,seat});
					benches << PedestrianStation::Place{seat,static_cast<float>(Atan2(surface.right.x,surface.right.z))};
				}
			}
		}
		else if (!onlyOpposite)
		{
			const auto& sidewalk = m_nodes[*street].position;
			if ((sidewalk-frame->origin).dot(frame->right)>0 && (entrance-frame->origin).dot(frame->right)<0
				&& Max(sidewalk.y,entrance.y)>frame->origin.y-2.3 && Min(sidewalk.y,entrance.y)<frame->origin.y+5.)
			{
				// 片面駅などで反対口を置けないときは、駅舎前まで歩行者用の地下道で渡す。
				const auto& face = stationPlan->platforms.back();
				const double outer = (face.at(*frame,landingZ,face.width)-frame->origin).dot(frame->right);
				Vec3 stair = frame->point(Max(outer,stationPlan->bedRight)+2.,0,landingZ);
				stair.y = world.sampleHeight(static_cast<float>(stair.x),static_cast<float>(stair.z))+.03;
				const double floorY = Min(frame->origin.y,Min(stair.y,entrance.y))-3.5;
				const int start = addNode(stair);
				const int under = addNode({stair.x,floorY,stair.z});
				const int end = addNode({entrance.x,floorY,entrance.z});
				addLink({*street,start});
				addLink({start,under});
				addLink({under,end});
				addLink({end,doorway});
			}
			else { addLink({*street,doorway}); }
		}
		// 改札から各ホームへ。線路を横切る移動は橋上階・高架下・地下の連絡階で行う。
		const auto arcades=station.concourse ? RailwaySite::arcades(world,*frame,*station.concourse) : Array<RailwaySite::Arcade>{};
		const auto connect = [&](int from, Vec3 point)
		{
			const int next = addNode(point);
			addLink({from,next});
			return next;
		};
		const bool underground = station.stationKind==StationKind::Underground;
		constexpr double kUndergroundHall = 8.;
		int paidArea=doorway;
		double floor = kWalkHeight;
		if (hall && !hall->below)
		{
			const double x = hall->streetLiftX();
			floor = hall->floor+.03;
			paidArea = connect(paidArea,frame->point(x,entrance.y-frame->origin.y,hall->gateZ));
			paidArea = connect(paidArea,frame->point(x,floor,hall->gateZ));
			paidArea = connect(paidArea,frame->point(x,floor,hall->gateZ+2.25));
			paidArea = connect(paidArea,frame->point(x,floor,landingZ));
		}
		else if (!arcades.isEmpty())
		{
			const auto& first=arcades.front();
			const double wall=station.concourse->left,z=hall ? hall->gateZ : first.center(0);
			floor=first.high+.16;
			paidArea = connect(paidArea,frame->point(wall-.04,floor,z));
			paidArea = connect(paidArea,frame->point(wall+(hall ? 2.02 : 3.08),floor,z));
		}
		else if (underground)
		{
			floor = kUndergroundHall;
			Vec3 lift = entrance + frame->right*3.2 + frame->along*.6;
			paidArea = connect(paidArea,lift);
			lift.y = frame->origin.y+floor;
			paidArea = connect(paidArea,lift);
		}
		if (hall && oppositeStreet)
		{
			int other = connect(*oppositeStreet,opposite);
			if (hall->below)
			{
				other = connect(other,frame->point(hall->right-2.02,floor,hall->gateZ));
			}
			else
			{
				const double x = hall->streetLiftX(1.);
				other = connect(other,frame->point(x,opposite.y-frame->origin.y,hall->gateZ));
				other = connect(other,frame->point(x,floor,hall->gateZ));
				other = connect(other,frame->point(x,floor,hall->gateZ+1.22));
				other = connect(other,frame->point(hall->streetLiftX(),floor,hall->gateZ+1.22));
			}
			addLink({other,paidArea});
		}
		Array<int> landings;
		for (size_t index = 0; index < stationPlan->platforms.size(); ++index)
		{
			const auto& face = stationPlan->platforms[index];
			const Vec3 landing = face.at(*frame,landingZ,RailwaySite::kBoardingOffset,kWalkHeight);
			int accessNode = paidArea;
			if (hall)
			{
				const double x = hall->liftX[index];
				accessNode = connect(accessNode,frame->point(x,floor,landingZ));
				accessNode = connect(accessNode,frame->point(x,floor,hall->liftZ));
				accessNode = connect(accessNode,frame->point(x,kWalkHeight,hall->liftZ));
				accessNode = connect(accessNode,frame->point(x,kWalkHeight,landingZ));
			}
			else if (underground || station.concourse)
			{
				accessNode = connect(accessNode,{landing.x,frame->origin.y+floor,landing.z});
			}
			else if (index > 0)
			{
				// 普通駅で反対側の乗降面へは連絡地下道を通る。
				constexpr double kPassage = -3.5;
				accessNode = connect(wait,{platform.x,frame->origin.y+kPassage,platform.z});
				accessNode = connect(accessNode,{landing.x,frame->origin.y+kPassage,landing.z});
			}
			const int target = index == 0 ? wait : addNode(landing);
			addLink({accessNode,target});
			landings << target;
		}
		m_stationIndices[station.id] = m_stations.size();
		m_stations << PedestrianStation{station.id, wait, platform, {}, busNode, frame->along, std::move(benches),{}};
		// 広場に実際に面した高架下の引き戸から、客席・陳列棚まで歩けるようにする。
		if (station.concourse && station.forecourt)
		{
			const auto& plaza=*station.forecourt;
			const auto& building=*station.concourse;
			const Vec3 origin=plaza.origin-frame->origin;
			const double begin=origin.dot(frame->along),wall=building.left-origin.dot(frame->right);
			const bool rack=!RailwaySite::hasTransitCircle(plaza) && plaza.size.y>=24.;
			const double finish=begin+plaza.size.y-(rack ? 5.6 : .7);
			int last=doorway;
			const auto at=[&](double x,double z)
			{
				Vec3 p=frame->point(x,0,z);
				p.y=world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z))+.14;
				return p;
			};
			const auto linkWalk=[&](double z)
			{
				const int next=addNode(at(building.left-1.92,z));
				addLink({last,next});
				last=next;
			};
			if (Abs(wall-4.3)<.5 && Abs(begin-(entrance-frame->origin).dot(frame->along))<.5)
			{
				auto& shops=m_stations.back().shops;
				linkWalk(begin);
				// 広場の横断路から近くの店舗へ直接入れる。改札前まで戻る袋小路にしない。
				size_t crossing=0;
				const auto joinPlaza=[&](double limit)
				{
					while (crossing<plazaLinks.size() && begin+plazaLinks[crossing].first<=limit)
					{
						const auto [along,sidewalk]=plazaLinks[crossing++];
						linkWalk(begin+along);
						addLink({sidewalk,last});
					}
				};
				for (const auto& arcade : arcades)
				for (int index=0;index<arcade.bays;++index)
				{
					const double z=arcade.center(index);
					if (arcade.gate(index,-1.) || z<=begin || z>finish) { continue; }
					const uint32 tenant=arcade.tenant(station.id,index,-1.);
					const double y=arcade.high+.16;
					const double half=(arcade.pitch()-.56)*.5;
					const Vec3 stepIn=frame->point(building.left+.08,y,z);
					const Vec3 approach=at(building.left-1.92,z);
					if (Abs(stepIn.y-approach.y)>.38) { continue; }
					joinPlaza(z);
					linkWalk(z);
					const int door=addNode(stepIn);
					addLink({last,door});
					const auto inside=[&](double x,double offset,Vec3 face,float seatHeight)
					{
						const int node=addNode(frame->point(building.left+x,y,z+offset));
						addLink({door,node});
						shops << PedestrianStation::Place{node,static_cast<float>(Atan2(face.x,face.z)),seatHeight,true};
					};
					if (RailwaySite::Arcade::retail(tenant))
					{
						for (const double sign : {-1.,1.}) { inside(1.29,sign*.47,frame->right,0.f); }
					}
					else if (RailwaySite::Arcade::tableService(tenant))
					{
						for (const double sign : {-1.,1.}) { inside(.87,sign*half*.367,frame->along*sign,.51f); }
					}
					else { inside(.78,0.,frame->right,.64f); }
				}
				joinPlaza(finish);
			}
		}
		// ホームの線形に沿う歩行経路。外側のベンチ・柱と、内側の点字ブロックの間を使う。
		auto& bays=m_stations.back().boarding;
		for (size_t index = 0; index < stationPlan->platforms.size(); ++index)
		{
			const auto& face = stationPlan->platforms[index];
			const auto& sections = face.sections;
			int previous = -1;
			double nearest = Math::Inf;
			int atLanding = landings[index];
			for (size_t i = 1; i < sections.size(); ++i)
			{
				const auto& a = sections[i-1];
				const auto& b = sections[i];
				const Vec3 delta = b.inner-a.inner;
				if (delta.xz().lengthSq()<.01) { continue; }
				const Vec3 at = (a.point(RailwaySite::kBoardingOffset,kWalkHeight)+b.point(RailwaySite::kBoardingOffset,kWalkHeight))*.5;
				const int node=addNode(at);
				if (previous >= 0) { addLink({previous,node}); }
				previous=node;
				const double gap = at.distanceFromSq(m_nodes[landings[index]].position);
				if (gap < nearest) { nearest=gap; atLanding=node; }
				// 待ち列の前後1.36mも必ず乗降面上に残す。
				if (delta.length()<2.8 || (hall && hall->nearLift((at-frame->origin).dot(frame->along)))) { continue; }
				const Vec3 toward = -a.outward;
				const auto& segment = face.segments[i-1];
				bays << PedestrianStation::Boarding{node,{-toward.z,0,toward.x},
					segment.edgeId,segment.lane,segment.distance};
			}
			addLink({landings[index],atLanding});
		}
		// 車路は道路端から横断通路を経由し、車室の手前で曲がる。歩行者は車室脇から歩道へ戻る。
		if (!station.concourse) { continue; }
		const auto ground=[&](Vec2 local)
		{
			Vec3 p=frame->point(local.x,0,local.y);
			p.y=world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z))+.12;
			return p;
		};
		const auto piers=RailwaySite::stationPiers(trains,*frame);
		int lot=0;
		for (const auto& yard : station.concourse->yards)
		{
			++lot;
			if (yard.edgeId<0) { continue; }
			const auto* edge=roads.getEdge(yard.edgeId);
			const auto walk=yardWalks.find(&yard);
			if (!edge || walk==yardWalks.end() || edge->useElevation || edge->tunnel) { continue; }
			const auto curve=roads.getBezier(edge->id);
			if (!curve || yard.arc>curve->totalLength) { continue; }
			const Vec3 center=curve->positionAt(yard.arc),right=tangentToRight(curve->tangentAt(yard.arc));
			const Vec3 curb=ground(yard.curb);
			if (center.xz().distanceFrom(curb.xz())>edge->totalWidth()*.5+3) { continue; }
			const double lateral=(curb-center).dot(right);
			const int sidewalk=walk->second[lateral<0 ? 0 : 1];
			if (sidewalk<0) { continue; }
			int lane=-1;
			double closest=Math::Inf;
			Vec3 approach{};
			for (int i=0;i<static_cast<int>(edge->lanes.size());++i)
			{
				const auto& candidate=edge->lanes[i];
				if (!isPassable(*edge,i) || candidate.type==LaneType::ParkingBay || candidate.type==LaneType::KeepOut
					|| candidate.type==LaneType::TrafficIsland || candidate.type==LaneType::EmergencyStop) { continue; }
				const double offset=candidate.centerAt(yard.arc/curve->totalLength);
				if (Abs(lateral-offset)>=closest) { continue; }
				closest=Abs(lateral-offset); lane=i; approach=center+right*offset;
			}
			if (lane<0) { continue; }
			approach.y=world.sampleHeight(static_cast<float>(approach.x),static_cast<float>(approach.z))+.12;
			const int gate=addNode(ground(yard.gate));
			addLink({gate,sidewalk});
			int bay=0;
			const auto layout=yard.layout(piers);
			const auto onGround=[&](Vec2 p) { return ground(layout.toStation(p)); };
			for (const auto& stall : layout.spaces)
			{
				const Vec2 spot=stall.center;
				ParkingSpace space;
				// 大きな高架下では乗換用を十分に残し、近隣世帯が借りられる区画を分散する。
				space.leaseable=layout.spaces.size()>=15 && bay%5==2;
				space.key=(static_cast<int64>(station.id+1)<<32)+(lot<<16)+bay++;
				space.station=station.id;
				space.road={space.key,edge->id,lane,yard.arc,approach.xz(),BuildingType::Parking};
				const double aisle=stall.aisle;
				// 出入口が同じ縦車路上にある区画は、横断車路まで行って折り返さない。
				const bool straight=Abs(layout.gate.x-aisle)<.1;
				const Vec2 turn{aisle,spot.y},cross{aisle,straight ? layout.gate.y : layout.cross};
				const double side=spot.x<aisle ? -1. : 1.;
				Array<Vec3> controls{approach};
				for (Vec2 point : {layout.gate,Vec2{layout.gate.x,cross.y},cross,turn,spot})
				{
					if (controls.back().distanceFrom(onGround(point))>.05) { controls << onGround(point); }
				}
				makeDrivePath(controls,space.path,space.length);
				const double walkX=aisle+side*2.25;
				const double walkZ=spot.y+(cross.y<spot.y ? -1.12 : 1.12);
				space.node=addNode(onGround({spot.x,walkZ}));
				const int beside=addNode(onGround({walkX,walkZ})),junction=addNode(onGround({walkX,cross.y}));
				space.walkGate=gate;
				const auto passage=[&](int a,int b)
				{
					addLink({a,b});
					space.walkToGate+=m_links.back().length;
				};
				passage(space.node,beside); passage(beside,junction);
				// 入口の対岸からは駐車車両を横切らず、車路脇をコの字にたどる。
				if (Abs(layout.gate.x-walkX)>3. && Abs(layout.gate.y-cross.y)>1.)
				{
					const int corner=addNode(onGround({layout.gate.x,cross.y}));
					passage(junction,corner); passage(corner,gate);
				}
				else { passage(junction,gate); }
				m_spaces.emplace(space.key,std::move(space));
			}
		}
	}
	components();
	m_costs.resize(m_nodes.size());
	m_parents.resize(m_nodes.size());
	m_marks.assign(m_nodes.size(), 0);
	m_search = 0;
}
/// @brief 実車線から入口・場内車路・車室までの往復経路と、車室から歩道への徒歩経路。
void PedestrianNetwork::connectParking(const World& world, const RoadEdge& edge, const CubicBezier& curve,
	const ParkingLayout& layout, int64 lot, float arc, int sidewalk, bool openLot,
	const RoadNetwork& roads,const RoadPlanSnapIndex& streets)
{
	const auto ground = [&](Vec2 p)
	{
		return Vec3{p.x, world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.y))+.12, p.y};
	};
	// 角地では道路が曲がり込んで車室の奥だけが歩道に掛かることがある。
	// 道路に一番近い列は車両の前後端で接道側を確かめ、使えない車室だけを予約対象から外す。
	const auto streetClear=[&](Vec2 point)
	{
		const auto nearest=streets.find(roads,{point.x,0,point.y},18.,Math::Inf,false);
		const auto* street=nearest.edgeId ? roads.getEdge(*nearest.edgeId) : nullptr;
		return !street || point.distanceFromSq(nearest.position.xz())>=Square(street->totalWidth()*.5+.06);
	};
	const Vec2 gate = layout.gate();
	const double lateral = (gate - curve.positionAt(arc).xz()).dot(tangentToRight(curve.tangentAt(arc)).xz());
	int lane = -1;
	double closest = Math::Inf;
	for (int i = 0; i < static_cast<int>(edge.lanes.size()); ++i)
	{
		const auto& l = edge.lanes[i];
		if (!isPassable(edge,i) || l.type == LaneType::ParkingBay || l.type == LaneType::KeepOut
			|| l.type == LaneType::TrafficIsland || l.type == LaneType::EmergencyStop) { continue; }
		const double gap = Abs(lateral - l.centerAt(arc/curve.totalLength));
		if (gap < closest) { lane = i; closest = gap; }
	}
	if (lane < 0) { return; }
	// 乗り入れ口を横切る電柱・街灯があるときは、柱を消さず別の車室を使う。
	const auto clearGate=[&](float at,double width)
	{
		for (const auto& part : edge.parts)
		{
			if (part.type!=RoadPartType::UtilityPole || part.build!=BuildState::Built
				|| part.placement!=RoadPartPlacement::RepeatAlongEdge || (part.offsetL()+part.offsetR())*lateral<0) { continue; }
			const auto def=m_repeatPitch.find(part.defId);
			const float pitch=part.useDefinitionRepeatSpacing && def!=m_repeatPitch.end() ? def->second : part.repeatSpacing;
			const auto poles=RoadGeometry::poleSpacing(Max(0.f,edge.cutoffA-.1f),
				curve.totalLength-Max(0.f,edge.cutoffB-.1f),pitch);
			if (!poles.count) { continue; }
			const int i=Clamp(static_cast<int>((at-poles.start)/poles.interval),0,poles.count-1);
			if (Abs(poles.arc(i)-at)<width*.5+.35) { return false; }
		}
		return true;
	};
	if (!layout.direct() && !clearGate(arc,3.5)) { return; }
	const float direction = edge.lanes[lane].dir == LaneDir::Forward ? 1.f : -1.f;
	const auto lanePoint = [&](float distance)
	{
		return (curve.positionAt(distance) + tangentToRight(curve.tangentAt(distance))
			* edge.lanes[lane].centerAt(distance/curve.totalLength)).xz();
	};
	const float turn = Max(0.f, Min({3.2f, arc-edge.cutoffA-.25f, curve.totalLength-arc-edge.cutoffB-.25f}));
	const float entryArc = arc - direction*turn, exitArc = arc + direction*turn;
	const auto approach = ground(lanePoint(arc));
	// 車路と別に、各列の歩行通路に沿って歩道からの距離を積算する。
	const auto passage=[&](int a,int b)
	{
		addLink({a,b});
		return static_cast<double>(m_links.back().length);
	};
	if (layout.direct())
	{
		const double orient = layout.across.dot(curve.tangentAt(arc).xz());
		for (int i = 0; i < layout.count; ++i)
		{
			const Vec2 front = layout.bayMouth(i);
			const float center = arc + static_cast<float>(orient * (front-layout.mouth).dot(layout.across));
			const float start = Clamp(center-direction*3.2f,edge.cutoffA,curve.totalLength-edge.cutoffB);
			const Vec2 spot = front + layout.along * (layout.length * .5);
			const double reach=layout.loading ? (layout.length>10 ? 6.1 : 3.15) : 2.32;
			const double halfWidth=layout.loading ? 1.35 : .91;
			if (!clearGate(center,layout.loading ? layout.pitch : 2.45)) { continue; }
			const Vec2 nose=spot-layout.along*reach;
			if (layout.loading && (!streetClear(nose+layout.across*halfWidth) || !streetClear(nose-layout.across*halfWidth)
				|| !streetClear(spot+layout.along*reach+layout.across*halfWidth)
				|| !streetClear(spot+layout.along*reach-layout.across*halfWidth))) { continue; }
			if (!streetClear(nose+layout.across*.91) || !streetClear(nose-layout.across*.91)) { continue; }
			ParkingSpace space;
			space.key = lot + i + 1;
			space.lot = lot;
			space.direct = true;
			space.gateArc=center;
			space.loadingLength = layout.loading ? layout.length : 0.;
			space.leaseable = openLot;
			space.road = {space.key,edge.id,lane,start,lanePoint(start),BuildingType::Parking};
			space.exit = space.road;
			makeDrivePath({ground(lanePoint(start)),ground(lanePoint(center)),ground(front),ground(spot)},space.path,space.length);
			const float out=center+direction*static_cast<float>(reach+2.6);
			if (out<edge.cutoffA+reach+1 || out>curve.totalLength-edge.cutoffB-reach-1) { continue; }
			if (layout.loading && layout.length>10 && (edge.totalWidth()<9 || front.distanceFrom(lanePoint(center))<4.)) { continue; }
			space.exit={space.key,edge.id,lane,out,lanePoint(out),BuildingType::Parking};
			makeDrivePath({ground(lanePoint(out)),ground(lanePoint(center)),ground(front),ground(spot)},space.exitPath,space.exitLength);
			const Vec2 walkSide = layout.across * (layout.pitch * .42);
			space.node = addNode(ground(spot + walkSide));
			const int path = addNode(ground(front + walkSide));
			space.walkGate=sidewalk;
			space.walkToGate=passage(space.node,path);
			space.walkToGate+=passage(path,sidewalk);
			m_spaces.emplace(space.key,std::move(space));
		}
		return;
	}
	int bay = 0;
	for (const double side : {-1.,1.})
	{
		if (!layout.hasRow(side)) { continue; }
		const Vec2 aisleStart=layout.mouth+layout.across*layout.aisle;
		const Vec2 walkway=aisleStart+layout.across*(side*(layout.approach>0 || layout.sideGate ? 1.4 : 2.25));
		const Vec2 footGate=layout.sideGate ? gate-layout.along*1.35 : walkway-layout.along*layout.approach;
		int previous=addNode(ground(footGate));
		double toSidewalk=passage(previous,sidewalk);
		if (layout.sideGate)
		{
			const int turnNode=addNode(ground(layout.corner()-layout.along*1.35+layout.across*(side*1.4)));
			toSidewalk+=passage(previous,turnNode);
			previous=turnNode;
		}
		for (int i=0; i<layout.count; ++i)
		{
			ParkingSpace space;
			space.key = lot + ++bay;
			// 入口の車室は来客用。奥は敷地と車室で変え、向かい合う二列で同じ空き方にしない。
			const uint32 use=buildingLayoutHash(static_cast<int>(lot>>32),static_cast<int>(space.key&0x7fffffff));
			space.leaseable=openLot && i>0 && use%100<68;
			space.lot = lot;
			space.road = {space.key,edge.id,lane,entryArc,lanePoint(entryArc),BuildingType::Parking};
			space.gateArc=arc;
			space.exit = {space.key,edge.id,lane,exitArc,lanePoint(exitArc),BuildingType::Parking};
			const double depth = layout.approach + (i+.5)*layout.pitch;
			const Vec2 spot = layout.stall(i,side);
			if (i==0 && layout.approach==0. && !layout.sideGate)
			{
				const Vec2 front=spot-layout.along*.91;
				if (!streetClear(front+layout.across*2.32) || !streetClear(front-layout.across*2.32)) { continue; }
			}
			const Vec3 bend = ground(aisleStart + layout.along * ((i+.5)*layout.pitch));
			const auto route = [&](Vec2 lanePosition)
			{
				Array<Vec3> points{ground(lanePosition)};
				if (turn > .05f) { points << approach; }
				// 入口付近は車道からそのまま回り込み、奥の車室へは車路の中央を通る。
				if (layout.sideGate) { points << ground(gate) << ground(layout.corner()); }
				else if (depth > 3.) { points << ground(gate); }
				points << bend << ground(spot);
				return points;
			};
			makeDrivePath(route(space.road.position),space.path,space.length);
			makeDrivePath(route(space.exit.position),space.exitPath,space.exitLength);
			const Vec2 beside = layout.along * ((i+.06)*layout.pitch);
			space.node = addNode(ground(spot - layout.along * (layout.pitch*.44)));
			const int walk = addNode(ground(walkway + beside));
			space.walkGate=sidewalk;
			const double besideCar=passage(space.node,walk);
			toSidewalk+=passage(walk,previous);
			space.walkToGate=toSidewalk+besideCar;
			previous = walk;
			m_spaces.emplace(space.key,std::move(space));
		}
	}
}
void PedestrianNetwork::components()
{
	int component = 0;
	Array<int> pending;
	for (int root = 0; root < static_cast<int>(m_nodes.size()); ++root)
	{
		if (m_nodes[root].component >= 0)
		{
			continue;
		}
		pending.clear();
		pending << root;
		m_nodes[root].component = component;
		for (size_t i = 0; i < pending.size(); ++i)
		{
			for (const int id : m_nodes[pending[i]].links)
			{
				const auto& edge = m_links[id];
				const int next = edge.a == pending[i] ? edge.b : edge.a;
				if (m_nodes[next].component < 0)
				{
					m_nodes[next].component = component;
					pending << next;
				}
			}
		}
		++component;
	}
}
Optional<PedestrianNetwork::Route> PedestrianNetwork::route(int from, int to, int expansionLimit)
{
	m_lastExpansions = 0;
	if (!InRange(from, 0, static_cast<int>(m_nodes.size()) - 1) ||
		!InRange(to, 0, static_cast<int>(m_nodes.size()) - 1) || m_nodes[from].component != m_nodes[to].component)
	{
		return none;
	}
	const uint64 key = (static_cast<uint64>(from) << 32) | static_cast<uint32>(to);
	if (const auto found = m_cache.find(key); found != m_cache.end())
	{
		return found->second;
	}
	if (++m_search == 0)
	{
		m_marks.fill(0);
		++m_search;
	}
	std::priority_queue<std::pair<double, int>, std::vector<std::pair<double, int>>, std::greater<>> pending;
	m_marks[from] = m_search;
	m_costs[from] = 0;
	pending.emplace(0, from);
	bool reached = false;
	while (!pending.empty() && m_lastExpansions < expansionLimit)
	{
		const auto [estimate, node] = pending.top();
		pending.pop();
		if (estimate > m_costs[node] + m_nodes[node].position.distanceFrom(m_nodes[to].position) + .01)
		{
			continue;
		}
		if (node == to)
		{
			reached = true;
			break;
		}
		++m_lastExpansions;
		for (const int id : m_nodes[node].links)
		{
			const auto& link = m_links[id];
			const int next = link.a == node ? link.b : link.a;
			// 中央線のある幹線を直接横切るより近くの横断歩道を優先する。実際に歩く距離は変えない。
			constexpr double kCrossingDetour = 180.;
			const double cost = m_costs[node] + link.length + (link.crossingNode >= 0 ? 4 : 0)
				+ (link.unmarkedArterial ? kCrossingDetour : 0.);
			if (m_marks[next] != m_search || cost < m_costs[next])
			{
				m_marks[next] = m_search;
				m_costs[next] = cost;
				m_parents[next] = link.a == node ? id + 1 : -id - 1;
				pending.emplace(cost + m_nodes[next].position.distanceFrom(m_nodes[to].position), next);
			}
		}
	}
	if (!reached)
	{
		return none;
	}
	Route result;
	for (int node = to; node != from;)
	{
		const int step = m_parents[node];
		const auto& link = m_links[Abs(step) - 1];
		result.steps << step;
		result.length += link.length;
		node = step > 0 ? link.a : link.b;
	}
	result.steps.reverse();
	if (m_cacheKeys.size() < kRouteCacheCapacity)
	{
		m_cacheKeys << key;
	}
	else
	{
		m_cache.erase(m_cacheKeys[m_cacheCursor]);
		m_cacheKeys[m_cacheCursor] = key;
		m_cacheCursor = (m_cacheCursor + 1) % kRouteCacheCapacity;
	}
	m_cache[key] = result;
	return result;
}
